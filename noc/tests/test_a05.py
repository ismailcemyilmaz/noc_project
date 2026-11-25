"""a05_impedance_baseline on a synthetic log directory with known force, RTF and rotor speeds."""

import json
import os
import shutil
import tempfile
import unittest

import numpy as np

from noc.analysis import a05_impedance_baseline as A
from noc.tests.fake_ft import wrench_line
from noc.tests.t05_impedance_baseline import SCENARIO


def build(d, F=-0.92, rtf=0.7, rotor=71.0, rotor_peak=None, spike=True, abort=None, seed=0):
    """Wall timeline from t05 SCENARIO, simulation time = 100 + rtf * (wall - w0)."""
    w0 = 1.79e9
    rng = np.random.default_rng(seed)
    ev = []
    for g in SCENARIO['gotos']:
        ev.append(dict(name='maneuver.goto(ack)', t_nominal=g['t'], wall_start=w0 + g['t'],
                       wall_end=w0 + g['t'] + 0.002, args={'args': g['args']}))
    for k, (a, b) in SCENARIO['windows'].items():
        ev.append(dict(name=f'window {k} start', t_nominal=a, wall_start=w0 + a, wall_end=w0 + a))
        ev.append(dict(name=f'window {k} end', t_nominal=b, wall_start=w0 + b, wall_end=w0 + b))
    with open(os.path.join(d, 'events.json'), 'w') as f:
        json.dump(ev, f)
    with open(os.path.join(d, 'meta.json'), 'w') as f:
        json.dump(dict(git_rev='test', where='host', mode='impedance', abort=abort, error=None, scenario=SCENARIO,
                       read_error_counts={}, rtf=dict(start=dict(window=rtf), end=dict(window=rtf))), f)
    c_on, c_off = w0 + 36.0, w0 + 66.0          # contact: end of the contact goto .. retreat goto
    # F/T at 500 Hz of simulation time
    st = np.arange(100.0, 100.0 + rtf * 100.0, 0.002)
    tw = w0 + (st - 100.0) / rtf
    fx = np.where((tw >= c_on) & (tw < c_off), F, 0.0) + rng.normal(0, 0.05, st.size)
    if spike:
        k = np.argmin(np.abs(tw - (w0 + 62.0)))
        fx[k] = -350.0
    with open(os.path.join(d, 'ft.log'), 'w') as f:
        f.write('# synthetic\n')
        for h, s, x in zip(tw + 0.003, st, fx):
            f.write(wrench_line(h, s, (x, 0.0, -0.098)))
    t = np.arange(w0, w0 + 100.0, 0.01)
    air = (t > w0 + 5) & (t < w0 + 96)
    x = np.where((t >= c_on) & (t < c_off), 1.362, 1.2)
    z = np.where(air, 1.0, 0.2)
    with open(os.path.join(d, 'pom.log'), 'w') as f:
        f.write('ts x y z roll pitch yaw vx\n')
        vx = np.where((t >= c_on - 0.5) & (t < c_on), 0.2, 0.0)
        for r in zip(t, x, 0 * t, z, 0 * t, 0 * t, 0 * t, vx):
            f.write(' '.join(f'{v:.6f}' for v in r) + '\n')
    with open(os.path.join(d, 'maneuver.log'), 'w') as f:
        f.write('ts x y z\n')
        for r in zip(t, np.where((t >= c_on) & (t < c_off), 1.55, 1.2), 0 * t, z):
            f.write(' '.join(f'{v:.6f}' for v in r) + '\n')
    with open(os.path.join(d, 'phynt.log'), 'w') as f:
        f.write('ts efx efy efz\n')
        for r in zip(t, np.where((t >= c_on) & (t < c_off), F - 0.03, 0.0), 0 * t, 0 * t):
            f.write(' '.join(f'{v:.6f}' for v in r) + '\n')
    w = np.full(t.size, rotor)
    if rotor_peak is not None:
        w[(t > w0 + 50) & (t < w0 + 50.2)] = rotor_peak
    with open(os.path.join(d, 'rotorcraft.log'), 'w') as f:
        f.write('ts ' + ' '.join(f'meas_v{i}' for i in range(6)) + '\n')
        for ti, wi in zip(t, w):
            f.write(f'{ti:.6f} ' + ' '.join(f'{wi:.3f}' for _ in range(6)) + '\n')


class TestHelpers(unittest.TestCase):
    def test_moving_average(self):
        t = np.arange(0, 10, 0.01)
        x = np.where(t > 5, 1.0, 0.0)
        ma = A.moving_average(t, x, 0.5)
        self.assertAlmostEqual(ma[100], 0.0)
        self.assertAlmostEqual(ma[900], 1.0)
        self.assertAlmostEqual(ma[500], 0.5, delta=0.03)

    def test_wall_equilibrium(self):
        e = A.wall_equilibrium(1.55, 5.0, 500.0, 2.0, 0.64)
        self.assertAlmostEqual(e['F_N'], 5 * 500 / 505 * 0.19, places=9)


class TestImpact(unittest.TestCase):
    def test_impulse_train_with_rebound(self):
        """Impulses every 20 ms (one 2 ms sample of -30 N, mean -1.5 N), a 0.4 s gap 0.5 s after the
        first impact, steady again afterwards."""
        rtf = 0.5
        st = np.arange(0.0, 40.0, 0.002)
        F = np.zeros(st.size)
        on = (st >= 10.0) & (np.round((st - 10.0) / 0.002) % 10 == 0)
        on &= ~((st >= 10.5) & (st < 10.9))
        F[on] = -30.0
        S = dict(stamp=st, tw=1000.0 + st / rtf, Fn=F, filt=A.moving_average(st, F, A.MA_S))
        imp = A.impact(S, None, 1000.0 + 9.0 / rtf, 1000.0 + 39.0 / rtf, rtf)
        self.assertAlmostEqual(imp['onset_sim'], 10.0, places=6)
        self.assertTrue(imp['rebound'])
        self.assertFalse(imp['contact_continuous'])
        self.assertEqual(len(imp['separations']), 1)
        self.assertAlmostEqual(imp['separations'][0]['start_after_onset_sim_s'], 0.48, delta=0.01)
        self.assertAlmostEqual(imp['impulse_rate_hz'], 50.0, delta=1.0)
        self.assertAlmostEqual(imp['F_steady_N'], 3.0, delta=0.05)       # 30 N * 2 ms / 20 ms
        self.assertAlmostEqual(imp['peak_raw_N'], 30.0)
        self.assertAlmostEqual(imp['settle_wall_s'], imp['settle_sim_s'] / rtf)


class TestPreflightError(unittest.TestCase):
    def test_zero_samples_not_evaluated(self):
        d, out = tempfile.mkdtemp(), tempfile.mkdtemp()
        try:
            build(d)                                         # full synthetic logs ...
            np.savez(os.path.join(d, A.NPZ_NAME), meta_json='{}')   # ... but the flight loop recorded 0 samples
            with open(os.path.join(d, 'meta.json')) as f:
                meta = json.load(f)
            meta['error'] = 'Traceback ...\nRuntimeError: impedance chain refused, no takeoff: x'
            meta['after_start'] = {'refused': 'x', 'ground_goto': {'status': "'done'"}}
            with open(os.path.join(d, 'meta.json'), 'w') as f:
                json.dump(meta, f)
            rc = A.main([d], out_dir=out, report=os.path.join(out, 'r.md'), check_dir=None)
            self.assertEqual(rc, 2)
            with open(os.path.join(out, 'metrics.json')) as f:
                R = json.load(f)
            self.assertEqual(R['status'], 'PREFLIGHT_ERROR')
            self.assertFalse(R['criteria_evaluated'])
            self.assertNotIn('C2', R)
            with open(os.path.join(out, 'r.md')) as f:
                md = f.read()
            self.assertIn('not a trial against the criteria', md)
            self.assertNotIn('FAIL', md)
            self.assertIn('ground_goto', md)
        finally:
            shutil.rmtree(d, ignore_errors=True)
            shutil.rmtree(out, ignore_errors=True)


class TestWoAndLoopTiming(unittest.TestCase):
    def test_wo_series_falls_back_to_npz(self):
        from types import SimpleNamespace
        ph_empty = SimpleNamespace(n=0)
        t = np.arange(0, 10, 0.02)
        nz = {'ext_wrench.ts': np.r_[t, t[-1]], 'ext_wrench.force': np.c_[np.r_[-0.8 + 0 * t, -0.8], np.zeros(t.size + 1),
                                                                         np.zeros(t.size + 1)],
              'ext_wrench.valid.force': np.ones(t.size + 1, bool)}
        w = A.wo_series({'phynt': ph_empty}, nz, (2.0, 8.0))
        self.assertIn('npz', w['source'])
        self.assertEqual(w['ts'].size, t.size)                     # duplicated stamp removed

        class Log(dict):
            n = 500
        ph = Log(ts=np.linspace(0, 10, 500), efx=np.full(500, -0.7))
        self.assertEqual(A.wo_series({'phynt': ph}, nz, (2.0, 8.0))['source'], 'phynt.log')
        self.assertIsNone(A.wo_series({'phynt': ph_empty}, None, (2.0, 8.0)))

    def test_edge_delay(self):
        """WO = F/T delayed by 0.8 s: the release-edge delay recovers it."""
        tw = np.arange(0, 40, 0.002)
        F = np.where((tw >= 10) & (tw < 30), -1.0, 0.0)
        S = dict(tw=tw, Fn=F)
        tws = np.arange(0, 40, 0.02)
        wo = dict(ts=tws, efx=np.where((tws >= 10.8) & (tws < 30.8), -1.0, 0.0))
        e = A.edge_delays(S, wo, 9.0, 30.0, -1.0)
        self.assertAlmostEqual(e['release_delay_wo_minus_ft_s'], 0.8, delta=0.03)
        self.assertAlmostEqual(e['onset_delay_wo_minus_ft_s'], 0.8, delta=0.03)

    def test_long_intervals_classification(self):
        n = 200
        t0 = np.arange(n) * 0.02
        t0[101:] += 2.5                                           # one 2.5 s stall at cycle 100
        nz = {'loop.t_start_mono': t0, 'loop.read_pom_s': np.full(n, 0.001), 'loop.nominal_s': np.full(n, 0.001),
              'loop.write_s': np.full(n, 0.001), 'read_s': np.full(n, 0.005),
              't_wall': 1000.0 + t0 + 0.008, 't_nominal': np.arange(n) * 0.02}
        ev = [dict(name='phynt.set_wo_zero', wall_start=1000.0 + t0[100] + 0.009, wall_end=1000.0 + t0[100] + 2.5)]
        sc = dict(gotos=[dict(t=0.0, role='free', args=[0, 0, 1, 0, 1])])
        li = A.long_intervals(nz, ev, sc)
        self.assertEqual(li['n_over'], 1)
        self.assertEqual(li['top'][0]['cycle'], 100)
        self.assertIn('set_wo_zero', li['top'][0]['dominant'])
        self.assertEqual(li['top'][0]['phase'], 'free')


class TestEndToEnd(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.out = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)
        shutil.rmtree(self.out, ignore_errors=True)

    def run_a(self):
        np.savez(os.path.join(self.d, A.NPZ_NAME), i=np.arange(10))
        rc = A.main([self.d], out_dir=self.out, report=os.path.join(self.out, 'r.md'))
        with open(os.path.join(self.out, 'metrics.json')) as f:
            return rc, json.load(f)

    def test_pass_with_spike_and_rtf(self):
        build(self.d)
        rc, R = self.run_a()
        self.assertEqual(rc, 0, R['C2'])
        self.assertAlmostEqual(R['C2']['F_ft'], 0.92, delta=0.02)        # median ignores the -350 N spike
        self.assertLess(R['C2']['raw_min_max_N'][0], -300)
        self.assertAlmostEqual(R['C2']['window_sim'][1] - R['C2']['window_sim'][0], 10.0)
        self.assertAlmostEqual(R['reported']['rtf']['ft_stamps_over_contact'], 0.7, places=3)
        self.assertAlmostEqual(R['reported']['position']['d0_mean_m'], 0.188, places=3)
        self.assertAlmostEqual(R['reported']['wo_vs_ft']['diff_median_N'], -0.03, delta=0.02)
        self.assertEqual(R['reported']['rtf']['recorded']['start']['window'], 0.7)
        with open(os.path.join(self.out, 'r.md')) as f:
            md = f.read()
        self.assertIn('0.616', md)
        self.assertIn('Status: **PASS**', md)
        imp = R['reported']['impact']
        self.assertAlmostEqual(imp['onset_after_goto_sim_s'], 2.0 * 0.7, delta=0.02)   # contact at goto end (2 s wall)
        self.assertTrue(imp['contact_continuous'])
        self.assertFalse(imp['rebound'])
        self.assertAlmostEqual(imp['vx_at_onset_wall_m_s'], 0.2, delta=0.01)
        self.assertAlmostEqual(imp['vx_at_onset_sim_m_s'], 0.2 / 0.7, delta=0.02)
        self.assertGreater(imp['peak_raw_N'], 0.9)
        self.assertLess(imp['settle_sim_s'], 1.0)
        self.assertIn('| t05 impedance | t04 admittance', md)

    def test_force_outside_band_fails(self):
        build(self.d, F=-0.6)
        rc, R = self.run_a()
        self.assertEqual(rc, 1)
        self.assertFalse(R['C2']['passed'])
        self.assertTrue(R['C3']['passed'])

    def test_rotor_and_abort_fail(self):
        build(self.d, rotor_peak=92.0, abort={'reasons': ['x']})
        rc, R = self.run_a()
        self.assertFalse(R['C3']['passed'])
        self.assertAlmostEqual(R['C3']['max_hz'], 92.0)
        self.assertFalse(R['C1']['passed'])
        self.assertTrue(R['C2']['passed'])


if __name__ == '__main__':
    unittest.main()
