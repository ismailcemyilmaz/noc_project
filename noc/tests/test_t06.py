"""t06_k_sweep: ScheduledK, schedule vs the pre-registered criteria, dry flight through the shared
runner (fake genomix), a06 on a synthetic log directory, dry_run_timing latency wrapper."""

import json
import os
import shutil
import tempfile
import unittest
from unittest import mock

import numpy as np

from noc.analysis import a06_k_sweep as A
from noc.common import setup_06a
from noc.control.k_policy import ScheduledK
from noc.experiments import dry_run_timing as DRT
from noc.tests import t06_k_sweep as T
from noc.tests.fake_ft import FakeFtLogger, wrench_line
from noc.tests.fake_genomix import make_module, FakeWorld

NOSLEEP = lambda s: None
RTF = dict(window=0.7, inst_mean=0.7, error=None, n=10)
KV = lambda k: 2 * 0.7 * np.sqrt(2.72 * k)


class TestScheduledK(unittest.TestCase):
    def pol(self, **kw):
        a = dict(K_base=[5, 5, 25], K_v_base=[7, 7, 18], levels=[4, 6], t_start=10.0, hold_s=20.0, rate=2.0,
                 kv_rule=KV)
        a.update(kw)
        return ScheduledK(**a)

    def test_segments_and_values(self):
        p = self.pol()
        s = p.segments
        self.assertEqual([x['level'] for x in s], ['L1', 'L2', 'END'])
        d1 = (7 - KV(4)) / 2                                   # K_v is the slower one on the first ramp
        self.assertAlmostEqual(s[0]['ramp'][1], 10 + d1)
        self.assertAlmostEqual(s[1]['ramp'][1] - s[1]['ramp'][0], 1.0)  # K_x 4 -> 6 at 2/s
        self.assertAlmostEqual(s[2]['ramp'][1] - s[2]['ramp'][0], (7 - KV(6)) / 2)  # K_v 5.66 -> 7 slower than K_x 6 -> 5
        np.testing.assert_allclose(p.update(0.0, {})[0], [5, 5, 25])
        np.testing.assert_allclose(p.update(10.25, {})[0], [4.5, 5, 25])
        np.testing.assert_allclose(p.update(10.25, {})[1], [6.5, 7, 18])
        np.testing.assert_allclose(p.update(10.6, {})[0], [4, 5, 25])        # K_x arrived, K_v still ramping
        K, Kv = p.update(s[0]['hold'][0] + 5, {})
        np.testing.assert_allclose([K[0], Kv[0]], [4, KV(4)])
        np.testing.assert_allclose(p.update(s[1]['hold'][0] + 1, {})[0], [6, 5, 25])
        np.testing.assert_allclose(p.update(1e4, {})[0], [5, 5, 25])         # back to Kbar
        np.testing.assert_allclose(p.update(1e4, {})[1], [7, 7, 18])
        self.assertEqual(p.segment_at(s[1]['hold'][0] + 1), ('L2', 'hold'))
        self.assertEqual(p.segment_at(5.0), (None, 'pre'))

    def test_rate_never_exceeded(self):
        p = self.pol(levels=[4, 6, 8, 10, 12])
        t = np.arange(0, p.t_end + 2, 0.02)
        K = np.array([p.update(x, {})[0][0] for x in t])
        Kv = np.array([p.update(x, {})[1][0] for x in t])
        self.assertLessEqual(np.max(np.abs(np.diff(K))) / 0.02, 2.0 + 1e-9)
        self.assertLessEqual(np.max(np.abs(np.diff(Kv))) / 0.02, 2.0 + 1e-9)

    def test_from_uavpos_gains(self):
        p = ScheduledK.from_uavpos_gains(setup_06a.GAINS_06A, [12.0], 0.0, 1.0, 2.0, 0.7, 2.72)
        self.assertAlmostEqual(p.segments[0]['K_v_to'], KV(12))
        self.assertEqual(p.describe()['zeta'], 0.7)

    def test_bad_args(self):
        with self.assertRaises(ValueError):
            self.pol(rate=0.0)


class TestSchedule(unittest.TestCase):
    def test_matches_criteria(self):
        c = T.load_criteria()
        p = T.nominal_policy(c)
        self.assertEqual(T.schedule_vs_criteria(p, c), [])
        self.assertEqual([s['K_to'] for s in p.segments[:-1]], c['sweep']['K_x_levels_N_per_m'])
        for s in p.segments[:-1]:
            self.assertAlmostEqual(s['hold'][1] - s['hold'][0], 20.0)
            self.assertAlmostEqual(s['K_v_to'], KV(s['K_to']))

    def test_mismatch_detected(self):
        c = T.load_criteria()
        c['sweep']['levels_expected_nominal_s'][2]['hold'][1] += 0.5
        self.assertTrue(T.schedule_vs_criteria(T.nominal_policy(c), c))
        with self.assertRaises(ValueError):
            T.make_spec(crit=c)

    def test_scenario_windows_and_approach(self):
        from noc.tests.t05_impedance_baseline import SCENARIO as S5
        sp = T.make_spec()
        w = sp.scenario['windows']
        self.assertEqual(set(w), {'FREE1', 'FREE2', 'R1', 'R2', 'R3', 'R4', 'R5', 'R_END', 'L1', 'L2', 'L3', 'L4', 'L5'})
        self.assertEqual(sp.scenario['gotos'][:3], S5['gotos'][:3])           # approach = t05
        self.assertEqual(sp.scenario['wo_zero'], S5['wo_zero'])
        self.assertEqual(sp.scenario['windows']['FREE1'], S5['windows']['FREE1'])
        retreat = [g['t'] for g in sp.scenario['gotos'] if g['role'] == 'retreat'][0]
        self.assertGreater(retreat, w['R_END'][1])
        self.assertLess(sp.scenario['stop'], 200)


class _Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def world(self):
        w = FakeWorld()
        w.des_valid_after_goto = True
        return w

    def run_t06(self, check=False, w=None, mod=None, committed=None):
        w = w or self.world()
        mod = mod or make_module(w)
        mk = lambda path, where: FakeFtLogger(path, world=w, f_contact=-1.0)
        patches = [mock.patch.multiple(T, OUT_DIR=os.path.join(self.tmp, 'run'), CHECK_DIR=os.path.join(self.tmp, 'chk'),
                                       PACE=False, FT_WAIT_S=2.0),
                   mock.patch.object(setup_06a.time, 'sleep', NOSLEEP)]
        for p in patches:
            p.start()
        try:
            kw = dict(load=lambda d, h=None: mod, make_logger=mk, fetch_logs=lambda d: {}, read_rtf=lambda wh: dict(RTF))
            if check:
                kw['committed'] = committed or (lambda: dict(ok=True, tracked=True, unchanged=True, commit='x'))
            rc = (T.run_check if check else T.run_flight)(**kw)
        finally:
            for p in patches:
                p.stop()
        return rc, mod

    def meta(self, sub='run', name='meta.json'):
        with open(os.path.join(self.tmp, sub, name)) as f:
            return json.load(f)


class TestCheck(_Base):
    def test_check_pass(self):
        rc, mod = self.run_t06(check=True)
        res = self.meta('chk', 'check.json')
        self.assertEqual(rc, 0, res.get('error'))
        gl = res['ground_loop']
        self.assertEqual(gl['K_expected'][0], 12.0)
        self.assertLess(gl['max_abs_K_err'], 1e-12)
        self.assertLess(gl['max_abs_p_r_err'], 1e-9)
        self.assertTrue(res['verify_after_loop']['pos_equals_written'])
        self.assertLess(mod.world.pos[2], 0.5)                                # stayed on the ground

    def test_check_fails_on_uncommitted_criteria(self):
        rc, _ = self.run_t06(check=True, committed=lambda: dict(ok=False, tracked=True, unchanged=False, commit='x'))
        self.assertEqual(rc, 1)

    def test_criteria_committed_real_repo(self):
        r = T.criteria_committed()
        self.assertTrue(r['tracked'])


class TestFlight(_Base):
    def test_flight(self):
        rc, mod = self.run_t06()
        meta = self.meta()
        self.assertEqual(rc, 0, meta.get('abort') or meta.get('error'))
        self.assertIsNone(meta.get('finalize_error'))
        self.assertEqual(meta['policy']['name'], 'scheduled')
        self.assertEqual(mod.world.gain_calls, [])                           # uavpos gains never changed
        self.assertEqual([lv['level'] for lv in meta['levels']], ['L1', 'L2', 'L3', 'L4', 'L5', 'END'])
        for lv in meta['levels']:
            self.assertTrue(all(x is not None for x in lv['ramp_wall']))
            if lv['level'] != 'END':
                self.assertTrue(all(x is not None for x in lv['hold_wall']))
                self.assertLess(lv['ramp_wall'][1], lv['hold_wall'][1])
        self.assertIn('start', meta['rtf'])
        self.assertIn('end', meta['rtf'])
        self.assertTrue(meta['verify']['L3']['pos_equals_written'])
        d = np.load(os.path.join(self.tmp, 'run', T.NPZ_NAME))
        K, Kv, t = d['loop.K'], d['loop.K_v'], d['t_nominal']
        np.testing.assert_array_equal(np.unique(K[:, 1:], axis=0), [[5.0, 25.0]])    # y, z at Kbar
        np.testing.assert_array_equal(np.unique(Kv[:, 1:], axis=0), [[7.0, 18.0]])
        for lv in meta['levels'][:-1]:
            a, b = lv['hold_nominal']
            m = (t >= a + 0.05) & (t < b - 0.05)
            np.testing.assert_allclose(K[m, 0], lv['K_x'])
            np.testing.assert_allclose(Kv[m, 0], KV(lv['K_x']))
        self.assertLessEqual(np.max(np.abs(np.diff(K[:, 0]))), 2.0 * T.DT + 1e-9)
        self.assertEqual(K[0, 0], 5.0)
        self.assertEqual(K[-1, 0], 5.0)
        self.assertTrue(np.all(np.isfinite(d['loop.p_r'])))
        # shaping: uavpos (Kbar) on p_r gives K (p_d - p) on x
        p, pd, pr = d['pom.pos'], d['loop.p_d'], d['loop.p_r']
        np.testing.assert_allclose(5.0 * (pr[:, 0] - p[:, 0]), K[:, 0] * (pd[:, 0] - p[:, 0]), atol=1e-9)


# ---------------------------------------------------------------- a06 on synthetic logs
def build(d, d0=0.184, rtf=0.7, err=None, fxy_peak=None, seed=0):
    """Wall timeline from the t06 scenario; F/T = -K_x(t) d0 (1 + err[level]) in contact,
    simulation time = 100 + rtf (wall - w0)."""
    err = err or {}
    w0 = 1.79e9
    rng = np.random.default_rng(seed)
    sp = T.make_spec()
    pol = T.nominal_policy(T.load_criteria())
    sc = sp.scenario
    ev = [dict(name='maneuver.goto(ack)', t_nominal=g['t'], wall_start=w0 + g['t'], wall_end=w0 + g['t'] + 0.002,
               args={'args': g['args']}, blocked_s=0.002) for g in sc['gotos']]
    for k, (a, b) in sc['windows'].items():
        ev += [dict(name=f'window {k} start', t_nominal=a, wall_start=w0 + a, wall_end=w0 + a, blocked_s=0.0),
               dict(name=f'window {k} end', t_nominal=b, wall_start=w0 + b, wall_end=w0 + b, blocked_s=0.0)]
    levels = T.level_timestamps(pol, ev)
    with open(os.path.join(d, 'events.json'), 'w') as f:
        json.dump(ev, f)
    with open(os.path.join(d, 'meta.json'), 'w') as f:
        json.dump(dict(git_rev='test', where='host', mode='impedance', abort=None, error=None, scenario=sc,
                       read_error_counts={}, levels=levels,
                       rtf=dict(start=dict(window=rtf), end=dict(window=rtf)),
                       timing_summary=dict(period_ms=dict(mean=20.0, p95=20.2, max=40.0, n_over_25=1, n_over_30=1, n=10))), f)
    c_on, c_off = w0 + 36.0, w0 + 156.0
    lvl_of = lambda tn: pol.segment_at(tn)[0]
    st = np.arange(100.0, 100.0 + rtf * 178.0, 0.002)
    tw = w0 + (st - 100.0) / rtf
    tn = tw - w0
    Kx = np.array([pol.update(x, {})[0][0] for x in tn])
    e = np.array([err.get(lvl_of(x), 0.0) for x in tn])
    fx = np.where((tw >= c_on) & (tw < c_off), -Kx * d0 * (1 + e), 0.0) + rng.normal(0, 0.05, st.size)
    with open(os.path.join(d, 'ft.log'), 'w') as f:
        f.write('# synthetic\n')
        for h, s, x in zip(tw + 0.003, st, fx):
            f.write(wrench_line(h, s, (x, 0.0, -0.098)))
    t = np.arange(w0, w0 + 178.0, 0.01)
    air = (t > w0 + 5) & (t < w0 + 172)
    incontact = (t >= c_on) & (t < c_off)
    x = np.where(incontact, 1.55 - d0, 1.2)
    z = np.where(air, 1.0, 0.2)
    with open(os.path.join(d, 'pom.log'), 'w') as f:
        f.write('ts x y z roll pitch yaw\n')
        for r in zip(t, x, 0 * t, z, 0 * t, 0 * t, 0 * t):
            f.write(' '.join(f'{v:.6f}' for v in r) + '\n')
    with open(os.path.join(d, 'rotorcraft.log'), 'w') as f:
        f.write('ts ' + ' '.join(f'meas_v{i}' for i in range(6)) + '\n')
        for ti in t:
            f.write(f'{ti:.6f} ' + ' '.join('71.000' for _ in range(6)) + '\n')
    fxc = np.where(incontact, 2.0, 0.0)
    if fxy_peak is not None:
        fxc[(t > w0 + 100) & (t < w0 + 100.1)] = fxy_peak
    with open(os.path.join(d, 'uavpos.log'), 'w') as f:
        f.write('ts fx fy fz\n')
        for r in zip(t, fxc, 0 * t, 26.7 + 0 * t):
            f.write(' '.join(f'{v:.6f}' for v in r) + '\n')
    tl = np.arange(w0, w0 + 178.0, 0.02)
    tln = tl - w0
    K = np.array([pol.update(x_, {})[0] for x_ in tln])
    Kv = np.array([pol.update(x_, {})[1] for x_ in tln])
    pd = np.c_[np.where((tl >= c_on - 2) & (tl < c_off), 1.55, 1.2), 0 * tl, 1.0 + 0 * tl]
    fe = np.c_[np.where((tl >= c_on) & (tl < c_off), -K[:, 0] * d0 + 0.1, 0.0), 0 * tl, 0 * tl]
    np.savez(os.path.join(d, T.NPZ_NAME), i=np.arange(tl.size), t_wall=tl, t_nominal=tln, **{
        'loop.p_d': pd, 'loop.K': K, 'loop.K_v': Kv, 'loop.error': np.array([''] * tl.size),
        'loop.nominal_live': np.zeros(tl.size, bool), 'ext_wrench.ts': tl, 'ext_wrench.force': fe,
        'ext_wrench.valid.force': np.ones(tl.size, bool)})


class TestA06(unittest.TestCase):
    def setUp(self):
        self.d, self.out = tempfile.mkdtemp(), tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)
        shutil.rmtree(self.out, ignore_errors=True)

    def run_a(self):
        rc = A.main([self.d], out_dir=self.out, report=os.path.join(self.out, 'r.md'))
        with open(os.path.join(self.out, 'metrics.json')) as f:
            return rc, json.load(f)

    def test_helpers(self):
        f = A.line_fit([4, 6, 8], [0.8, 1.2, 1.6])
        self.assertAlmostEqual(f['slope_N_per_N_per_m'], 0.2)
        self.assertAlmostEqual(f['intercept_N'], 0.0, places=12)
        st = np.arange(0, 20, 0.002)
        tw = 1000 + st / 0.5
        (a, b), clipped, span = A.level_window(st, tw, (1000.0, 1020.0))       # 20 s wall = 10 s sim
        self.assertAlmostEqual(b - a, 8.0, places=2)
        self.assertFalse(clipped)
        (a, b), clipped, _ = A.level_window(st, tw, (1000.0, 1010.0))         # 5 s sim < 8 s
        self.assertTrue(clipped)
        self.assertAlmostEqual(b - a, 5.0, places=2)

    def test_pass(self):
        build(self.d)
        rc, R = self.run_a()
        self.assertEqual(rc, 0, [R['C1'], R['C2'], R['C3'], R['C4']])
        self.assertEqual(len(R['levels']), 5)
        for r in R['levels']:
            self.assertAlmostEqual(r['d0_meas_m'], 0.184, places=4)
            self.assertAlmostEqual(r['F_meas_N'], r['K_x'] * 0.184, delta=0.02)
            self.assertAlmostEqual(r['window_sim'][1] - r['window_sim'][0], 8.0, places=2)
            self.assertFalse(r['clipped'])
            self.assertEqual(r['K_x_recorded'], [r['K_x'], r['K_x']])
        fit = R['reported']['force_vs_K']
        self.assertAlmostEqual(fit['slope_N_per_N_per_m'], 0.184, delta=0.003)
        self.assertAlmostEqual(fit['intercept_N'], 0.0, delta=0.03)
        for w in R['reported']['wo_vs_ft']:
            self.assertAlmostEqual(w['diff_N'], 0.1, delta=0.03)
        rt = {r['level']: r for r in R['reported']['ramp_tracking']}
        self.assertLess(rt['L3']['rmse_N'], 0.2)
        self.assertAlmostEqual(rt['L3']['dF_expected_N'], -2 * 0.184)
        self.assertAlmostEqual(R['reported']['rtf']['ft_stamps_per_level']['L2'], 0.7, places=3)
        self.assertAlmostEqual(R['C4']['max_N'], 2.0)
        with open(os.path.join(self.out, 'r.md')) as f:
            md = f.read()
        self.assertIn('Status: **PASS**', md)
        self.assertTrue(os.path.exists(os.path.join(self.out, 'force_vs_k.png')))
        self.assertTrue(os.path.exists(os.path.join(self.out, 'sweep.png')))

    def test_one_level_off_fails(self):
        build(self.d, err={'L4': 0.15})
        rc, R = self.run_a()
        self.assertEqual(rc, 1)
        self.assertEqual([r['passed'] for r in R['levels']], [True, True, True, False, True])
        self.assertAlmostEqual(R['levels'][3]['rel_err'], 0.15, delta=0.02)

    def test_lateral_command_fails(self):
        build(self.d, fxy_peak=6.0)
        rc, R = self.run_a()
        self.assertFalse(R['C4']['passed'])
        self.assertTrue(R['C2']['passed'])


# ---------------------------------------------------------------- dry_run_timing
class TestDryRunTiming(unittest.TestCase):
    def test_latency_wrapper(self):
        lat = DRT.Latency.__new__(DRT.Latency)
        lat.dist = {k: np.array([0.001 * (i + 1)]) for i, k in enumerate(('pom', 'nominal', 'write', 'monitor', 'other'))}
        lat.rng, lat.counts, lat.seed, lat.source = np.random.default_rng(0), {k: 0 for k in lat.dist}, 0, 'test'
        slept = []
        m = DRT.add_latency(make_module(FakeWorld()), lat, sleep=slept.append)
        m.pom.frame('robot')
        m.maneuver.desired()
        m.uavpos.uav_input()
        m.maneuver.goto(0, 0, 1, 0, 1.0, ack=True)
        pub = m.uavpos.reference('noc_ref')
        self.assertEqual(pub.name, 'genomix/uavpos/noc_ref')
        self.assertEqual(slept, [0.001, 0.002, 0.004, 0.005])
        self.assertEqual(lat.counts['monitor'], 1)


if __name__ == '__main__':
    unittest.main()
