"""a05_impedance_baseline on a synthetic log directory with known force, RTF and rotor speeds."""

import json
import os
import shutil
import tempfile
import unittest

import numpy as np

from noc.analysis import a05_impedance_baseline as A
from noc.tests.fake_ft import wrench_line


def build(d, F=-0.92, rtf=0.7, rotor=71.0, rotor_peak=None, spike=True, abort=None, seed=0):
    """Wall timeline from the criteria file, simulation time = 100 + rtf * (wall - w0)."""
    crit, _ = A.load_criteria()
    tl = crit['timeline_nominal_s']
    w0 = 1.79e9
    rng = np.random.default_rng(seed)
    ev = []
    for g in tl['gotos']:
        ev.append(dict(name='maneuver.goto(ack)', t_nominal=g[0], wall_start=w0 + g[0], wall_end=w0 + g[0] + 0.002,
                       args={'args': g[1:]}))
    for k, (a, b) in tl['windows'].items():
        ev.append(dict(name=f'window {k} start', t_nominal=a, wall_start=w0 + a, wall_end=w0 + a))
        ev.append(dict(name=f'window {k} end', t_nominal=b, wall_start=w0 + b, wall_end=w0 + b))
    with open(os.path.join(d, 'events.json'), 'w') as f:
        json.dump(ev, f)
    with open(os.path.join(d, 'meta.json'), 'w') as f:
        json.dump(dict(git_rev='test', where='host', mode='impedance', abort=abort, error=None,
                       read_error_counts={}, rtf=dict(start=dict(window=rtf), end=dict(window=rtf))), f)
    c_on, c_off = w0 + 48.0, w0 + 78.0          # contact: end of approach goto .. retreat goto
    # F/T at 500 Hz of simulation time
    st = np.arange(100.0, 100.0 + rtf * 100.0, 0.002)
    tw = w0 + (st - 100.0) / rtf
    fx = np.where((tw >= c_on) & (tw < c_off), F, 0.0) + rng.normal(0, 0.05, st.size)
    if spike:
        k = np.argmin(np.abs(tw - (w0 + 74.0)))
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
        f.write('ts x y z roll pitch yaw\n')
        for r in zip(t, x, 0 * t, z, 0 * t, 0 * t, 0 * t):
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


class TestEndToEnd(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.out = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)
        shutil.rmtree(self.out, ignore_errors=True)

    def run_a(self):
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
