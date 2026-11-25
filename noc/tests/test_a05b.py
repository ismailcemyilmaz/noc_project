"""a05b_diagnosis / a05b_ref_shaping helpers on synthetic data with known answers."""

import math
import unittest

import numpy as np

from noc.analysis import a05b_diagnosis as A
from noc.analysis import a05b_ref_shaping as R
from noc.analysis.baseline_06a import rpy_to_R


class TestHelpers(unittest.TestCase):
    def test_slope0_exact(self):
        g = np.linspace(-1, 1, 101)
        r = A.slope0(0.45 * g, g)
        self.assertAlmostEqual(r['c'], 0.45, places=12)
        self.assertAlmostEqual(r['r2'], 1.0, places=12)

    def test_quat_matches_rpy(self):
        rng = np.random.default_rng(1)
        rpy = rng.uniform(-0.5, 0.5, (20, 3))
        Rr = rpy_to_R(*rpy.T)
        r, p, y = rpy.T
        cr, sr, cp, sp, cy, sy = np.cos(r / 2), np.sin(r / 2), np.cos(p / 2), np.sin(p / 2), np.cos(y / 2), np.sin(y / 2)
        q = np.c_[cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                  cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]
        np.testing.assert_allclose(A.quat_to_R(q), Rr, atol=1e-12)

    def test_time_scale_recovers_s(self):
        """Pose sampled on the wall clock while the simulated body runs at s x real time;
        the gyro reports the simulated rate. Slope must be s; 1 at real time."""
        for s in (1.0, 0.69):
            tw = np.arange(0, 30, 0.001)
            to = np.arange(0, 30, 0.01)
            w = 2 * math.pi * 0.7
            ang = 0.1 * np.sin(w * s * to)
            gyro = 0.1 * w * np.cos(w * s * tw)
            r = A.time_scale(tw, [gyro], to, [ang], 1.0, 29.0)
            self.assertAlmostEqual(r['c'], s, delta=0.01)

    def test_momentum_slope_is_s_squared(self):
        """m y'' = F in sim time, observed on the wall clock with t_sim = s t_wall:
        m dv_wall / impulse_wall = s^2. No disturbance -> bias 0."""
        m, s = 2.72, 0.69
        t = np.arange(0, 40, 0.001)
        y = 0.2 * np.sin(1.3 * s * t)
        F = -m * 0.2 * 1.3 ** 2 * np.sin(1.3 * s * t)     # m Y''(tau), tau = s t
        r = A.momentum(t, F, t, y, 1.0, 39.0, m)
        self.assertAlmostEqual(r['c'], s * s, delta=0.01)
        self.assertAlmostEqual(r['bias_N'], 0.0, delta=0.01)
        r1 = A.momentum(t, -m * 0.2 * 1.3 ** 2 * np.sin(1.3 * t), t, 0.2 * np.sin(1.3 * t), 1.0, 39.0, m)
        self.assertAlmostEqual(r1['c'], 1.0, delta=0.01)

    def test_held(self):
        ts = np.array([0.0, np.nan, 1.0, 2.0])
        x = np.array([10.0, 99.0, 11.0, 12.0])
        np.testing.assert_array_equal(A.held(ts, x, np.array([0.5, 1.0, 1.99, 5.0])), [10, 11, 11, 12])


class TestXNull(unittest.TestCase):
    def setUp(self):
        t = np.arange(0.0, 60.0, 0.02)
        rng = np.random.default_rng(3)
        self.d = {'pom.ts': t, 'pom.pos': np.c_[0.001 * rng.standard_normal(t.size), np.zeros(t.size), np.ones(t.size)]}
        self.et = dict(switch=0.0, k_changes=[(25.0, 10.0), (50.0, 5.0)],
                       steps=[('y_step a', 3.0, 5.0, 0.0, 0.3), ('y_step b', 30.0, 10.0, 0.0, 0.3)])

    def test_deterministic_and_windows_avoid_k_changes(self):
        r1, s1 = A.x_null(self.d, self.et, 0.0175, seed=0, n=200)
        r2, s2 = A.x_null(self.d, self.et, 0.0175, seed=0, n=200)
        np.testing.assert_array_equal(s1, s2)
        self.assertEqual(r1['n_pairs'], 200)
        for a, b in r1['allowed_tc_rel_switch']:
            for tk, _ in self.et['k_changes']:
                self.assertFalse(a - 5 < tk < b + 5, (a, b, tk))
        # white noise of 1 mm: shifts far below 1.75 cm
        self.assertEqual(r1['observed_percentile'], 100.0)
        self.assertEqual(r1['frac_pairs_over_gate_0p01'], 0.0)

    def test_x_shift_sign(self):
        t = np.arange(0, 10, 0.02)
        x = np.where(t >= 5, 0.02, 0.0)
        self.assertAlmostEqual(A.x_shift(t, x, 5.0), 0.02)


class TestCompare(unittest.TestCase):
    def test_compare(self):
        a = dict(x=1.0, y=[1, 2, dict(z=True)], s='a', n=math.nan)
        self.assertEqual(R.compare(a, dict(a)), [])
        b = dict(x=1.1, y=[1, 2, dict(z=False)], s='a', n=math.nan)
        bad = {k for k, *_ in R.compare(a, b)}
        self.assertEqual(bad, {'x', 'y[2].z'})


if __name__ == '__main__':
    unittest.main()
