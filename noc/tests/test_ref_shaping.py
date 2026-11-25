import unittest

import numpy as np

from noc.common import ref_shaping as R
from noc.common.params import MASS

KBAR_P = np.array([5.0, 5.0, 25.0])     # uavpos Kpxy, Kpxy, Kpz (af_on_baseline.json)
KBAR_V = np.array([7.0, 7.0, 18.0])     # uavpos Kvxy, Kvxy, Kvz


class TestShapedReference(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(0)

    def _case(self):
        r = self.rng
        return dict(p=r.normal(size=3), v=r.normal(size=3), p_d=r.normal(size=3), v_d=r.normal(size=3),
                    a_d=r.normal(size=3), K=r.uniform(1, 40, 3), K_v=r.uniform(1, 30, 3))

    def test_uavpos_law_gives_per_axis_impedance(self):
        for _ in range(200):
            c = self._case()
            p_r, v_r, a_r = R.shaped_reference(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], c['K'], c['K_v'],
                                               KBAR_P, KBAR_V)
            f = R.uavpos_force(c['p'], c['v'], p_r, v_r, a_r, KBAR_P, KBAR_V, MASS)
            f_ref = R.impedance_force(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], c['K'], c['K_v'], MASS)
            np.testing.assert_allclose(f, f_ref, rtol=0, atol=1e-12)

    def test_full_matrix_gains(self):
        c = self._case()
        A = self.rng.normal(size=(3, 3))
        K = A @ A.T + 3 * np.eye(3)
        Kb = np.diag(KBAR_P) + 0.5 * np.ones((3, 3))
        p_r, v_r, a_r = R.shaped_reference(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], K, c['K_v'], Kb, KBAR_V)
        f = R.uavpos_force(c['p'], c['v'], p_r, v_r, a_r, Kb, KBAR_V, MASS)
        f_ref = R.impedance_force(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], K, c['K_v'], MASS)
        np.testing.assert_allclose(f, f_ref, rtol=0, atol=1e-12)

    def test_identity_when_K_equals_Kbar(self):
        for _ in range(50):
            c = self._case()
            p_r, v_r, a_r = R.shaped_reference(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], KBAR_P, KBAR_V,
                                               KBAR_P, KBAR_V)
            np.testing.assert_allclose(p_r, c['p_d'], rtol=0, atol=1e-12)
            np.testing.assert_allclose(v_r, c['v_d'], rtol=0, atol=1e-12)
            np.testing.assert_array_equal(a_r, c['a_d'])

    def test_axes_independent(self):
        # changing K_y moves only the y component of p_r
        c = self._case()
        K1, K2 = np.array([5.0, 5.0, 25.0]), np.array([5.0, 10.0, 25.0])
        r1 = R.shaped_reference(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], K1, KBAR_V, KBAR_P, KBAR_V)
        r2 = R.shaped_reference(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], K2, KBAR_V, KBAR_P, KBAR_V)
        self.assertEqual(r1[0][0], r2[0][0])
        self.assertEqual(r1[0][2], r2[0][2])
        self.assertNotEqual(r1[0][1], r2[0][1])

    def test_zero_K_means_reference_at_p(self):
        c = self._case()
        p_r, v_r, _ = R.shaped_reference(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], 0.0, 0.0, KBAR_P, KBAR_V)
        np.testing.assert_array_equal(p_r, c['p'])
        np.testing.assert_array_equal(v_r, c['v'])

    def test_input_checks(self):
        c = self._case()
        with self.assertRaises(ValueError):
            R.shaped_reference(c['p'], c['v'], c['p_d'], c['v_d'], c['a_d'], c['K'], c['K_v'], [5, 0, 25], KBAR_V)
        with self.assertRaises(ValueError):
            R.shaped_reference([0, 0], c['v'], c['p_d'], c['v_d'], c['a_d'], c['K'], c['K_v'], KBAR_P, KBAR_V)
        with self.assertRaises(ValueError):
            R.shaped_reference(c['p'], c['v'], [0, np.nan, 0], c['v_d'], c['a_d'], c['K'], c['K_v'], KBAR_P, KBAR_V)
        with self.assertRaises(ValueError):
            R.as_matrix(np.ones((2, 2)))


if __name__ == '__main__':
    unittest.main()
