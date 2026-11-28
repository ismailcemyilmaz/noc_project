"""Formulation A (noc/opt): condensed H, g against acados; QP solvers; N = 1 clip; soft; offset-free;
preview; xi-constant assumption from the t06 levels."""

import dataclasses
import shutil
import tempfile
import unittest

import numpy as np

from noc.common import acados_env as E
from noc.common import params as P
from noc.opt import condensed_a as C
from noc.opt import form_a as A
from noc.opt import preview_a as PV
from noc.opt import xi_assumption as XA

_ENV_ERRS = E.problems()[0]
CFG = A.FormAConfig()
XI = np.full(CFG.N + 1, 0.18)
F_RAMP = np.linspace(1.0, 1.8, CFG.N + 1)


class TestCondensed(unittest.TestCase):
    def test_H_symmetric_positive_definite(self):
        for xi in (0.15, 0.18, 0.2):
            for K0 in (4.0, 10.0):
                H, g = C.cost_matrices(CFG, K0, np.full(CFG.N + 1, xi), F_RAMP)
                self.assertEqual(H.shape, (CFG.N, CFG.N))
                np.testing.assert_array_equal(H, H.T)
                self.assertGreater(np.linalg.eigvalsh(H).min(), 0.0)
                np.linalg.cholesky(H)

    def test_H_formula_matches_roadmap(self):
        # H = 2 (L'(DQD + R)L + S), g = 2 L'(DQ(D1K0 - F) + R1(K0 - Kref)) with D = diag(xi_1..xi_N)
        rng = np.random.default_rng(1)
        xi = rng.uniform(0.15, 0.2, CFG.N + 1)
        H, g = C.cost_matrices(CFG, 6.0, xi, F_RAMP)
        N = CFG.N
        L, D = np.tril(np.ones((N, N))), np.diag(xi[1:])
        H2 = 2 * (L.T @ (D @ (CFG.q * np.eye(N)) @ D + CFG.R * np.eye(N)) @ L + CFG.S * np.eye(N))
        g2 = 2 * L.T @ (D @ (CFG.q * np.eye(N)) @ (D @ np.ones(N) * 6.0 - F_RAMP[1:]) + CFG.R * np.ones(N) * (6.0 - CFG.K_ref))
        np.testing.assert_allclose(H, H2)
        np.testing.assert_allclose(g, g2)

    def test_quadratic_equals_direct_cost(self):
        rng = np.random.default_rng(2)
        u = rng.normal(0, 0.05, CFG.N)
        K, _ = C.trajectory(u, 6.0, 0.2, XI)
        direct = np.sum(CFG.q * (XI[1:] * K[1:] - F_RAMP[1:]) ** 2 + CFG.R * (K[1:] - CFG.K_ref) ** 2) + CFG.S * np.sum(u ** 2)
        const = np.sum(CFG.q * (XI[1:] * 6.0 - F_RAMP[1:]) ** 2 + CFG.R * (6.0 - CFG.K_ref) ** 2)
        self.assertAlmostEqual(C.cost_value(CFG, u, 6.0, XI, F_RAMP) + const, direct, places=9)

    def test_N1_interval(self):
        c1 = dataclasses.replace(CFG, N=1)
        lo, hi = C.interval_N1(c1, 27.75, 0.2, 0.18)
        self.assertAlmostEqual(hi, 5.0 / 0.18)                       # lateral
        lo, hi = C.interval_N1(c1, 6.0, CFG.T_min + 0.0005, 0.18)
        self.assertAlmostEqual(hi, 6.0 + 2 * 0.0005 / 0.18 ** 2)     # tank
        lo, hi = C.interval_N1(c1, 4.05, 0.2, 0.18)
        self.assertEqual(lo, CFG.K_min)

    def test_kv_rule_is_t06(self):
        self.assertAlmostEqual(float(A.kv_rule(4.0)), 2 * 0.7 * np.sqrt(P.MASS * 4.0))
        self.assertAlmostEqual(float(A.kv_rule(4.0)), 4.61787830069178, places=9)   # t06 L1 K_vx (metrics.json)


class TestXiAssumption(unittest.TestCase):
    def test_from_t06(self):
        r = XA.analyse()
        lv = r['levels']
        self.assertEqual([l['K'] for l in lv], [4.0, 6.0, 8.0, 10.0, 12.0])
        self.assertAlmostEqual(lv[0]['xi'], 0.1817, places=4)
        self.assertAlmostEqual(lv[-1]['xi'], 0.1665, places=4)
        up = [p for p in r['adjacent'] if p['dK'] > 0]
        self.assertTrue(all(p['e_xi_N'] > 0 for p in up))           # xi falls with K -> over-prediction
        p = up[0]
        self.assertAlmostEqual(p['e_xi_N'], 6.0 * (lv[0]['xi'] - lv[1]['xi']))
        self.assertAlmostEqual(p['e_tot_N'], p['e_xi_N'] - p['e_mod_N'] * 0 + (p['F_true_model'] - p['F_meas']))
        self.assertLess(r['xi_fit']['slope_m_per_N_per_m'], 0)


def _ramp():
    return PV.ramp_steps(1.0 / 0.18, 1.8 / 0.18, CFG.du_max)


class TestPreviewHelpers(unittest.TestCase):
    def test_ramp_needs_many_steps(self):
        r = _ramp()
        self.assertAlmostEqual(r['dK'], 0.8 / 0.18)
        self.assertEqual(r['steps'], 45)
        self.assertGreater(r['dK'], CFG.du_max)

    def test_step_ref(self):
        np.testing.assert_array_equal(PV.step_ref(np.array([1.95, 2.0, 2.05]), 2.0, 1.0, 1.8), [1.0, 1.8, 1.8])


@unittest.skipIf(_ENV_ERRS, 'acados env not available: ' + '; '.join(_ENV_ERRS))
class TestAcados(unittest.TestCase):
    """Builds four acados solvers (~30 s the first time)."""

    @classmethod
    def setUpClass(cls):
        cls.build = tempfile.mkdtemp()
        cls.h = A.FormA(CFG, build_root=cls.build)
        cls.q = A.FormA(dataclasses.replace(CFG, qp_solver='FULL_CONDENSING_QPOASES'), build_root=cls.build)
        cls.wide_cfg = dataclasses.replace(CFG, K_min=0.0, rate=1e3, T_min=-1e3, r_xy=1e3)
        cls.wide = A.FormA(cls.wide_cfg, build_root=cls.build + '/wide')
        cls.c1 = dataclasses.replace(CFG, N=1)
        cls.n1 = A.FormA(cls.c1, build_root=cls.build + '/n1')

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.build, ignore_errors=True)

    def test_unconstrained_equals_minus_Hinv_g(self):
        for K0, F in ((5.556, F_RAMP), (8.0, np.full(CFG.N + 1, 1.2)), (6.0, 1.0 + 0.5 * np.sin(np.arange(CFG.N + 1) / 3))):
            r = self.wide.solve(K0, 1.0, XI, F)
            self.assertEqual(r['status'], 0)
            H, g = C.cost_matrices(self.wide_cfg, K0, XI, F)
            u = C.unconstrained(H, g)
            self.assertEqual(C.kkt_certificate(self.wide_cfg, r['u'], K0, 1.0, XI, F)['n_active'], 0)
            np.testing.assert_allclose(r['u'], u, atol=1e-6, rtol=0)

    def cases(self):
        N = CFG.N
        fixed = [(27.0, 0.2, 0.18, np.full(N + 1, 6.0), 'lateral'),
                 (6.0, CFG.T_min + 0.002, 0.18, np.full(N + 1, 1.8), 'tank'),
                 (4.3, 0.2, 0.18, np.full(N + 1, 0.3), 'K_min'),
                 (5.556, 0.2, 0.18, np.full(N + 1, 1.8), 'du_max')]
        rng = np.random.default_rng(7)
        rnd = []
        for _ in range(10):
            xi = rng.uniform(0.15, 0.2)
            K0 = rng.uniform(4.2, 25.0)
            F = np.clip(xi * K0 + rng.uniform(-1.5, 1.5) + rng.normal(0, 0.25, N + 1).cumsum(), 0.2, 6.0)
            rnd.append((K0, rng.uniform(0.0105, 0.3), xi, F, None))
        return fixed + rnd

    def test_qpoases_equals_hpipm_with_active_constraints(self):
        seen = set()
        for K0, T0, xi, F, kind in self.cases():
            x = np.full(CFG.N + 1, xi)
            rh, rq = self.h.solve(K0, T0, x, F), self.q.solve(K0, T0, x, F)
            self.assertEqual((rh['status'], rq['status']), (0, 0))
            np.testing.assert_allclose(rh['u'], rq['u'], atol=1e-6, rtol=0)
            kk = C.kkt_certificate(CFG, rh['u'], K0, T0, x, F)
            self.assertLess(kk['max_violation'], 1e-8)
            self.assertLess(kk['max_stationarity'], 1e-5)
            if kind is not None:
                self.assertIn(kind, kk['active'], kind)
            seen |= set(kk['active'])
        self.assertTrue({'lateral', 'tank', 'K_min', 'du_max'} <= seen)

    def test_N1_is_clip(self):
        for K0, T0, xi, F in ((5.556, 0.2, 0.18, 1.8), (5.556, 0.2, 0.18, 1.0), (4.05, 0.2, 0.18, 0.3),
                              (27.5, 0.2, 0.18, 6.0), (5.556, 0.0105, 0.18, 1.8), (7.0, 0.2, 0.17, 1.19)):
            r = self.n1.solve(K0, T0, [xi, xi], [F, F])
            Ks, h, gK, lo, hi = C.clip_N1(self.c1, K0, T0, xi, F)
            self.assertEqual(r['status'], 0)
            self.assertAlmostEqual(r['K'][1], Ks, delta=1e-6)
            # condensed N = 1 agrees: H = h, g = g_K + h K0 (u = K - K0)
            H, g = C.cost_matrices(self.c1, K0, [xi, xi], [F, F])
            self.assertAlmostEqual(H[0, 0], h)
            self.assertAlmostEqual(g[0], gK + h * K0, places=9)

    def test_N1_unclipped_case_is_interior(self):
        r = self.n1.solve(5.556, 0.2, [0.18, 0.18], [1.0, 1.0])
        Ks, h, gK, lo, hi = C.clip_N1(self.c1, 5.556, 0.2, 0.18, 1.0)
        self.assertTrue(lo < -gK / h < hi)
        self.assertAlmostEqual(r['K'][1], -gK / h, delta=1e-6)

    def test_offset_free(self):
        of = A.FormA(dataclasses.replace(CFG, offset_free=True), build_root=self.build + '/of')
        with self.assertRaises(ValueError):
            of.step(6.0, 0.2, 0.18, np.full(CFG.N + 1, 1.0))
        r = of.step(6.0, 0.2, 0.18, np.full(CFG.N + 1, 1.0), F_meas=0.98)
        self.assertAlmostEqual(r['b'], 0.98 - 0.18 * 6.0)
        self.assertEqual(r['f_source'], 'wo')
        self.assertAlmostEqual(r['K_v'], float(A.kv_rule(6.0)))
        self.assertAlmostEqual(A.wo_contact_force(-0.8), 0.8)
        # plant with a bias: offset-free removes the steady error
        fref = lambda t: PV.step_ref(t, 1.0, 1.0, 1.4)
        s0 = PV.simulate(self.h, fref, 5.0, 5.556, 0.2, 0.18, preview=True, bias=-0.1)
        s1 = PV.simulate(of, fref, 5.0, 5.556, 0.2, 0.18, preview=True, bias=-0.1)
        self.assertLess(abs(s1['e'][-1]), 0.01)
        self.assertGreater(abs(s0['e'][-1]), 0.09)
        with self.assertRaises(ValueError):
            A.build_ocp(dataclasses.replace(CFG, f_source='imu'))

    def test_soft_solves_where_hard_fails(self):
        T0 = CFG.T_min - 0.01        # tank already below T_min: hard OCP infeasible
        r = self.h.solve(6.0, T0, XI, np.full(CFG.N + 1, 1.08))
        self.assertNotEqual(r['status'], 0)
        soft = A.FormA(dataclasses.replace(CFG, soft=True), build_root=self.build + '/soft')
        rs = soft.solve(6.0, T0, XI, np.full(CFG.N + 1, 1.08))
        self.assertEqual(rs['status'], 0)
        self.assertTrue(np.all(rs['u'] <= 1e-9))          # it lowers K to refill the tank
        # inactive soft constraints: same solution as hard
        a = self.h.solve(5.556, 0.2, XI, F_RAMP)
        b = soft.solve(5.556, 0.2, XI, F_RAMP)
        np.testing.assert_allclose(a['u'], b['u'], atol=1e-6, rtol=0)

    def test_preview_starts_early_and_tracks_better(self):
        fref = lambda t: PV.step_ref(t, 2.0, 1.0, 1.8)
        K0 = (CFG.q * 0.18 * 1.0 + CFG.R * CFG.K_ref) / (CFG.q * 0.18 ** 2 + CFG.R)
        sp = PV.simulate(self.h, fref, 6.0, K0, 0.2, 0.18, preview=True)
        sn = PV.simulate(self.h, fref, 6.0, K0, 0.2, 0.18, preview=False)
        self.assertLess(PV.first_change_time(sp['t'], sp['K']), 2.0)
        self.assertGreaterEqual(PV.first_change_time(sn['t'], sn['K']), 2.0)
        self.assertLess(sp['rmse'], sn['rmse'])
        self.assertTrue(np.all(np.abs(sp['u']) <= CFG.du_max + 1e-9))
        self.assertTrue(np.all(sp['status'] == 0))


if __name__ == '__main__':
    unittest.main()
