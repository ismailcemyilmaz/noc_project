"""a06b_diagnosis helpers: interval grouping, phase table, tip kinematics, body-x split, line fit."""

import unittest

import numpy as np

from noc.analysis import a06b_diagnosis as D
from noc.analysis.baseline_06a import rpy_to_R
from noc.tests import t06_k_sweep as T


class TestIntervals(unittest.TestCase):
    def test_merge_and_split(self):
        t = np.arange(0, 2, 0.001)
        m = np.zeros(t.size, bool)
        m[100:110] = True
        m[150:160] = True        # 40 ms after the first run -> merged
        m[1500] = True           # isolated sample
        self.assertEqual(D.intervals(t, m), [(100, 159), (1500, 1500)])
        self.assertEqual(D.intervals(t, np.zeros(t.size, bool)), [])


class TestPhases(unittest.TestCase):
    def test_t06_table(self):
        sp = T.make_spec()
        ev = [dict(name=f'window {k} {s}', wall_start=v[i], t_nominal=v[i]) for k, v in sp.scenario['windows'].items()
              for i, s in ((0, 'start'), (1, 'end'))]
        levels = T.level_timestamps(T.nominal_policy(T.load_criteria()), ev)
        tab = D.phase_table(sp.scenario, 35.7, levels)
        self.assertEqual(D.phase_of(13.9, tab), 'yaklaşma: serbest goto x 0→1.2 ve oturma')
        self.assertEqual(D.phase_of(36.0, tab), 'çarpma')
        self.assertEqual(D.phase_of(40.0, tab), 'temas, K̄ (tarama öncesi)')
        self.assertTrue(D.phase_of(44.5, tab).startswith('rampa → L1'))
        self.assertEqual(D.phase_of(100.0, tab), 'seviye tutma L3 (K_x 8)')
        self.assertEqual(D.phase_of(154.0, tab), 'temas, K̄ (tarama sonrası)')
        self.assertEqual(D.phase_of(171.0, tab), 'iniş')
        a = [r[0] for r in tab]
        self.assertEqual(a, sorted(a))

    def test_t05_table(self):
        from noc.tests.t05_impedance_baseline import SCENARIO
        tab = D.phase_table(SCENARIO, 35.5)
        self.assertEqual(D.phase_of(50.0, tab), 'temas, K̄')
        self.assertEqual(D.phase_of(70.0, tab), 'geri çekilme ve FREE2')


class TestKinematics(unittest.TestCase):
    def test_tip_and_split(self):
        th = np.radians([3.0, 8.0])
        R = rpy_to_R(np.zeros(2), th, np.zeros(2))
        tip_x = 1.96
        off = 0.6 * np.cos(th) - 0.125 * np.sin(th)          # x reach of R [0.6, 0, -0.125], pitch nose-down
        pos = np.c_[tip_x - off, [0, 0], [1, 1]]
        tc = D.tip_center(pos, R)
        np.testing.assert_allclose(tc[:, 0], tip_x)
        np.testing.assert_allclose(tc[:, 2], 1 - 0.6 * np.sin(th) - 0.125 * np.cos(th))
        sp = D.xsplit(pos[:, 0], tc[:, 0])
        self.assertAlmostEqual(sp['dx_tip'][1], 0.0)
        self.assertAlmostEqual(sp['dx_offset'][1], sp['dx_body'][1])           # all from the pitch
        self.assertGreater(sp['dx_body'][1], 0.01)

    def test_line_fit(self):
        a, b = D.line_fit([4, 6, 8], [1.0, 1.4, 1.8])
        self.assertAlmostEqual(a, 0.2)
        self.assertAlmostEqual(b, 0.2)


if __name__ == '__main__':
    unittest.main()
