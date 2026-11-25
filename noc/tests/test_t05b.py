"""Host dry runs of t05b_ref_shaping_probe: fake genomix with the 05a uavpos force law and
rigid-body translation (noc/tests/fake_genomix.py), full nominal timeline, no pacing."""

import json
import math
import os
import shutil
import tempfile
import unittest
from unittest import mock

import numpy as np

from noc.common.params import MASS
from noc.tests import t05b_ref_shaping_probe as T
from noc.tests.fake_genomix import make_module, FakeWorld


class TestConfigAndSchedule(unittest.TestCase):
    def setUp(self):
        self.cfg = T.load_criteria()

    def test_criteria(self):
        c = self.cfg
        self.assertEqual(c['p95_ms'], 25.0)
        self.assertEqual(c['wn_tol'], 0.20)
        self.assertEqual(c['x_max'], 0.01)
        self.assertEqual(c['gains']['Kixy'], 0.0)
        self.assertEqual(c['gains']['Kiz'], 0.0)
        self.assertAlmostEqual(c['mass'], MASS, places=12)
        self.assertEqual([k for _, _, k in c['y_steps']], [5.0, 5.0, 10.0, 10.0])
        self.assertEqual([y for _, y, _ in c['y_steps']], [0.3, 0.0, 0.3, 0.0])
        self.assertIn('change_log', c['raw'])

    def test_K_vy_rule(self):
        self.assertAlmostEqual(T.K_vy(5.0, self.cfg), 3.688, places=3)
        self.assertAlmostEqual(T.K_vy(10.0, self.cfg), 5.215, places=3)

    def test_schedule(self):
        c = self.cfg
        s = T.schedule(13.0, c)
        np.testing.assert_array_equal(s['K'], [5.0, 5.0, 25.0])
        np.testing.assert_array_equal(s['p_d'], T.HOVER)
        s = T.schedule(16.0, c)
        self.assertEqual(s['p_d'][1], 0.3)
        s = T.schedule(41.0, c)
        self.assertEqual(s['K'][1], 10.0)
        self.assertEqual(s['K'][0], 5.0)
        self.assertAlmostEqual(s['K_v'][1], T.K_vy(10.0, c))
        self.assertEqual(s['K_v'][0], 7.0)
        s = T.schedule(61.0, c)
        self.assertEqual(s['K'][1], 5.0)
        self.assertEqual(s['p_d'][1], 0.0)
        # landing: K = Kbar, min-jerk z from 1 to 0
        s = T.schedule(c['t_land'] + T.LAND_DUR / 2, c)
        np.testing.assert_array_equal(s['K'], c['Kbar_p'])
        self.assertAlmostEqual(s['p_d'][2], 0.5)
        self.assertEqual(T.schedule(c['t_land'] + T.LAND_DUR + 1, c)['p_d'][2], 0.0)
        # abort: hold x, y, land from the abort height
        a = dict(t=20.0, p=np.array([0.1, 0.15, 1.0]))
        s = T.schedule(20.0 + T.ABORT_LAND_DUR, c, a)
        np.testing.assert_allclose(s['p_d'], [0.1, 0.15, 0.0])
        np.testing.assert_array_equal(s['K'], c['Kbar_p'])

    def test_min_jerk_continuity(self):
        for s_t in (0.0, 6.0):
            self.assertEqual(T.min_jerk(1.0, 0.0, s_t, 6.0)[1], 0.0)
        self.assertAlmostEqual(T.min_jerk(1.0, 0.0, 3.0, 6.0)[0], 0.5)

    def test_fit_step_recovers_parameters(self):
        rng = np.random.default_rng(1)
        t = np.arange(0, 10, 0.02)
        # zeta = 0.5 as in t05b. Near zeta = 1, omega_n and zeta trade off in a single step
        # (5 mm white noise gave a 6 % omega_n error at zeta = 0.95), so that case is not asserted.
        for K, z in ((5.0, 0.5), (10.0, 0.5)):
            wn = math.sqrt(K / MASS)
            y = 0.2 * np.where(t >= 2.05, T.step_response(t - 2.05, wn, z), 0) + rng.normal(0, 0.005, t.size)
            f = T.fit_step(t, y, 2.0, 0.0, 0.2, K, MASS, 0.5)
            self.assertLess(abs(f['ratio'] - 1), 0.05, f)
            self.assertLess(abs(f['zeta'] - z), 0.08, f)

    def test_step_response_branches_continuous(self):
        t = np.linspace(0, 5, 50)
        a = T.step_response(t, 2.0, 1.0 - 1e-5)
        b = T.step_response(t, 2.0, 1.0)
        c = T.step_response(t, 2.0, 1.0 + 1e-5)
        np.testing.assert_allclose(a, b, atol=1e-4)
        np.testing.assert_allclose(c, b, atol=1e-4)

    def test_state_fields_complete(self):
        f = T.state_fields(np.ones(3), np.zeros(3), np.zeros(3))
        self.assertEqual(set(f), {'pos', 'att', 'vel', 'avel', 'acc', 'aacc', 'jerk', 'snap'})


class _Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp)

    def run_t05b(self, world=None, path='pub', check=False, **patch):
        mod = make_module(world or FakeWorld())
        with mock.patch.multiple(T, OUT_DIR=os.path.join(self.tmp, 'run'), CHECK_DIR=os.path.join(self.tmp, 'chk'),
                                 PACE=False, SETTLE_S=0.0, **patch):
            rc = (T.run_check if check else T.run_flight)(load=lambda d, h=None: mod, path=path,
                                                         fetch_logs=lambda d: {})
        return rc, mod

    def meta(self):
        with open(os.path.join(self.tmp, 'run', 'meta.json')) as f:
            return json.load(f)


class TestDryRunFlight(_Base):
    def _assert_pass(self, rc, mod, path):
        self.assertEqual(rc, 0)
        ev = self.meta()['evaluation']
        self.assertTrue(ev['all_pass'], ev)
        self.assertEqual(len(ev['steps']), 4)
        self.assertEqual([k['K_y'] for k in ev['natural_frequency_per_K']], [5.0, 10.0])
        for k in ev['natural_frequency_per_K']:
            self.assertEqual(k['n_steps'], 2)
            self.assertAlmostEqual(k['mean_ratio'], float(np.mean(k['ratios'])))
        # nominal 0.3 m step at K_y = 10 stays below the 3.5 N lateral-force abort
        self.assertLess(ev['lateral_force']['max_f_cmd_xy_N'], T.SAFETY['f_max'])
        self.assertGreater(ev['lateral_force']['max_f_cmd_xy_N'], 2.5)
        for s in ev['steps']:
            self.assertLess(abs(s['ratio'] - 1), 0.02)      # fake: sample-and-hold only
            self.assertLess(abs(s['zeta'] - 0.5), 0.02)
        for x in ev['x_unaffected']:
            self.assertLess(abs(x['x_mean_shift_m']), 1e-9)
        self.assertLess(mod.world.pos[2], 0.22)              # landed
        g = self.meta()['gains']
        self.assertEqual(g['read_back']['Kiz'], 0.0)
        self.assertEqual(set(g['commanded']), {'Kpxy', 'Kpz', 'Kvxy', 'Kvz', 'Kixy', 'Kiz'})   # not emptied
        self.assertEqual(g['commanded'], g['read_back'])

    def test_pub_path(self):
        rc, mod = self.run_t05b(path='pub')
        self._assert_pass(rc, mod, 'pub')
        self.assertEqual(mod.world.state_calls, 0)
        self.assertEqual(mod.world.uavpos_connections,
                         [{'local': 'reference', 'remote': 'genomix/uavpos/noc_ref'}])

    def test_set_state_path(self):
        rc, mod = self.run_t05b(path='set_state')
        self._assert_pass(rc, mod, 'set_state')
        self.assertEqual(mod.world.pub_writes, 0)
        self.assertGreater(mod.world.state_calls, 3000)

    def test_write_failure_restores_06a_chain(self):
        w = FakeWorld()
        w.write_raise = RuntimeError('port write failed')
        rc, mod = self.run_t05b(w)
        self.assertEqual(rc, 1)
        meta = self.meta()
        self.assertIn('port write failed', meta['abort']['reasons'][-1])
        self.assertIn('uavpos.reference <- phynt/desired', meta['restore'])
        self.assertIn({'local': 'reference', 'remote': 'phynt/desired'}, mod.world.uavpos_connections)
        self.assertEqual(mod.world.gotos[-1][2], 0.0)       # landing goto via maneuver

    def test_safety_trip_lands_with_writer(self):
        calls = {'n': 0}
        real = T.Safety

        class TripAt(real):
            def check(self, row, wo, seg):
                trips, sig = super().check(row, wo, seg)
                calls['n'] += 1
                return (trips + ['test trip']) if calls['n'] == 1000 else trips, sig   # t = 20 s
        rc, mod = self.run_t05b(Safety=TripAt)
        self.assertEqual(rc, 1)
        meta = self.meta()
        self.assertEqual(meta['abort']['t_nominal'], 19.98)
        self.assertIsNone(meta['restore'])
        self.assertLess(mod.world.pos[2], 0.22)              # landed by the writer
        self.assertFalse(meta['evaluation']['no_abort'])


class TestLateralForceAbort(_Base):
    """flight.Safety f_cmd check (|uav_input thrust_xy| > 3.5 N for 5 samples) must still trip
    after the switch to reference shaping, and the writer must land the robot."""

    def test_oversized_step_trips_and_lands(self):
        with open(T.CRITERIA) as f:
            c = json.load(f)
        c['timeline_nominal_s']['y_steps'][2][1] = 0.5      # K_y = 10 step of 0.5 m -> 5 N demand
        path = os.path.join(self.tmp, 'criteria.json')
        with open(path, 'w') as f:
            json.dump(c, f)
        rc, mod = self.run_t05b(CRITERIA=path)
        self.assertEqual(rc, 1)
        meta = self.meta()
        self.assertIsNotNone(meta['abort'])
        self.assertTrue(any('uavpos |thrust_xy|' in r and '> 3.5' in r for r in meta['abort']['reasons']),
                        meta['abort'])
        self.assertGreaterEqual(meta['abort']['t_nominal'], 40.0)
        self.assertLess(meta['abort']['t_nominal'], 40.2)   # within ~5 samples of the step
        self.assertIsNone(meta['restore'])                   # landed by the writer, not the 06a chain
        self.assertLess(mod.world.pos[2], 0.22)
        self.assertFalse(meta['evaluation']['all_pass'])
        with open(os.path.join(self.tmp, 'run', 'events.json')) as f:
            self.assertTrue(any(e['name'].startswith('ABORT: land with shaped writer') for e in json.load(f)))


class TestDryRunCheck(_Base):
    def test_check_both_paths(self):
        for path in ('pub', 'set_state'):
            rc, _ = self.run_t05b(path=path, check=True)
            self.assertEqual(rc, 0, path)
            with open(os.path.join(self.tmp, 'chk', 'check.json')) as f:
                c = json.load(f)
            self.assertTrue(c['get_reference_matches'])
            self.assertEqual(c['write_path'], path)


if __name__ == '__main__':
    unittest.main()
