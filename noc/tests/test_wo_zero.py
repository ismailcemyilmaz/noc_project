"""WO zero on stillness in the shared runner (noc/common/impedance_flight.py WoZeroGate):
set_wo_zero once |pom vel| < 0.02 m/s for >= 2 s, at most 10 s after the planned time; the scenario
clock pauses while waiting; the condition goes to meta.json."""

import json
import os
import shutil
import tempfile
import unittest
from unittest import mock

import numpy as np

from noc.common import impedance_flight as IF
from noc.common import setup_06a
from noc.tests import t06_k_sweep as T
from noc.tests.fake_ft import FakeFtLogger
from noc.tests.fake_genomix import make_module, FakeWorld

DT = 0.02
NOSLEEP = lambda s: None
RTF = dict(window=0.7, inst_mean=0.7, error=None, n=10)


Z3 = [0.0, 0.0, 0.0]


def feed(gate, speeds, t0=0.0, dt=DT, errs=None):
    """Feed |v| (and |p - p_d|) along x, one per period; returns (t, decision) of the first decision
    or (None, None)."""
    for i, s in enumerate(speeds):
        t = t0 + i * dt
        e = 0.0 if errs is None else errs[i]
        d = gate.update(t, [s, 0.0, 0.0], [e, 0.0, 0.0])
        if d is not None:
            return t, d
    return None, None


class TestGate(unittest.TestCase):
    def test_still_before_planned_calls_at_planned(self):
        g = IF.WoZeroGate(20.0)
        t, d = feed(g, [0.0] * 2000)
        self.assertAlmostEqual(t, 20.0)
        self.assertEqual(d['condition'], 'still')
        self.assertAlmostEqual(d['waited_s'], 0.0)
        self.assertGreaterEqual(d['still_for_s'], 2.0)

    def test_still_starts_after_planned(self):
        g = IF.WoZeroGate(20.0)
        sp = [0.05 if i * DT < 23.0 else 0.01 for i in range(2000)]
        t, d = feed(g, sp)
        self.assertEqual(d['condition'], 'still')
        self.assertAlmostEqual(t, 25.0, places=6)              # 23 s + 2 s of stillness
        self.assertAlmostEqual(d['waited_s'], 5.0, places=6)
        self.assertAlmostEqual(d['speed_max_while_waiting'], 0.05)
        self.assertAlmostEqual(d['speed_at_call'], 0.01)

    def test_threshold_is_strict(self):
        g = IF.WoZeroGate(0.0)
        t, d = feed(g, [0.02] * 1000)                          # exactly at the threshold: not still
        self.assertEqual(d['condition'], 'timeout')
        self.assertAlmostEqual(t, 10.0, places=6)

    def test_norm_of_vector(self):
        g = IF.WoZeroGate(0.0)
        d = None
        for i in range(600):                                   # each axis 0.015 m/s, |v| = 0.026 > 0.02
            d = d or g.update(i * DT, [0.015, 0.015, 0.0], Z3)
        self.assertEqual(d['condition'], 'timeout')

    def test_interrupted_stillness_restarts(self):
        g = IF.WoZeroGate(0.0)
        sp = [0.0] * 90 + [0.03] + [0.0] * 200                 # 1.8 s still, one fast sample, then still
        t, d = feed(g, sp)
        self.assertEqual(d['condition'], 'still')
        self.assertAlmostEqual(t, 91 * DT + 2.0, places=6)

    def test_invalid_velocity_breaks_stillness(self):
        g = IF.WoZeroGate(0.0)
        for i in range(90):
            g.update(i * DT, Z3, Z3)
        g.update(90 * DT, [np.nan, 0.0, 0.0], Z3)
        d = None
        i = 91
        while d is None:
            d = g.update(i * DT, Z3, Z3)
            i += 1
        self.assertAlmostEqual(d['t_call'], 91 * DT + 2.0, places=6)

    def test_timeout_when_never_still(self):
        g = IF.WoZeroGate(20.0)
        t, d = feed(g, [0.1] * 2000)
        self.assertEqual(d['condition'], 'timeout')
        self.assertAlmostEqual(t, 30.0, places=6)
        self.assertAlmostEqual(d['waited_s'], 10.0, places=6)
        self.assertAlmostEqual(d['still_for_s'], 0.0)

    def test_decides_once_and_records_during_zero(self):
        g = IF.WoZeroGate(0.0, duration=2.0)
        t, d = feed(g, [0.0] * 200)                            # decision at 2.0 s
        self.assertIsNone(g.update(t + DT, Z3, Z3))
        for i in range(2, 200):
            self.assertIsNone(g.update(t + i * DT, [0.004, 0.0, 0.0], [0.0, 0.003, 0.0]))
        dz = g.describe()['during_zero']
        self.assertAlmostEqual(dz['speed_max_m_s'], 0.004)
        self.assertAlmostEqual(dz['err_max_m'], 0.003)
        self.assertEqual(dz['n_periods'], 100)                 # t_call + 0.02 .. t_call + 2.0


class TestGatePositionError(unittest.TestCase):
    def test_slow_but_offset_is_not_still(self):
        # t05/t06 zero windows: |v| ~ 0.01 m/s (below 0.02) but e_x ~ 0.03 m -> must not count as still
        g = IF.WoZeroGate(20.0)
        t, d = feed(g, [0.01] * 2000, errs=[0.03] * 2000)
        self.assertEqual(d['condition'], 'timeout')
        self.assertAlmostEqual(t, 30.0, places=6)
        self.assertAlmostEqual(d['err_at_call'], 0.03)
        self.assertAlmostEqual(d['err_max_while_waiting'], 0.03)

    def test_both_needed_and_settling_after_planned(self):
        g = IF.WoZeroGate(20.0)
        n = 2000
        err = [0.02 if i * DT < 24.0 else 0.005 for i in range(n)]   # |v| still from the start, e settles at 24 s
        t, d = feed(g, [0.0] * n, errs=err)
        self.assertEqual(d['condition'], 'still')
        self.assertAlmostEqual(t, 26.0, places=6)
        self.assertAlmostEqual(d['err_at_call'], 0.005)

    def test_error_threshold_strict_and_norm(self):
        g = IF.WoZeroGate(0.0)
        t, d = feed(g, [0.0] * 1000, errs=[0.01] * 1000)          # exactly 0.01 m: not settled
        self.assertEqual(d['condition'], 'timeout')
        g = IF.WoZeroGate(0.0)
        d = None
        for i in range(600):                                        # 0.008 per axis -> |e| = 0.0113 m
            d = d or g.update(i * DT, Z3, [0.008, 0.008, 0.0])
        self.assertEqual(d['condition'], 'timeout')

    def test_invalid_position_error_breaks_stillness(self):
        g = IF.WoZeroGate(0.0)
        for i in range(90):
            g.update(i * DT, Z3, Z3)
        g.update(90 * DT, Z3, [np.nan, 0.0, 0.0])
        d, i = None, 91
        while d is None:
            d = g.update(i * DT, Z3, Z3)
            i += 1
        self.assertAlmostEqual(d['t_call'], 91 * DT + 2.0, places=6)

    def test_describe(self):
        g = IF.WoZeroGate(0.0)
        self.assertEqual(g.describe()['e_max_m'], 0.01)
        self.assertIn('|p - p_d| < 0.01 m', g.describe()['rule'])


class TestShiftScenario(unittest.TestCase):
    def test_shift_after_planned_only(self):
        sc = dict(gotos=[dict(t=2.0, args=[0, 0, 1, 0, 5], role='takeoff'), dict(t=34.0, args=[1, 0, 1, 0, 2])],
                  wo_zero=[20.0, 2.0], windows=dict(A=[10.0, 19.0], B=[26.0, 34.0]), stop=50.0)
        s = IF.shift_scenario(sc, 20.0, 3.5)
        self.assertEqual([g['t'] for g in s['gotos']], [2.0, 37.5])
        self.assertEqual(s['windows'], dict(A=[10.0, 19.0], B=[29.5, 37.5]))
        self.assertEqual(s['wo_zero'], [23.5, 2.0])
        self.assertEqual(s['stop'], 53.5)
        self.assertEqual(sc['gotos'][1]['t'], 34.0)            # input untouched


class MovingWorld(FakeWorld):
    """FakeWorld whose REPORTED pom velocity is v_moving along x until about loop time `still_from`
    (counted from pom.frame calls; the loop reads pom once per period, preflight / snapshots add a few).
    The world state itself is not changed, so p - p_d stays as in FakeWorld."""

    def __init__(self, v_moving, still_from=None):
        super().__init__()
        self.v_moving, self.still_from = v_moving, still_from
        self.pom_reads = 0

    def reported_vx(self):
        if self.still_from is not None and self.pom_reads * DT >= self.still_from:
            return 0.0
        return self.v_moving


class _Flight(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def fly(self, w):
        w.des_valid_after_goto = True
        mod = make_module(w)
        frame = mod.pom.frame

        def counting_frame(port):
            out = frame(port)
            if isinstance(w, MovingWorld):
                w.pom_reads += 1
                out['frame']['vel']['vx'] = w.reported_vx()
            return out
        mod.pom.frame = counting_frame
        mk = lambda path, where: FakeFtLogger(path, world=w, f_contact=-1.0)
        out = os.path.join(self.tmp, 'run')
        with mock.patch.multiple(T, OUT_DIR=out, CHECK_DIR=os.path.join(self.tmp, 'chk'), PACE=False, FT_WAIT_S=2.0), \
                mock.patch.object(setup_06a.time, 'sleep', NOSLEEP):
            rc = T.run_flight(load=lambda d, h=None: mod, make_logger=mk, fetch_logs=lambda d: {},
                              read_rtf=lambda wh: dict(RTF))
        with open(os.path.join(out, 'meta.json')) as f:
            meta = json.load(f)
        with open(os.path.join(out, 'events.json')) as f:
            events = json.load(f)
        d = dict(np.load(os.path.join(out, T.NPZ_NAME)))
        return rc, mod, meta, events, d

    def check_common(self, rc, mod, meta, events, d, shift):
        self.assertEqual(rc, 0, meta.get('abort') or meta.get('error'))
        self.assertIsNone(meta.get('finalize_error'))
        wz = meta['wo_zero']
        self.assertTrue(wz['called'])
        self.assertAlmostEqual(wz['shift_s'], shift, places=6)
        self.assertEqual(mod.world.wo_zero_calls, [(2.0, True)])
        planned = meta['scenario_planned']
        sc = meta['scenario']
        self.assertEqual(sc, IF.shift_scenario(planned, planned['wo_zero'][0], wz['shift_s']))
        # loop-time events follow the shifted scenario
        z = [e for e in events if e['name'] == 'phynt.set_wo_zero(ack)']
        self.assertEqual(len(z), 1)
        self.assertAlmostEqual(z[0]['t_nominal'], planned['wo_zero'][0] + shift, places=6)
        self.assertAlmostEqual(z[0]['args']['t_scenario'], planned['wo_zero'][0], places=6)
        self.assertEqual(z[0]['args']['condition'], wz['condition'])
        gotos = [e for e in events if e['name'] == 'maneuver.goto(ack)']
        self.assertEqual([round(e['t_nominal'], 6) for e in gotos], [round(g['t'], 6) for g in sc['gotos']])
        for name, (a, b) in sc['windows'].items():
            st = [e for e in events if e['name'] == f'window {name} start'][0]
            self.assertAlmostEqual(st['t_nominal'], a, delta=DT + 1e-9)
        # npz: loop time vs scenario time
        tn, tsc = d['t_nominal'], d['t_scenario']
        self.assertAlmostEqual(tn[-1] - tsc[-1], shift, places=6)
        self.assertAlmostEqual(tsc[-1], planned['stop'] - DT, places=6)
        self.assertTrue(np.all(np.diff(tn) > 0))
        self.assertTrue(np.all(np.diff(tsc) >= -1e-12))
        # the K policy runs on scenario time: hold levels match the planned segments in t_scenario
        K = d['loop.K']
        for lv in meta['levels'][:-1]:
            a, b = lv['hold_nominal']
            m = (tsc >= a + 0.05) & (tsc < b - 0.05)
            np.testing.assert_allclose(K[m, 0], lv['K_x'])
        before = tn < planned['wo_zero'][0] + shift
        np.testing.assert_allclose(K[before, 0], 5.0)          # Kbar until the zero (no sweep while waiting)
        return wz


class TestRunnerStill(_Flight):
    def test_still_no_shift(self):
        rc, mod, meta, events, d = self.fly(FakeWorld())
        wz = self.check_common(rc, mod, meta, events, d, 0.0)
        self.assertEqual(wz['condition'], 'still')
        self.assertEqual(wz['decision']['condition'], 'still')
        self.assertEqual(meta['scenario'], meta['scenario_planned'])
        self.assertEqual(wz['v_max_m_s'], 0.02)
        self.assertEqual(wz['e_max_m'], 0.01)
        self.assertLess(wz['decision']['err_at_call'], 0.01)
        self.assertEqual(wz['still_s'], 2.0)
        self.assertEqual(wz['max_wait_s'], 10.0)


class TestRunnerTimeout(_Flight):
    def test_moving_timeout_shift_10s(self):
        rc, mod, meta, events, d = self.fly(MovingWorld(0.05))
        wz = self.check_common(rc, mod, meta, events, d, 10.0)
        self.assertEqual(wz['condition'], 'timeout')
        self.assertAlmostEqual(wz['decision']['speed_at_call'], 0.05)
        self.assertAlmostEqual(wz['decision']['still_for_s'], 0.0)


class TestRunnerLateStill(_Flight):
    def test_still_after_planned(self):
        rc, mod, meta, events, d = self.fly(MovingWorld(0.05, still_from=24.0))
        wz = meta['wo_zero']
        self.assertEqual(wz['condition'], 'still')
        self.assertGreater(wz['shift_s'], 2.0)
        self.assertLess(wz['shift_s'], 10.0)
        self.check_common(rc, mod, meta, events, d, wz['shift_s'])
        self.assertGreaterEqual(wz['decision']['still_for_s'], 2.0 - 1e-9)


if __name__ == '__main__':
    unittest.main()
