"""t05_impedance_baseline and setup_06a impedance mode: dry runs with fake genomix / fake F/T.

Chain under test: maneuver -> ManeuverHold -> ConstantK -> reference shaping -> noc publisher ->
uavpos.reference (fake uavpos law + rigid body integrates every write); phynt WO only.
The fake maneuver behaves like the real one: desired.pos only while a motion runs."""

import json
import os
import shutil
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from noc.common import setup_06a
from noc.tests import t05_impedance_baseline as T
from noc.tests.fake_genomix import make_module, FakeWorld
from noc.tests.fake_ft import FakeFtLogger

RTF = dict(window=0.7, inst_mean=0.7, error=None, n=10)
NOSLEEP = lambda s: None


def world(**kw):
    w = FakeWorld()
    w.des_valid_after_goto = True
    for k, v in kw.items():
        setattr(w, k, v)
    return w


class TestFakeManeuver(unittest.TestCase):
    def test_desired_only_during_motion(self):
        m = make_module(world())
        self.assertIsNone(m.maneuver.desired()['desired']['pos'])
        m.maneuver.goto(0.0, 0.0, 0.21, 0, 1.0, ack=True)                   # zero-length (ground)
        self.assertIsNone(m.maneuver.desired()['desired']['pos'])
        m.maneuver.goto(0.0, 0.0, 1.0, 0, 1.0, ack=True)
        self.assertIsNotNone(m.maneuver.desired()['desired']['pos'])
        for _ in range(400):
            m.pom.frame('robot')
        self.assertIsNone(m.maneuver.desired()['desired']['pos'])           # empty after the motion


class TestSetupModes(unittest.TestCase):
    def test_admittance_default_unchanged(self):
        m = make_module(world())
        rep = setup_06a.setup(m)
        self.assertEqual(rep['mode'], 'admittance')
        self.assertEqual(setup_06a.after_start(m)['mode'], 'admittance')
        self.assertEqual(m.world.uavpos_connections, [])
        self.assertEqual(m.world.phynt_enable_calls, [])

    def test_bad_mode(self):
        with self.assertRaises(ValueError):
            setup_06a.setup(make_module(world()), 'hybrid')

    def test_impedance_setup_checks_kixy(self):
        self.assertTrue(setup_06a.setup(make_module(world()), 'impedance')['gains_after_setup']['Kixy_zero'])
        w = world()
        w.servo_gain['Kixy'] = 0.5
        with self.assertRaises(setup_06a.ModeError):
            setup_06a.setup(make_module(w), 'impedance')

    def test_impedance_without_publisher_refused(self):
        m = make_module(world())
        with self.assertRaises(setup_06a.ModeError) as cm:
            setup_06a.after_start(m, 'impedance', sleep=NOSLEEP)
        self.assertEqual(m.world.uavpos_connections, [])                     # never maneuver/desired
        self.assertEqual(cm.exception.report['phynt_enable']['sent'], {'wo': True, 'af': False})

    def test_impedance_with_publisher(self):
        m = make_module(world())
        setup_06a.setup(m, 'impedance')
        loop, writer, nominal = T.build_loop(m, setup_06a.GAINS_06A)
        with mock.patch.object(setup_06a.time, 'sleep', NOSLEEP):
            rep = T.connect_chain(m, loop, writer)
        self.assertEqual(m.world.uavpos_connections[-1], {'local': 'reference', 'remote': writer.port})
        self.assertTrue(rep['verify']['pos_equals_written'])
        self.assertTrue(rep['verify']['uav_input_advancing'])
        self.assertEqual(m.world.phynt_enable_calls, [{'wo': True, 'af': False}])
        self.assertIn('phynt_log_info_before_af_off', rep)
        self.assertIn('phynt_log_info_after_connect', rep)


class _Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_t05(self, w=None, check=False, logger_kw=None, mod=None, extra=()):
        w = w or world()
        mod = mod or make_module(w)
        rtf_calls = []

        def rtf(where):
            rtf_calls.append(where)
            return dict(RTF)
        mk = lambda path, where: FakeFtLogger(path, world=w, f_contact=-0.92, **(logger_kw or {}))
        patches = [mock.patch.multiple(T, OUT_DIR=os.path.join(self.tmp, 'run'), CHECK_DIR=os.path.join(self.tmp, 'chk'),
                                       PACE=False, FT_WAIT_S=2.0),
                   mock.patch.object(setup_06a.time, 'sleep', NOSLEEP), *extra]
        for p in patches:
            p.start()
        try:
            rc = (T.run_check if check else T.run_flight)(load=lambda d, h=None: mod, make_logger=mk,
                                                         fetch_logs=lambda d: {}, read_rtf=rtf)
        finally:
            for p in patches:
                p.stop()
        return rc, mod, rtf_calls

    def meta(self, sub='run', name='meta.json'):
        with open(os.path.join(self.tmp, sub, name)) as f:
            return json.load(f)

    def npz(self):
        return np.load(os.path.join(self.tmp, 'run', T.NPZ_NAME))


class TestCheck(_Base):
    def test_check_ground_loop_and_probe(self):
        rc, mod, rtf_calls = self.run_t05(check=True)
        res = self.meta('chk', 'check.json')
        self.assertEqual(rc, 0, res.get('error'))
        self.assertTrue(res['ft_stream']['ok'])
        self.assertLess(res['ground_loop']['max_abs_p_r_minus_p_d'], 1e-9)
        self.assertEqual(res['ground_loop']['errors'], [])
        self.assertEqual(res['ground_loop']['policy']['name'], 'constant')
        pr = res['phynt_af0_probe']
        self.assertGreater(pr['summary']['n_motion'], 0)
        self.assertIn('best_shift_periods', pr['summary'])
        self.assertEqual(mod.world.uavpos_connections[-1]['remote'], 'genomix/uavpos/noc_ref')
        self.assertLess(mod.world.pos[2], 0.5)                       # stayed on the ground
        self.assertLess(abs(mod.world.pos[0]), 0.05)                 # probe goto not followed by uavpos
        self.assertEqual(rtf_calls, ['container', 'container'])


class TestFlight(_Base):
    def test_flight(self):
        rc, mod, rtf_calls = self.run_t05()
        meta = self.meta()
        self.assertEqual(rc, 0, meta.get('abort') or meta.get('error'))
        self.assertIsNone(meta['abort'])
        self.assertEqual(rtf_calls, ['container', 'container'])
        self.assertEqual(meta['policy']['name'], 'constant')
        self.assertIn('noc publisher', meta['chain'])
        self.assertIn('external_wrench', meta['wo_record'])
        self.assertTrue(np.all(self.npz()['ext_wrench.valid.force']))       # WO recorded every period
        self.assertEqual(mod.world.gain_calls, [])
        self.assertEqual(mod.world.af_calls, [])
        cfg = T.load_criteria()
        self.assertEqual([g[:3] for g in mod.world.gotos], [g[1][:3] for g in cfg['gotos']])
        d = self.npz()
        for k in ('pom.pos', 'man_des.pos', 'uavpos_ref.pos', 'uav_input.thrust', 'ext_wrench.force',
                  'rotor_meas.velocity', 'ft.last.fx', 'loop.K', 'loop.K_v', 'loop.p_r', 'loop.p_d',
                  'loop.period_s', 'loop.write_s', 'loop.nominal_live'):
            self.assertIn(k, d.files)
        np.testing.assert_array_equal(np.unique(d['loop.K'], axis=0), [[5.0, 5.0, 25.0]])
        self.assertTrue(np.all(np.isfinite(d['loop.p_r'])))                      # never an idle reference
        np.testing.assert_allclose(d['loop.p_r'], d['loop.p_d'], atol=1e-12)       # ConstantK identity
        live = d['loop.nominal_live']
        self.assertTrue(live.any() and (~live).any())                             # maneuver idle part held
        x = d['pom.pos'][:, 0]
        self.assertGreater(x.max(), 1.5)                                          # reached the contact point
        self.assertIn('contact', meta['verify'])
        self.assertTrue(meta['verify']['contact']['pos_equals_written'])

    def test_large_force_and_rotor_do_not_abort(self):
        w = world()
        w.f_ext[:] = [20.0, 0.0, 0.0]
        w.rotor_vel = [99.5] * 6
        rc, _, _ = self.run_t05(w)
        self.assertEqual(rc, 0)
        self.assertIsNone(self.meta()['abort'])

    def test_monitoring_read_error_lands_through_loop(self):
        w = world()
        mod = make_module(w)
        n = {'c': 0}
        orig = mod.uavpos.uav_input

        def ui():
            n['c'] += 1
            if n['c'] == 400:                   # uav_input is read at 10 Hz (~880 calls per flight)
                raise RuntimeError('genomix: connection reset')
            return orig()
        mod.uavpos.uav_input = ui
        rc, _, _ = self.run_t05(w, mod=mod)
        meta = self.meta()
        self.assertEqual(rc, 1)
        self.assertIn('read error uav_input', meta['abort']['reasons'][0])
        self.assertNotIn('restore', meta)                                         # publisher kept
        self.assertEqual(w.gotos[-1][2], 0.0)                                     # land goto
        d = self.npz()
        t_ab = meta['abort']['t_nominal']
        self.assertGreater(d['t_nominal'][-1], t_ab + 8.0)                       # loop ran the landing
        self.assertLess(w.pos[2], 0.3)

    def test_write_error_restores_06a_chain(self):
        w = world()
        mod = make_module(w)
        orig = T.ReferencePublisher.write
        n = {'c': 0}

        def write(self_, *a):
            n['c'] += 1
            if n['c'] == 900:
                raise RuntimeError('publisher closed')
            return orig(self_, *a)
        rc, _, _ = self.run_t05(w, mod=mod, extra=[mock.patch.object(T.ReferencePublisher, 'write', write)])
        meta = self.meta()
        self.assertEqual(rc, 1)
        self.assertIn('loop: write', ' '.join(meta['abort']['reasons']))
        self.assertIn('restore', meta)
        self.assertEqual(w.uavpos_connections[-1]['remote'], 'phynt/desired')
        self.assertEqual(w.phynt_enable_calls[-1], {'wo': True, 'af': True})
        self.assertEqual(w.gotos[-1][2], 0.0)

    def test_exception_in_air_lands_before_stop(self):
        w = world()
        mod = make_module(w)
        calls = []
        orig_goto = mod.maneuver.goto
        n = {'g': 0}

        def goto(*a, **k):
            n['g'] += 1
            calls.append(a)
            if n['g'] == 3:                  # contact goto raises while airborne
                raise RuntimeError('boom')
            return orig_goto(*a, **k)
        mod.maneuver.goto = goto
        mod.stop = lambda: calls.append('stop')
        with self.assertRaises(RuntimeError):
            self.run_t05(w, mod=mod)
        meta = self.meta()
        self.assertEqual(calls[-1], 'stop')
        self.assertEqual(calls[-2][2], 0.0)
        self.assertTrue(meta['safe_land']['done'])
        self.assertEqual(w.uavpos_connections[-1]['remote'], 'phynt/desired')

    def test_silent_ft_refuses_takeoff(self):
        with self.assertRaises(RuntimeError):
            self.run_t05(logger_kw=dict(silent=True))
        meta = self.meta()
        self.assertIn('F/T stream', meta['error'])
        self.assertIn('end', meta['rtf'])

    def test_scenario_in_meta_matches_t04_approach(self):
        from noc.tests import t04_ft_check as T4
        self.run_t05()
        sc = self.meta()['scenario']
        c = [g for g in sc['gotos'] if g['role'] == 'contact'][0]
        t4 = [a for t, a in T4.WAYPOINTS if a[0] == T4.X_CONTACT][0]
        self.assertEqual(tuple(c['args']), tuple(t4))
        f = [g for g in sc['gotos'] if g['role'] == 'free'][0]
        self.assertEqual(f['args'][0], [a for t, a in T4.WAYPOINTS if a[0] == T4.X_FREE][0][0])


class TestDockerFtLogger(unittest.TestCase):
    def test_command_and_stop(self):
        path = os.path.join(T.REPO, 'logs', 'noc', 't05_baseline', 'ft.log')
        runs = []
        lg = T.DockerFtLogger(path, run=lambda c, **k: runs.append(c) or SimpleNamespace(returncode=0))
        self.assertEqual(lg.cmd[:6], ['docker', 'exec', 'tk3lab', 'setsid', '-w', 'sh'])
        self.assertIn('/shared-workspace/logs/noc/t05_baseline/ft.log', lg.cmd[-1])
        lg.stop()
        self.assertEqual(runs, [])

    def test_outside_repo_refused(self):
        with self.assertRaises(ValueError):
            T.DockerFtLogger('/tmp/ft.log')


if __name__ == '__main__':
    unittest.main()
