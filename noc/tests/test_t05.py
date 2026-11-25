"""t05_impedance_baseline and setup_06a impedance mode: dry runs with fake genomix / fake F/T."""

import json
import os
import shutil
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from noc.common import setup_06a
from noc.tests import t05_impedance_baseline as T
from noc.tests.fake_genomix import make_module, FakeWorld
from noc.tests.fake_ft import FakeFtLogger

RTF = dict(window=0.7, inst_mean=0.7, error=None, n=10)


def world(**kw):
    w = FakeWorld()
    w.man_des_valid_after_goto = True
    w.des_valid_after_goto = True
    for k, v in kw.items():
        setattr(w, k, v)
    return w


class TestSetupModes(unittest.TestCase):
    def test_admittance_default_unchanged(self):
        m = make_module(world())
        rep = setup_06a.setup(m)
        self.assertEqual(rep['mode'], 'admittance')
        self.assertNotIn('gains_after_setup', rep)
        self.assertEqual(setup_06a.after_start(m)['mode'], 'admittance')
        self.assertEqual(m.world.uavpos_connections, [])
        self.assertEqual(m.world.phynt_enable_calls, [])

    def test_bad_mode(self):
        with self.assertRaises(ValueError):
            setup_06a.setup(make_module(world()), 'hybrid')

    def test_impedance_chain(self):
        m = make_module(world())
        rep = setup_06a.setup(m, 'impedance')
        self.assertTrue(rep['gains_after_setup']['Kixy_zero'])
        a = setup_06a.after_start(m, 'impedance', sleep=lambda s: None)
        self.assertEqual(m.world.phynt_enable_calls, [{'wo': True, 'af': False}])
        self.assertEqual(m.world.uavpos_connections[-1], {'local': 'reference', 'remote': 'maneuver/desired'})
        self.assertIn('hold_goto', a)                       # maneuver idle -> goto current pose first
        self.assertTrue(a['verify']['uavpos_servo_running'])
        self.assertTrue(a['verify']['reference_source_evidence']['pos_equals_maneuver'])
        self.assertEqual(a['verify']['gains']['read_back']['Kpxy'], 5.0)

    def test_impedance_refuses_kixy(self):
        w = world()
        w.servo_gain['Kixy'] = 0.5
        with self.assertRaises(setup_06a.ModeError):
            setup_06a.setup(make_module(w), 'impedance')

    def test_impedance_refuses_empty_reference(self):
        m = make_module(world(man_des_valid_after_goto=False))
        with self.assertRaises(setup_06a.ModeError):
            setup_06a.after_start(m, 'impedance', sleep=lambda s: None, wait_s=0.3)
        self.assertEqual(m.world.uavpos_connections, [])   # never reconnected to an empty port

    def test_impedance_refuses_stopped_servo(self):
        m = make_module(world(uavpos_servo_running=False))
        with self.assertRaises(setup_06a.ModeError):
            setup_06a.after_start(m, 'impedance', sleep=lambda s: None)


class _Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_t05(self, w=None, check=False, logger_kw=None):
        w = w or world()
        mod = make_module(w)
        rtf_calls = []

        def rtf(where):
            rtf_calls.append(where)
            return dict(RTF)
        mk = lambda path, where: FakeFtLogger(path, world=w, f_contact=-0.92, **(logger_kw or {}))
        with mock.patch.multiple(T, OUT_DIR=os.path.join(self.tmp, 'run'), CHECK_DIR=os.path.join(self.tmp, 'chk'),
                                 PACE=False, FT_WAIT_S=2.0), \
                mock.patch.object(setup_06a.time, 'sleep', lambda s: None):
            rc = (T.run_check if check else T.run_flight)(load=lambda d, h=None: mod, make_logger=mk,
                                                         fetch_logs=lambda d: {}, read_rtf=rtf)
        return rc, mod, rtf_calls

    def meta(self, sub='run', name='meta.json'):
        with open(os.path.join(self.tmp, sub, name)) as f:
            return json.load(f)


class TestDryRun(_Base):
    def test_flight(self):
        rc, mod, rtf_calls = self.run_t05()
        self.assertEqual(rc, 0)
        meta = self.meta()
        self.assertIsNone(meta['abort'])
        self.assertIsNone(meta['error'])
        self.assertEqual(rtf_calls, ['container', 'container'])
        self.assertEqual(meta['rtf']['start']['window'], 0.7)
        self.assertEqual(meta['rtf']['end']['window'], 0.7)
        self.assertEqual(meta['mode'], 'impedance')
        self.assertEqual(meta['setup_06a']['mode'], 'impedance')
        self.assertEqual(mod.world.phynt_enable_calls, [{'wo': True, 'af': False}])
        self.assertEqual(mod.world.gain_calls, [])                  # no gain change
        self.assertEqual(mod.world.af_calls, [])                    # AF never touched
        gotos = [g[:3] for g in mod.world.gotos]
        cfg = T.load_criteria()
        self.assertEqual(gotos[1:], [g[1][:3] for g in cfg['gotos']])   # [0] = hold goto in after_start
        self.assertIn('contact', meta['verify'])
        self.assertIn('before_stop', meta['verify'])
        self.assertGreater(meta['ft_logger']['n_messages'], 50)
        with open(os.path.join(self.tmp, 'run', 'events.json')) as f:
            names = [e['name'] for e in json.load(f)]
        for k in ('FREE1', 'CONTACT', 'FREE2'):
            self.assertIn(f'window {k} start', names)
            self.assertIn(f'window {k} end', names)
        import numpy as np
        d = np.load(os.path.join(self.tmp, 'run', T.NPZ_NAME))
        for k in ('pom.pos', 'man_des.pos', 'uavpos_ref.pos', 'uav_input.thrust', 'ext_wrench.force',
                  'rotor_meas.velocity', 'ft.last.fx'):
            self.assertIn(k, d.files)

    def test_check(self):
        rc, mod, rtf_calls = self.run_t05(check=True)
        self.assertEqual(rc, 0)
        res = self.meta('chk', 'check.json')
        self.assertEqual(res['after_start']['reference_source'], 'maneuver/desired')
        self.assertEqual(rtf_calls, ['container', 'container'])
        self.assertEqual([g[2] for g in mod.world.gotos], [0.21])   # only the hold goto, on the ground

    def test_silent_ft_refuses_takeoff_and_stops(self):
        with self.assertRaises(RuntimeError):
            self.run_t05(logger_kw=dict(silent=True))
        meta = self.meta()
        self.assertIn('F/T stream', meta['error'])
        self.assertIn('end', meta['rtf'])

    def test_exception_in_air_lands_before_stop(self):
        w = world()
        mod = make_module(w)
        calls = []
        orig_goto = mod.maneuver.goto
        n = {'g': 0}

        def goto(*a, **k):
            n['g'] += 1
            calls.append(a)
            if n['g'] == 4:                 # 3rd flight goto: free hover -> raise while airborne
                raise RuntimeError('boom')
            return orig_goto(*a, **k)
        mod.maneuver.goto = goto
        mod.stop = lambda: calls.append('stop')
        mk = lambda path, where: FakeFtLogger(path, world=w)
        with mock.patch.multiple(T, OUT_DIR=os.path.join(self.tmp, 'run'), PACE=False, FT_WAIT_S=2.0), \
                mock.patch.object(setup_06a.time, 'sleep', lambda s: None):
            with self.assertRaises(RuntimeError):
                T.run_flight(load=lambda d, h=None: mod, make_logger=mk, fetch_logs=lambda d: {},
                             read_rtf=lambda where: dict(RTF))
        self.assertEqual(calls[-1], 'stop')
        self.assertEqual(calls[-2][2], 0.0)          # land goto before stop
        self.assertTrue(self.meta()['safe_land']['done'])


class TestAbortPolicy(_Base):
    def test_large_force_and_rotor_do_not_abort(self):
        w = world()
        w.f_ext[:] = [20.0, 0.0, 0.0]            # far above SAFETY f_max = 3.5 N
        w.thrust[:] = [10.0, 0.0, 26.7]
        w.rotor_vel = [99.5] * 6                 # above SAFETY w_hi
        rc, mod, _ = self.run_t05(w)
        self.assertEqual(rc, 0)
        self.assertIsNone(self.meta()['abort'])

    def test_read_error_aborts_and_lands(self):
        w = world()
        mod = make_module(w)
        n = {'c': 0}
        orig = mod.uavpos.uav_input

        def ui():
            n['c'] += 1
            if n['c'] == 400:
                raise RuntimeError('genomix: connection reset')
            return orig()
        mod.uavpos.uav_input = ui
        mk = lambda path, where: FakeFtLogger(path, world=w)
        with mock.patch.multiple(T, OUT_DIR=os.path.join(self.tmp, 'run'), PACE=False, FT_WAIT_S=2.0), \
                mock.patch.object(setup_06a.time, 'sleep', lambda s: None):
            rc = T.run_flight(load=lambda d, h=None: mod, make_logger=mk, fetch_logs=lambda d: {},
                              read_rtf=lambda where: dict(RTF))
        self.assertEqual(rc, 1)
        meta = self.meta()
        self.assertIn('read error uav_input', meta['abort']['reasons'][0])
        self.assertEqual(w.gotos[-1][2], 0.0)    # retreat + land goto

    def test_scenario_in_meta_matches_t04_approach(self):
        from noc.tests import t04_ft_check as T4
        rc, mod, _ = self.run_t05()
        sc = self.meta()['scenario']
        c = [g for g in sc['gotos'] if g['role'] == 'contact'][0]
        t4 = [a for t, a in T4.WAYPOINTS if a[0] == T4.X_CONTACT][0]
        free4 = [a for t, a in T4.WAYPOINTS if a[0] == T4.X_FREE][0]
        self.assertEqual(tuple(c['args']), tuple(t4))                    # same target and 2 s duration
        f = [g for g in sc['gotos'] if g['role'] == 'free'][0]
        self.assertEqual(f['args'][0], free4[0])                         # from the same hover point


class TestDockerFtLogger(unittest.TestCase):
    def test_command_and_stop(self):
        path = os.path.join(T.REPO, 'logs', 'noc', 't05_baseline', 'ft.log')
        runs = []
        lg = T.DockerFtLogger(path, run=lambda c, **k: runs.append(c) or SimpleNamespace(returncode=0))
        self.assertEqual(lg.cmd[:6], ['docker', 'exec', 'tk3lab', 'setsid', '-w', 'sh'])
        self.assertIn('/shared-workspace/logs/noc/t05_baseline/ft.log', lg.cmd[-1])
        self.assertIn('/shared-workspace/noc/experiments/log_ft.sh', lg.cmd[-1])
        lg.stop()                                       # never started: no remote call
        self.assertEqual(runs, [])

    def test_outside_repo_refused(self):
        with self.assertRaises(ValueError):
            T.DockerFtLogger('/tmp/ft.log')


if __name__ == '__main__':
    unittest.main()
