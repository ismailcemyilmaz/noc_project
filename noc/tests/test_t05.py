"""t05_impedance_baseline and setup_06a impedance mode: dry runs with fake genomix / fake F/T.

The fake maneuver behaves like the real one (noc/results/05_preflight_diagnosis.md): desired.pos
is present only while a motion runs. setup_06a.after_start('impedance') must therefore refuse to
connect uavpos to maneuver/desired, and t05 must not take off. Flight-loop tests (abort policy,
scenario) stub after_start as if a chain had been accepted; they test the loop, not the chain."""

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


def accepted_chain(m, mode='admittance'):
    return {'mode': mode, 'stub': 'chain accepted (test of the flight loop only)'}


class TestFakeManeuver(unittest.TestCase):
    def test_desired_only_during_motion(self):
        m = make_module(world())
        self.assertIsNone(m.maneuver.desired()['desired']['pos'])           # idle after start
        m.maneuver.goto(0.0, 0.0, 0.21, 0, 1.0, ack=True)                   # zero-length (on the ground)
        self.assertIsNone(m.maneuver.desired()['desired']['pos'])
        m.maneuver.goto(0.0, 0.0, 1.0, 0, 1.0, ack=True)                    # real motion
        self.assertIsNotNone(m.maneuver.desired()['desired']['pos'])
        for _ in range(400):                                                 # 0.4 s fake > 1 s * 0.15
            m.pom.frame('robot')
        self.assertIsNone(m.maneuver.desired()['desired']['pos'])           # empty again after the motion


class TestSetupModes(unittest.TestCase):
    def test_admittance_default_unchanged(self):
        m = make_module(world())
        rep = setup_06a.setup(m)
        self.assertEqual(rep['mode'], 'admittance')
        self.assertNotIn('gains_after_setup', rep)
        self.assertEqual(setup_06a.after_start(m)['mode'], 'admittance')
        self.assertEqual(m.world.uavpos_connections, [])
        self.assertEqual(m.world.phynt_enable_calls, [])
        self.assertEqual(m.world.gotos, [])

    def test_bad_mode(self):
        with self.assertRaises(ValueError):
            setup_06a.setup(make_module(world()), 'hybrid')

    def test_impedance_setup_checks_kixy(self):
        rep = setup_06a.setup(make_module(world()), 'impedance')
        self.assertTrue(rep['gains_after_setup']['Kixy_zero'])
        w = world()
        w.servo_gain['Kixy'] = 0.5
        with self.assertRaises(setup_06a.ModeError):
            setup_06a.setup(make_module(w), 'impedance')

    def test_impedance_refuses_idle_reference_and_logs_everything(self):
        m = make_module(world())
        setup_06a.setup(m, 'impedance')
        with self.assertRaises(setup_06a.ModeError) as cm:
            setup_06a.after_start(m, 'impedance', sleep=NOSLEEP)
        rep = cm.exception.report
        self.assertEqual(m.world.phynt_enable_calls, [{'wo': True, 'af': False}])
        self.assertEqual(m.world.set_current_state_calls, 1)
        self.assertEqual(rep['set_current_state']['status'], "'done'")
        self.assertIn('status', rep['ground_goto'])                          # goto reply waited for and logged
        self.assertFalse(rep['maneuver_desired_after_ground_goto']['valid_pos'])
        self.assertEqual(rep['maneuver_desired_after_ground_goto']['frac_valid_over_wait'], 0.0)
        self.assertEqual(m.world.uavpos_connections, [])                     # never connected to the idle port
        self.assertIn('phynt/desired', rep['chain_left']['uavpos_reference'])
        self.assertIn('decision', rep)

    def test_probe_idle_reference_ground_only(self):
        m = make_module(world())
        rep = setup_06a.probe_idle_reference(m, duration=0.3, sleep=NOSLEEP)
        conns = [c['remote'] for c in m.world.uavpos_connections]
        self.assertEqual(conns, ['maneuver/desired', 'phynt/desired'])        # always reconnected
        self.assertTrue(rep['summary']['servo_running_all'])
        m2 = make_module(world())
        m2.world.pos[2] = 1.0
        with self.assertRaises(setup_06a.ModeError):
            setup_06a.probe_idle_reference(m2, sleep=NOSLEEP)
        self.assertEqual(m2.world.uavpos_connections, [])


class _Base(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_t05(self, w=None, check=False, logger_kw=None, stub_chain=False, mod=None, **kw):
        w = w or world()
        mod = mod or make_module(w)
        rtf_calls = []

        def rtf(where):
            rtf_calls.append(where)
            return dict(RTF)
        mk = lambda path, where: FakeFtLogger(path, world=w, f_contact=-0.92, **(logger_kw or {}))
        patches = [mock.patch.multiple(T, OUT_DIR=os.path.join(self.tmp, 'run'), CHECK_DIR=os.path.join(self.tmp, 'chk'),
                                       PACE=False, FT_WAIT_S=2.0),
                   mock.patch.object(setup_06a.time, 'sleep', NOSLEEP)]
        if stub_chain:
            patches.append(mock.patch.object(T.setup_06a, 'after_start', accepted_chain))
        for p in patches:
            p.start()
        try:
            rc = (T.run_check if check else T.run_flight)(load=lambda d, h=None: mod, make_logger=mk,
                                                         fetch_logs=lambda d: {}, read_rtf=rtf, **kw)
        finally:
            for p in patches:
                p.stop()
        return rc, mod, rtf_calls

    def meta(self, sub='run', name='meta.json'):
        with open(os.path.join(self.tmp, sub, name)) as f:
            return json.load(f)


class TestCheckAndRefusal(_Base):
    def test_check_reports_ft_ok_and_chain_refused(self):
        rc, mod, rtf_calls = self.run_t05(check=True)
        self.assertEqual(rc, 1)                                   # check fails -> `&&` stops the flight
        res = self.meta('chk', 'check.json')
        self.assertTrue(res['ft_stream']['ok'])                   # stream checked before the chain step
        self.assertIn('refused', res['after_start'])
        self.assertIn('ground_goto', res['after_start'])
        self.assertEqual(rtf_calls, ['container', 'container'])
        self.assertEqual(mod.world.uavpos_connections, [])
        self.assertNotIn('probe_idle_reference', res)

    def test_check_with_probe(self):
        rc, mod, _ = self.run_t05(check=True, probe_idle=True)
        res = self.meta('chk', 'check.json')
        self.assertIn('probe_idle_reference', res)
        self.assertEqual(mod.world.uavpos_connections[-1]['remote'], 'phynt/desired')

    def test_flight_refused_before_takeoff(self):
        calls = []
        w = world()
        mod = make_module(w)
        mod.stop = lambda: calls.append('stop')
        with self.assertRaises(RuntimeError) as cm:
            self.run_t05(w, mod=mod)
        self.assertIn('impedance chain refused', str(cm.exception))
        meta = self.meta()
        self.assertIn('refused', meta['after_start'])
        self.assertTrue(meta['ft_stream']['ok'])
        self.assertEqual(calls, ['stop'])
        self.assertTrue(all(g[2] < 0.5 for g in w.gotos))          # only the ground goto
        self.assertIn('end', meta['rtf'])
        d = np.load(os.path.join(self.tmp, 'run', T.NPZ_NAME))
        self.assertNotIn('i', d.files)                             # 0 samples

    def test_silent_ft_refuses_takeoff_and_stops(self):
        with self.assertRaises(RuntimeError):
            self.run_t05(logger_kw=dict(silent=True))
        meta = self.meta()
        self.assertIn('F/T stream', meta['error'])
        self.assertIn('end', meta['rtf'])


class TestFlightLoop(_Base):
    """Loop behaviour with a stubbed (accepted) chain."""

    def test_flight(self):
        rc, mod, rtf_calls = self.run_t05(stub_chain=True)
        self.assertEqual(rc, 0)
        meta = self.meta()
        self.assertIsNone(meta['abort'])
        self.assertIsNone(meta['error'])
        self.assertEqual(rtf_calls, ['container', 'container'])
        self.assertEqual(mod.world.gain_calls, [])
        self.assertEqual(mod.world.af_calls, [])
        cfg = T.load_criteria()
        self.assertEqual([g[:3] for g in mod.world.gotos], [g[1][:3] for g in cfg['gotos']])
        self.assertIn('contact', meta['verify'])
        self.assertGreater(meta['ft_logger']['n_messages'], 50)
        d = np.load(os.path.join(self.tmp, 'run', T.NPZ_NAME))
        for k in ('pom.pos', 'man_des.pos', 'uavpos_ref.pos', 'uav_input.thrust', 'ext_wrench.force',
                  'rotor_meas.velocity', 'ft.last.fx'):
            self.assertIn(k, d.files)

    def test_large_force_and_rotor_do_not_abort(self):
        w = world()
        w.f_ext[:] = [20.0, 0.0, 0.0]
        w.thrust[:] = [10.0, 0.0, 26.7]
        w.rotor_vel = [99.5] * 6
        rc, _, _ = self.run_t05(w, stub_chain=True)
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
        rc, _, _ = self.run_t05(w, mod=mod, stub_chain=True)
        self.assertEqual(rc, 1)
        self.assertIn('read error uav_input', self.meta()['abort']['reasons'][0])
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
            if n['g'] == 3:                  # 3rd flight goto (contact) raises while airborne
                raise RuntimeError('boom')
            return orig_goto(*a, **k)
        mod.maneuver.goto = goto
        mod.stop = lambda: calls.append('stop')
        with self.assertRaises(RuntimeError):
            self.run_t05(w, mod=mod, stub_chain=True)
        self.assertEqual(calls[-1], 'stop')
        self.assertEqual(calls[-2][2], 0.0)
        self.assertTrue(self.meta()['safe_land']['done'])

    def test_scenario_in_meta_matches_t04_approach(self):
        from noc.tests import t04_ft_check as T4
        self.run_t05(stub_chain=True)
        sc = self.meta()['scenario']
        c = [g for g in sc['gotos'] if g['role'] == 'contact'][0]
        t4 = [a for t, a in T4.WAYPOINTS if a[0] == T4.X_CONTACT][0]
        free4 = [a for t, a in T4.WAYPOINTS if a[0] == T4.X_FREE][0]
        self.assertEqual(tuple(c['args']), tuple(t4))
        f = [g for g in sc['gotos'] if g['role'] == 'free'][0]
        self.assertEqual(f['args'][0], free4[0])


class TestDockerFtLogger(unittest.TestCase):
    def test_command_and_stop(self):
        path = os.path.join(T.REPO, 'logs', 'noc', 't05_baseline', 'ft.log')
        runs = []
        lg = T.DockerFtLogger(path, run=lambda c, **k: runs.append(c) or SimpleNamespace(returncode=0))
        self.assertEqual(lg.cmd[:6], ['docker', 'exec', 'tk3lab', 'setsid', '-w', 'sh'])
        self.assertIn('/shared-workspace/logs/noc/t05_baseline/ft.log', lg.cmd[-1])
        self.assertIn('/shared-workspace/noc/experiments/log_ft.sh', lg.cmd[-1])
        lg.stop()
        self.assertEqual(runs, [])

    def test_outside_repo_refused(self):
        with self.assertRaises(ValueError):
            T.DockerFtLogger('/tmp/ft.log')


if __name__ == '__main__':
    unittest.main()
