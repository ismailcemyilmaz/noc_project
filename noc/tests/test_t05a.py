"""Host dry runs of t05a_gain_probe with fake genomix components (compressed timeline)."""

import json
import os
import shutil
import sys
import tempfile
import types
import unittest
from unittest import mock

import numpy as np

from noc.common import flight
from noc.common import setup_06a
from noc.common import telekyb_io as io
from noc.tests import t05a_gain_probe as T
from noc.tests.fake_genomix import make_module, FakeWorld


class TestHelpers(unittest.TestCase):
    def test_read_servo_gain(self):
        m = make_module()
        g = io.read_uavpos_servo_gain(m.uavpos)
        self.assertEqual(g, {'Kpxy': 5.0, 'Kpz': 25.0, 'Kvxy': 7.0, 'Kvz': 18.0, 'Kixy': 0.0, 'Kiz': 1.0})

    def test_read_servo_gain_missing_field_raises(self):
        m = make_module()
        del m.world.servo_gain['Kiz']
        with self.assertRaises(io.PortFormatError):
            io.read_uavpos_servo_gain(m.uavpos)

    def test_baseline_matches_fake_and_command_changes_only_kpxy(self):
        base = T.baseline_gains()
        self.assertEqual(base, io.read_uavpos_servo_gain(make_module().uavpos))
        cmd = T.gain_command(base, 6.0)
        self.assertEqual(cmd['Kpxy'], 6.0)
        self.assertEqual({k: v for k, v in cmd.items() if k != 'Kpxy'},
                         {k: v for k, v in base.items() if k != 'Kpxy'})

    def test_criteria_file(self):
        c = T.criteria()
        self.assertEqual(c['p95_ms'], 10.0)

    def test_schedule(self):
        self.assertEqual([k for _, k in T.KPXY_SCHEDULE], [6.0, 5.0])
        self.assertLess(T.WAYPOINTS[0][0] + T.WAYPOINTS[0][1][4], T.KPXY_SCHEDULE[0][0])   # hover first
        self.assertLess(T.T_REPEAT + T.N_REPEAT * T.DT, T.WAYPOINTS[1][0])                # repeats before land
        self.assertEqual(T.WAYPOINTS[0][1][:3], (0.0, 0.0, 1.0))                            # no contact

    def test_resolve_target(self):
        self.assertEqual(T.resolve_target(environ={}), ('container', None))
        env = {'GENOMIX_HOST': '172.17.0.2:8080'}
        self.assertEqual(T.resolve_target(environ=env), ('host', '172.17.0.2:8080'))
        self.assertEqual(T.resolve_target(True, environ=env), ('container', None))

    def test_latency_summary(self):
        calls = [dict(kind=T.CALL_REPEAT, set_s=0.002, get_s=0.001) for _ in range(19)]
        calls.append(dict(kind=T.CALL_REPEAT, set_s=0.050, get_s=0.001))
        calls.append(dict(kind=T.CALL_CHECK, set_s=1.0, get_s=1.0))          # not counted
        s = T.latency_summary(calls, 10.0)
        self.assertEqual(s['set_plus_get_ms']['n'], 20)
        self.assertAlmostEqual(s['set_plus_get_ms']['max'], 51.0)
        self.assertTrue(s['pass'])    # p95 of 20 samples interpolates below the single outlier
        self.assertFalse(T.latency_summary(calls[:1] * 5 + calls[19:20] * 5, 10.0)['pass'])

    def test_jump_summary(self):
        t = np.arange(0, 10, 0.02)
        pos = np.zeros((t.size, 3)); pos[:, 2] = 1.0
        pos[t >= 5.0, 0] = 0.01                        # 1 cm step at the change
        r = T.jump_summary(t, pos, np.zeros(t.size), [5.0])[0]
        self.assertAlmostEqual(r['pre']['max_step_m'], 0.0)
        self.assertAlmostEqual(r['post']['max_step_m'], 0.01)
        self.assertAlmostEqual(r['post']['max_dev_m'], 0.01)


class TestLoadHost(unittest.TestCase):
    def test_load_06a_redirects_connect_only_during_import(self):
        tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, tmp)
        model = os.path.join(tmp, 'model.py')
        with open(model, 'w') as f:
            f.write('import genomix\ng = genomix.connect()\nLOG_DIR = None\n')
        seen = []
        fake = types.SimpleNamespace(connect=lambda host='localhost:8080': seen.append(host) or host)
        with mock.patch.dict(sys.modules, {'genomix': fake}), mock.patch.object(setup_06a, 'MODEL_06A', model), \
                mock.patch.object(setup_06a, 'check_container_ws', lambda: None):
            m = setup_06a.load_06a(tmp, '172.17.0.2:8080')
            self.assertEqual(m.g, '172.17.0.2:8080')
            setup_06a.load_06a(tmp)
        self.assertEqual(seen, ['172.17.0.2:8080', 'localhost:8080'])
        self.assertEqual(m.LOG_DIR, tmp)


class TestContainerWs(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp)
        self.repo = os.path.join(self.tmp, 'repo')
        os.makedirs(self.repo)

    def test_missing_path_suggests_symlink(self):
        with self.assertRaises(setup_06a.HostPathError) as cm:
            setup_06a.check_container_ws(os.path.join(self.tmp, 'sw'), self.repo)
        self.assertIn(f'sudo ln -s {self.repo} ', str(cm.exception))

    def test_symlink_to_repo_ok(self):
        link = os.path.join(self.tmp, 'sw')
        os.symlink(self.repo, link)
        setup_06a.check_container_ws(link, self.repo)

    def test_symlink_elsewhere_fails(self):
        other = os.path.join(self.tmp, 'other')
        os.makedirs(other)
        link = os.path.join(self.tmp, 'sw')
        os.symlink(other, link)
        with self.assertRaises(setup_06a.HostPathError):
            setup_06a.check_container_ws(link, self.repo)

    def test_load_06a_host_checks_before_import(self):
        with mock.patch.object(setup_06a, 'CONTAINER_WS', os.path.join(self.tmp, 'missing')):
            with self.assertRaises(setup_06a.HostPathError) as cm:
                setup_06a.load_06a(self.tmp, '172.17.0.2:8080')
        self.assertIn('sudo ln -s', str(cm.exception))


class TestFetchLogs(unittest.TestCase):
    def test_records_failures(self):
        def run(cmd, **k):
            ok = cmd[2].endswith('uavpos.log')
            return types.SimpleNamespace(returncode=0 if ok else 1, stderr='' if ok else 'no such file')
        r = flight.fetch_container_logs('/x', run=run)
        self.assertEqual(r['uavpos.log'], 'ok')
        self.assertEqual(r['pom.log'], 'no such file')


FAST = dict(DT=0.001, TF=0.30, WAYPOINTS=[(0.0, (0.0, 0.0, 1.0, 0, 5.0)), (0.25, (0.0, 0.0, 0.0, 0, 5.0))],
            KPXY_SCHEDULE=[(0.05, 6.0), (0.10, 5.0)], T_REPEAT=0.15, N_REPEAT=20, WIN_PRE=0.02, WIN_POST=0.03)


class TestDryRun(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp)
        self.fetched = []

    def _run(self, world=None, check=False, where='container', host=None):
        mod = make_module(world or FakeWorld())
        loads = []

        def load(d, h=None):
            loads.append(h)
            return mod

        def fetch(d):
            self.fetched.append(d)
            return {'uavpos.log': 'ok'}
        with mock.patch.multiple(T, OUT_DIR=os.path.join(self.tmp, 'run'),
                                 CHECK_DIR=os.path.join(self.tmp, 'chk'), **FAST):
            rc = (T.run_check if check else T.run_flight)(load=load, where=where, host=host, fetch_logs=fetch)
        return rc, mod, loads

    def _meta(self):
        with open(os.path.join(self.tmp, 'run', 'meta.json')) as f:
            return json.load(f)

    def test_flight_completes_and_calls_are_recorded(self):
        rc, mod, _ = self._run()
        self.assertEqual(rc, 0)
        sent = [c['gain']['Kpxy'] for c in mod.world.gain_calls]
        self.assertEqual(sent[:2], [6.0, 5.0])
        self.assertEqual(len(sent), 2 + 20)
        for c in mod.world.gain_calls:                     # every call sends all 6 gains
            self.assertEqual(set(c['gain']), set(io.SERVO_GAIN_FIELDS))
        meta = self._meta()
        self.assertIsNone(meta['abort'])
        self.assertEqual(meta['latency']['set_plus_get_ms']['n'], 22)
        self.assertTrue(meta['latency']['pass'])
        self.assertEqual(len(meta['position_jump']), 2)
        self.assertNotIn('container_logs', meta)
        d = np.load(os.path.join(self.tmp, 'run', T.NPZ_NAME))
        self.assertEqual(d['pom.pos'].shape[1], 3)
        self.assertIn(6.0, d['kpxy_cmd'])

    def test_host_mode_passes_host_and_fetches_logs(self):
        rc, _, loads = self._run(where='host', host='172.17.0.2:8080')
        self.assertEqual(rc, 0)
        self.assertEqual(loads, ['172.17.0.2:8080'])
        self.assertEqual(self.fetched, [os.path.join(self.tmp, 'run')])
        meta = self._meta()
        self.assertEqual(meta['where'], 'host')
        self.assertEqual(meta['container_logs'], {'uavpos.log': 'ok'})

    def test_readback_mismatch_aborts(self):
        w = FakeWorld()
        w.gain_ignore = True
        rc, mod, _ = self._run(w)
        self.assertEqual(rc, 1)
        meta = self._meta()
        self.assertIn('GainMismatch', meta['abort']['reasons'][-1])
        self.assertEqual(len(mod.world.gain_calls), 1)
        self.assertTrue(any(g[2] == 0.0 for g in mod.world.gotos))   # landed

    def test_call_error_aborts(self):
        w = FakeWorld()
        w.gain_raise = RuntimeError('boom')
        rc, _, _ = self._run(w)
        self.assertEqual(rc, 1)
        self.assertIn('boom', self._meta()['abort']['reasons'][-1])

    def test_check_mode(self):
        rc, mod, _ = self._run(check=True)
        self.assertEqual(rc, 0)
        self.assertEqual(len(mod.world.gain_calls), 1)
        self.assertEqual(mod.world.gain_calls[0]['gain']['Kpxy'], 5.0)   # unchanged on the ground


if __name__ == '__main__':
    unittest.main()
