"""noc/common/rtf.py, noc/analysis/rtf_logs.py and the t05b meta.rtf record."""

import json
import os
import subprocess
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

import numpy as np

from noc.common import rtf
from noc.analysis import rtf_logs


def stats_text(n, sim0=100.0, real0=110.0, dt=0.002, rtf_val=0.5):
    """gz topic -e -t /stats output, format as seen on the tk3lab container (2026-11-25)."""
    out = []
    for i in range(n):
        s, r = sim0 + i * dt, real0 + i * dt / rtf_val
        out.append(f"sim_time {{\n  sec: {int(s)}\n  nsec: {int(round((s % 1) * 1e9))}\n}}\n"
                   f"real_time {{\n  sec: {int(r)}\n  nsec: {int(round((r % 1) * 1e9))}\n}}\n"
                   f"iterations: {1000 + i}\nreal_time_factor: {rtf_val + 0.01 * (i % 3 - 1)}\n"
                   f"step_size {{\n  nsec: 2000000\n}}\n")
    return '\n'.join(out) + '\n'


class TestParse(unittest.TestCase):
    def test_parse_and_summarize(self):
        msgs = rtf.parse_stats(stats_text(20))
        self.assertEqual(len(msgs), 20)
        s = rtf.summarize(msgs)
        self.assertAlmostEqual(s['window'], 0.5, places=4)
        self.assertAlmostEqual(s['inst_min'], 0.49, places=9)
        self.assertAlmostEqual(s['inst_max'], 0.51, places=9)
        self.assertAlmostEqual(s['window_sim_s'], 0.038, places=6)
        self.assertAlmostEqual(s['cumulative'], (100 + 19 * 0.002) / (110 + 19 * 0.004), places=6)

    def test_empty(self):
        s = rtf.summarize(rtf.parse_stats(''))
        self.assertEqual(s['n'], 0)
        self.assertIsNone(s['window'])


class TestRead(unittest.TestCase):
    def test_host_command_uses_docker_exec(self):
        self.assertEqual(rtf.stats_cmd('host', 20)[:3], ['docker', 'exec', 'tk3lab'])
        self.assertEqual(rtf.stats_cmd('container', 20)[0], 'gz')

    def test_read_ok(self):
        seen = {}

        def run(cmd, **kw):
            seen['cmd'], seen['kw'] = cmd, kw
            return SimpleNamespace(returncode=0, stdout=stats_text(10, rtf_val=0.69), stderr='')
        r = rtf.read_rtf('host', 10, run=run)
        self.assertIsNone(r['error'])
        self.assertAlmostEqual(r['window'], 0.69, places=3)
        self.assertIn('timeout', seen['kw'])
        self.assertEqual(seen['cmd'][-1], '10')

    def test_read_errors_never_raise(self):
        def boom(cmd, **kw):
            raise subprocess.TimeoutExpired(cmd, 1)
        r = rtf.read_rtf('host', 10, run=boom)
        self.assertIn('TimeoutExpired', r['error'])
        r = rtf.read_rtf('host', 10, run=lambda c, **k: SimpleNamespace(returncode=1, stdout='', stderr='no such container'))
        self.assertEqual(r['error'], 'no such container')

    def test_container_mode_outside_container_is_refused(self):
        called = []
        r = rtf.read_rtf('container', 10, run=lambda *a, **k: called.append(1), inside=lambda: False)
        self.assertEqual(called, [])
        self.assertIn('/.dockerenv', r['error'])


class TestRtfLogs(unittest.TestCase):
    def test_recorded_and_fmt(self):
        with tempfile.TemporaryDirectory() as d:
            self.assertIsNone(rtf_logs.recorded(d))
            with open(os.path.join(d, 'meta.json'), 'w') as f:
                json.dump({'rtf': {'start': {'window': 0.7, 'inst_mean': 0.71}, 'end': {'window': 0.68}}}, f)
            rec = rtf_logs.recorded(d)
            self.assertEqual(rec['start']['window'], 0.7)
            blk = dict(recorded=rec, from_logs=dict(error='no logs'))
            self.assertIn('start 0.7, end 0.68', rtf_logs.fmt(blk))

    def test_from_logs_synthetic(self):
        s = 0.7
        tw = np.arange(0, 20, 0.001)
        to = np.arange(0, 20, 0.01)
        w = 2 * np.pi * 0.6
        rc = {'ts': tw, 'imu_wx': 0.1 * w * np.cos(w * s * tw), 'imu_wy': 0.05 * w * np.cos(w * s * tw + 1),
              'imu_wz': 0.2 * w * np.cos(w * s * tw + 2)}
        op = {'ts': to, 'roll': 0.1 * np.sin(w * s * to), 'pitch': 0.05 * np.sin(w * s * to + 1),
              'yaw': 0.2 * np.sin(w * s * to + 2)}

        class Log(dict):
            n = 1
        r = rtf_logs.from_logs(None, rc=Log(rc), opti=Log(op))
        self.assertAlmostEqual(r['rtf'], s, delta=0.01)


class TestT05bRecordsRtf(unittest.TestCase):
    def test_meta_has_start_and_end(self):
        from noc.tests import t05b_ref_shaping_probe as T
        from noc.tests.fake_genomix import make_module, FakeWorld
        calls = []

        def fake(where):
            calls.append(where)
            return dict(window=0.69, error=None, n=1)
        with tempfile.TemporaryDirectory() as tmp:
            with mock.patch.multiple(T, OUT_DIR=os.path.join(tmp, 'run'), PACE=False):
                T.run_flight(load=lambda d, h=None: make_module(FakeWorld()), fetch_logs=lambda d: {},
                             read_rtf=fake)
            with open(os.path.join(tmp, 'run', 'meta.json')) as f:
                meta = json.load(f)
        self.assertEqual(calls, ['container', 'container'])
        self.assertEqual(meta['rtf']['start']['window'], 0.69)
        self.assertEqual(meta['rtf']['end']['window'], 0.69)


if __name__ == '__main__':
    unittest.main()
