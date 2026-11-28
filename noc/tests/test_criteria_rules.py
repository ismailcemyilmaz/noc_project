"""Per-phase rotor criterion for new flight criteria files (noc/common/criteria_rules.py) and the
per-phase analysis helper (noc/analysis/rotor_phase.py)."""

import copy
import json
import os
import shutil
import tempfile
import unittest

import numpy as np

from noc.analysis import rotor_phase as RP
from noc.common import criteria_rules as CR

TEMPLATE = os.path.join(CR.CONFIG_DIR, 'criteria_template_rotor_by_phase.json')


def template():
    with open(TEMPLATE) as f:
        return json.load(f)


class TestRule(unittest.TestCase):
    def test_template_passes(self):
        self.assertEqual(CR.check_rotor_by_phase(template()), [])

    def test_every_new_criteria_file_is_per_phase(self):
        for p in CR.new_criteria_files():
            self.assertEqual(CR.check_file(p), [], os.path.basename(p))

    def test_legacy_files_exist_and_are_excluded(self):
        for n in CR.LEGACY_CRITERIA:
            self.assertTrue(os.path.exists(os.path.join(CR.CONFIG_DIR, n)), n)
        names = [os.path.basename(p) for p in CR.new_criteria_files()]
        self.assertFalse(set(names) & CR.LEGACY_CRITERIA)

    def test_t06_single_span_would_fail(self):
        with open(os.path.join(CR.CONFIG_DIR, 't06_k_sweep_criteria.json')) as f:
            bad = CR.check_rotor_by_phase(json.load(f))
        self.assertTrue(any('no "phases"' in b for b in bad), bad)

    def test_missing_phase_or_values(self):
        c = template()
        del c['criteria']['C3_rotor_by_phase']['phases']['contact']
        self.assertTrue(any('"contact" missing' in b for b in CR.check_rotor_by_phase(c)))
        c = template()
        c['criteria']['C3_rotor_by_phase']['phases']['free']['upper_frac'] = 1.2
        self.assertTrue(any('free: upper_frac' in b for b in CR.check_rotor_by_phase(c)))
        c = template()
        c['criteria']['C3_rotor_by_phase']['phases']['free']['span'] = ''
        self.assertTrue(any('free: span' in b for b in CR.check_rotor_by_phase(c)))
        c = template()
        c['criteria'] = {}
        self.assertTrue(any('no rotor criterion' in b for b in CR.check_rotor_by_phase(c)))

    def test_new_file_in_dir_is_checked(self):
        d = tempfile.mkdtemp()
        try:
            for n in ('t06_k_sweep_criteria.json', 't07_x_criteria.json'):
                shutil.copy(os.path.join(CR.CONFIG_DIR, 't06_k_sweep_criteria.json'), os.path.join(d, n))
            files = CR.new_criteria_files(d)
            self.assertEqual([os.path.basename(p) for p in files], ['t07_x_criteria.json'])
            self.assertNotEqual(CR.check_file(files[0]), [])
        finally:
            shutil.rmtree(d)


class TestRotorPhase(unittest.TestCase):
    def rc(self):
        ts = np.arange(0.0, 100.0, 0.01)
        W = np.full((ts.size, 6), 70.0)
        W[(ts > 12) & (ts < 12.1), 2] = 93.4              # free-goto peak (t06-like)
        W[(ts > 60) & (ts < 60.5), 4] = 85.0              # contact max
        d = {'ts': ts}
        d.update({f'meas_v{i}': W[:, i] for i in range(6)})
        return d

    def test_subtract(self):
        self.assertEqual(RP.subtract([5, 95], [[30, 80]]), [[5, 30], [80, 95]])
        self.assertEqual(RP.subtract([5, 95], [[0, 100]]), [])
        self.assertEqual(RP.subtract([5, 95], [[10, 20], [50, 60]]), [[5, 10], [20, 50], [60, 95]])

    def test_phases_reported_separately(self):
        ph = template()['criteria']['C3_rotor_by_phase']['phases']
        contact = [[30.0, 80.0]]
        spans = dict(contact=contact, free=RP.subtract([5.0, 95.0], contact))
        r = RP.rotor_check_by_phase(self.rc(), spans, 16.0, 100.0, ph)
        self.assertFalse(r['free']['passed'])
        self.assertAlmostEqual(r['free']['max_hz'], 93.4)
        self.assertEqual(r['free']['max_rotor'], 2)
        self.assertGreater(r['free']['n_above'], 0)
        self.assertTrue(r['contact']['passed'])
        self.assertAlmostEqual(r['contact']['max_hz'], 85.0)
        self.assertAlmostEqual(r['contact']['upper_hz'], 90.0)
        self.assertAlmostEqual(r['contact']['lower_hz'], 16.0 / 0.9)
        self.assertEqual(r['overlap_s'], 0.0)
        self.assertFalse(r['passed'])

    def test_overlap_fails(self):
        ph = template()['criteria']['C3_rotor_by_phase']['phases']
        r = RP.rotor_check_by_phase(self.rc(), dict(contact=[[30, 80]], free=[[20, 40]]), 16.0, 100.0, ph)
        self.assertEqual(r['overlap_s'], 10.0)
        self.assertFalse(r['passed'])

    def test_empty_phase_fails(self):
        ph = copy.deepcopy(template()['criteria']['C3_rotor_by_phase']['phases'])
        r = RP.rotor_check_by_phase(self.rc(), dict(contact=[[200, 300]], free=[[5, 10]]), 16.0, 100.0, ph)
        self.assertEqual(r['contact']['n'], 0)
        self.assertFalse(r['passed'])


if __name__ == '__main__':
    unittest.main()
