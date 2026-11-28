"""Rules for pre-registered flight criteria files (noc/config/*_criteria.json).

Rotor speed per phase (decided 2026-11-28, after t06 C3 failed on a free-goto transient that is
independent of K, noc/results/06_diagnosis.md section 1): every flight criteria file written from now on
defines its rotor-speed criterion per phase, free flight and contact SEPARATELY, each with its own span
and limits, and reports both. A single limit over the whole airborne span is not allowed any more.

The files that existed before this rule are grandfathered (LEGACY_CRITERIA) and stay unchanged; they
keep their airborne-span criterion. Template: noc/config/criteria_template_rotor_by_phase.json.
Analysis helper: noc/analysis/rotor_phase.py.

Required shape (inside "criteria"):
    "C<n>_rotor_by_phase": {
        "rule": "...",
        "rotor_speed": "...",                 # which signal (e.g. meas_v0..5 of rotorcraft.log, Hz)
        "phases": {
            "free":    {"span": "<definition>", "upper_frac": <0 < x <= 1>, "lower_frac": <0 < x <= 1>, ...},
            "contact": {"span": "<definition>", "upper_frac": ..., "lower_frac": ...}
        }
    }
max(rotor_speed over span) <= upper_frac * wmax AND min(...) >= wmin / lower_frac, per phase; wmin / wmax
from experiment.rotor_limits_hz. The free and contact spans must not overlap (stated in the span texts).
"""

import glob
import json
import os

CONFIG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config')
ROTOR_PHASES = ('free', 'contact')
LEGACY_CRITERIA = frozenset({
    't03_k_ramp_criteria.json',
    't04_ft_criteria.json',
    't05a_gain_probe_criteria.json',
    't05b_ref_shaping_criteria.json',
    't05_impedance_baseline_criteria.json',
    't06_k_sweep_criteria.json',
})
RULE_DATE = '2026-11-28'


def rotor_criteria(crit):
    """(name, entry) of every criterion whose name mentions 'rotor'."""
    return [(k, v) for k, v in (crit.get('criteria') or {}).items() if 'rotor' in k.lower()]


def check_rotor_by_phase(crit):
    """List of problems (empty = OK) of a criteria dict against the per-phase rotor rule."""
    bad = []
    rl = (crit.get('experiment') or {}).get('rotor_limits_hz') or {}
    for k in ('wmin', 'wmax'):
        if not isinstance(rl.get(k), (int, float)):
            bad.append(f'experiment.rotor_limits_hz.{k} missing')
    rc = rotor_criteria(crit)
    if not rc:
        bad.append('no rotor criterion (criteria.C<n>_rotor_by_phase)')
    for name, c in rc:
        ph = c.get('phases') if isinstance(c, dict) else None
        if not isinstance(ph, dict):
            bad.append(f'{name}: no "phases" (a single airborne-span rotor limit is not allowed)')
            continue
        for p in ROTOR_PHASES:
            e = ph.get(p)
            if not isinstance(e, dict):
                bad.append(f'{name}: phase "{p}" missing')
                continue
            if not (isinstance(e.get('span'), str) and e['span'].strip()):
                bad.append(f'{name}.{p}: span definition missing')
            for f in ('upper_frac', 'lower_frac'):
                v = e.get(f)
                if not (isinstance(v, (int, float)) and 0.0 < v <= 1.0):
                    bad.append(f'{name}.{p}: {f} must be a number in (0, 1], got {v!r}')
        for k in ('rule', 'rotor_speed'):
            if not (isinstance(c.get(k), str) and c[k].strip()):
                bad.append(f'{name}: "{k}" missing')
    return bad


def new_criteria_files(config_dir=CONFIG_DIR):
    """Criteria files the rule applies to (all *_criteria.json not in LEGACY_CRITERIA)."""
    return sorted(p for p in glob.glob(os.path.join(config_dir, '*_criteria.json'))
                  if os.path.basename(p) not in LEGACY_CRITERIA)


def check_file(path):
    with open(path) as f:
        return check_rotor_by_phase(json.load(f))
