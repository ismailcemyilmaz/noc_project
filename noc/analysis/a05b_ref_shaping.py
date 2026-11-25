"""
a05b_ref_shaping — offline evaluation of the t05b flight against the pre-registered
criteria in noc/config/t05b_ref_shaping_criteria.json (read, never edited).

The evaluation is the probe's own evaluate() (noc/tests/t05b_ref_shaping_probe.py), rerun
on the raw npz + events.json with the criteria file as committed. The result is
cross-checked against meta.json['evaluation'], which the probe wrote at the end of the
flight. No new criteria, no refits with other settings: this only records the verdict.

Usage: .venv/bin/python -m noc.analysis.a05b_ref_shaping [log_dir]
Writes noc/results/05b_ref_shaping/metrics.json
"""

import json
import math
import os
import sys

import numpy as np

from noc.analysis.baseline_06a import sha256
from noc.tests import t05b_ref_shaping_probe as T
from noc.analysis import rtf_logs

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
LOG_DIR = os.path.join(REPO, 'logs', 'noc', 't05b_ref_shaping')
OUT_DIR = os.path.join(REPO, 'noc', 'results', '05b_ref_shaping')


def load(log_dir):
    d = dict(np.load(os.path.join(log_dir, T.NPZ_NAME)))
    with open(os.path.join(log_dir, 'events.json')) as f:
        events = json.load(f)
    with open(os.path.join(log_dir, 'meta.json')) as f:
        meta = json.load(f)
    return d, events, meta


def _flat(x, pre=''):
    """Nested dict/list -> {path: leaf}."""
    out = {}
    if isinstance(x, dict):
        for k, v in x.items():
            out.update(_flat(v, f'{pre}.{k}' if pre else str(k)))
    elif isinstance(x, list):
        for i, v in enumerate(x):
            out.update(_flat(v, f'{pre}[{i}]'))
    else:
        out[pre] = x
    return out


def compare(a, b, rtol=1e-6, atol=1e-9):
    """Leaf-by-leaf comparison of two evaluation dicts. Returns the list of mismatches."""
    fa, fb = _flat(a), _flat(b)
    bad = []
    for k in sorted(set(fa) | set(fb)):
        x, y = fa.get(k, '<missing>'), fb.get(k, '<missing>')
        if isinstance(x, (int, float)) and isinstance(y, (int, float)) and not isinstance(x, bool):
            if not (math.isclose(x, y, rel_tol=rtol, abs_tol=atol) or (math.isnan(x) and math.isnan(y))):
                bad.append((k, x, y))
        elif x != y:
            bad.append((k, x, y))
    return bad


def _shaping_window(d):
    tw = d['t_write_wall'][d['phase'] == 1]
    tw = tw[np.isfinite(tw)]
    return (float(tw[0]), float(tw[-1])) if tw.size else (None, None)


def run(log_dir=LOG_DIR, criteria=T.CRITERIA):
    d, events, meta = load(log_dir)
    cfg = T.load_criteria(criteria)
    ev = T.evaluate(d, events, cfg, meta)
    ev = json.loads(json.dumps(ev))     # same JSON round trip as meta.json
    mism = compare(ev, meta.get('evaluation', {}))
    verdict = dict(
        no_abort=ev['no_abort'], loop_period=ev['loop']['pass'],
        natural_frequency=ev['natural_frequency_pass'], x_unaffected_by_K_y=ev['x_pass'],
        all_pass=ev['all_pass'])
    return dict(
        inputs=dict(log_dir=os.path.relpath(log_dir, REPO),
                    criteria=os.path.relpath(criteria, REPO), criteria_sha256=sha256(criteria),
                    npz_sha256=sha256(os.path.join(log_dir, T.NPZ_NAME)),
                    events_sha256=sha256(os.path.join(log_dir, 'events.json')),
                    meta_sha256=sha256(os.path.join(log_dir, 'meta.json')),
                    flight_git_rev=meta.get('git_rev'), write_path=meta.get('write_path')),
        verdict=verdict, status='PASS' if ev['all_pass'] else 'FAIL',
        offline_equals_meta=not mism, mismatches=[list(map(str, m)) for m in mism[:20]],
        rtf=rtf_logs.run_rtf(log_dir, *_shaping_window(d)),
        evaluation=ev)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    log_dir = argv[0] if argv else LOG_DIR
    res = run(log_dir)
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, 'metrics.json'), 'w') as f:
        json.dump(res, f, indent=1)
    print(rtf_logs.fmt(res['rtf']))
    print(json.dumps(dict(status=res['status'], verdict=res['verdict'],
                          offline_equals_meta=res['offline_equals_meta']), indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
