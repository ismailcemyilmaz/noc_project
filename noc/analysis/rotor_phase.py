"""Rotor-speed criterion per phase (noc/common/criteria_rules.py): free flight and contact separately.

Spans are lists of wall-clock intervals [a, b] (rotorcraft.log ts is wall time). The experiment's
analysis builds them from its own span definitions (criteria file), e.g. contact = [contact goto start,
retreat goto start] and free = airborne_span minus contact. Each phase is checked like a05 rotor_check
(max <= upper_frac * wmax, min >= wmin / lower_frac) and reported with where its max lies.
"""

import numpy as np

from noc.common import params as P


def subtract(span, cuts):
    """[a, b] minus the union of the intervals in cuts -> list of disjoint intervals."""
    out = [tuple(span)]
    for c0, c1 in sorted(cuts):
        nxt = []
        for a, b in out:
            if c1 <= a or c0 >= b:
                nxt.append((a, b))
                continue
            if c0 > a:
                nxt.append((a, c0))
            if c1 < b:
                nxt.append((c1, b))
        out = nxt
    return [list(x) for x in out if x[1] > x[0]]


def _mask(ts, intervals):
    m = np.zeros(ts.shape, bool)
    for a, b in intervals:
        m |= (ts >= a) & (ts <= b)
    return m


def check_phase(rc, intervals, wmin, wmax, upper_frac, lower_frac):
    ts = np.asarray(rc['ts'], float)
    m = _mask(ts, intervals)
    W = np.c_[[np.asarray(rc[f'meas_v{i}'], float)[m] for i in range(P.N_ROTORS)]].T   # (n, rotors)
    hi, lo = upper_frac * wmax, wmin / lower_frac
    out = dict(intervals=[list(map(float, x)) for x in intervals], upper_hz=hi, lower_hz=lo)
    fin = np.isfinite(W)
    if not fin.any():
        return dict(out, n=0, passed=False, reason='no finite rotor sample in the phase')
    Wmax = np.where(fin, W, -np.inf)
    Wmin = np.where(fin, W, np.inf)
    j = np.unravel_index(np.argmax(Wmax), W.shape)
    k = np.unravel_index(np.argmin(Wmin), W.shape)
    tsm = ts[m]
    return dict(out, n=int(fin.sum()), max_hz=float(W[j]), max_t=float(tsm[j[0]]), max_rotor=int(j[1]),
                min_hz=float(W[k]), min_t=float(tsm[k[0]]), min_rotor=int(k[1]),
                max_frac_of_wmax=float(W[j] / wmax),
                n_above=int((np.where(fin, W, -np.inf) > hi).sum()),
                n_below=int((np.where(fin, W, np.inf) < lo).sum()),
                passed=bool(W[j] <= hi and W[k] >= lo))


def rotor_check_by_phase(rc, spans, wmin, wmax, phases_cfg):
    """spans: {phase: [[a, b], ...]}; phases_cfg: criteria '...rotor_by_phase'.phases.
    Returns {phase: result, 'passed': all phases passed, 'overlap_s': total overlap of free and contact}."""
    res = {}
    for p, cfg in phases_cfg.items():
        res[p] = check_phase(rc, spans.get(p, []), wmin, wmax, float(cfg['upper_frac']), float(cfg['lower_frac']))
    ov = 0.0
    for a, b in spans.get('free', []):
        for c, d in spans.get('contact', []):
            ov += max(0.0, min(b, d) - max(a, c))
    res['overlap_s'] = ov
    res['passed'] = bool(all(res[p]['passed'] for p in phases_cfg) and ov == 0.0)
    return res
