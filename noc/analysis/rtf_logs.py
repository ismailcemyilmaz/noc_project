"""
RTF of one run, for every analysis that reports a dynamic quantity (omega_n, zeta, settling
time, rates). CLAUDE.md: controllers run on the wall clock, Gazebo at RTF < 1; dynamic results
are interpreted together with the run's RTF.

Two sources, both reported when available:
  recorded   meta['rtf'] {start, end} written by the flight script from Gazebo /stats
             (noc/common/rtf.py; flights from 2026-11-25 on)
  from_logs  slope of d(angle)/dt of the optitrack pose (wall clock) against the gyro rate
             (rotorcraft imu_w*, sim time), pooled over the three axes
             (method: noc/results/05b_diagnosis.md §3.5). Works for older runs too.
"""

import json
import math
import os

import numpy as np

from noc.analysis.logs import read_log

RATE_HALF = 0.05


def cumint(t, x):
    return np.concatenate([[0.0], np.cumsum(np.diff(t) * 0.5 * (x[1:] + x[:-1]))])


def slope0(f, g):
    f, g = np.asarray(f, float), np.asarray(g, float)
    ok = np.isfinite(f) & np.isfinite(g)
    f, g = f[ok], g[ok]
    if f.size < 3 or not np.any(g):
        return dict(c=math.nan, r2=math.nan, n=int(f.size))
    c = float(np.sum(f * g) / np.sum(g * g))
    ss = np.sum((f - f.mean()) ** 2)
    return dict(c=c, r2=float(1 - np.sum((f - c * g) ** 2) / ss) if ss > 0 else math.nan, n=int(f.size))


def rate_from_angle(t_o, ang, t, h=RATE_HALF):
    a = np.unwrap(ang)
    return (np.interp(t + h, t_o, a) - np.interp(t - h, t_o, a)) / (2 * h)


def rate_from_gyro(t_g, w, t, h=RATE_HALF):
    ok = np.isfinite(w)
    c = cumint(t_g[ok], w[ok])
    return (np.interp(t + h, t_g[ok], c) - np.interp(t - h, t_g[ok], c)) / (2 * h)


def time_scale(t_g, gyro, t_o, angles, t0, t1, h=RATE_HALF):
    """Slope of d(angle)/dt (pose on the wall clock) against the gyro rate. 1 at real time,
    < 1 if the simulation runs slower than the wall clock."""
    grid = np.arange(t0 + 2 * h, t1 - 2 * h, 0.01)
    if grid.size < 10:
        return dict(c=math.nan, r2=math.nan, n=0)
    gs = np.concatenate([rate_from_gyro(t_g, w, grid, h) for w in gyro])
    da = np.concatenate([rate_from_angle(t_o, a, grid, h) for a in angles])
    return slope0(da, gs)


def from_logs(log_dir, t0=None, t1=None, rc=None, opti=None):
    """Gyro vs optitrack time scale over [t0, t1) (default: whole overlap of the two logs)."""
    try:
        rc = rc if rc is not None else read_log(os.path.join(log_dir, 'rotorcraft.log'))
        opti = opti if opti is not None else read_log(os.path.join(log_dir, 'opti.log'), text_cols=('name',))
    except (OSError, ValueError) as e:
        return dict(error=f'{type(e).__name__}: {e}')
    if rc.n == 0 or opti.n == 0:
        return dict(error='empty rotorcraft.log or opti.log')
    a = max(rc['ts'][0], opti['ts'][0]) if t0 is None else t0
    b = min(rc['ts'][-1], opti['ts'][-1]) if t1 is None else t1
    m = (rc['ts'] >= a) & (rc['ts'] < b)
    r = time_scale(rc['ts'][m], [rc['imu_wx'][m], rc['imu_wy'][m], rc['imu_wz'][m]],
                   opti['ts'], [opti['roll'], opti['pitch'], opti['yaw']], a, b)
    return dict(rtf=r['c'], r2=r['r2'], n=r['n'], window_wall=[float(a), float(b)],
                method='gyro rate vs d(optitrack angle)/dt_wall, pooled x/y/z, 0.1 s rates')


def recorded(log_dir):
    """meta['rtf'] of the run, compact: window RTF at start/end, or None if not recorded."""
    p = os.path.join(log_dir, 'meta.json')
    if not os.path.exists(p):
        return None
    with open(p) as f:
        meta = json.load(f)
    r = meta.get('rtf')
    if not r:
        return None
    pick = lambda x: None if not x else dict(window=x.get('window'), inst_mean=x.get('inst_mean'),
                                             inst_min=x.get('inst_min'), inst_max=x.get('inst_max'),
                                             error=x.get('error'))
    return dict(start=pick(r.get('start')), end=pick(r.get('end')))


def run_rtf(log_dir, t0=None, t1=None, **kw):
    """Block to put next to any dynamic quantity in an analysis' metrics.json."""
    return dict(recorded=recorded(log_dir), from_logs=from_logs(log_dir, t0, t1, **kw),
                note='controllers on the wall clock; wall-clock omega_n ~ RTF*omega_n,sim, '
                     'settling times ~ 1/RTF (05b_diagnosis §3.5)')


def fmt(block):
    """One-line text for reports."""
    rec = block.get('recorded')
    lg = block.get('from_logs') or {}
    parts = []
    if rec:
        s, e = rec.get('start') or {}, rec.get('end') or {}
        parts.append(f"RTF /stats start {s.get('window')}, end {e.get('window')}")
    else:
        parts.append('RTF /stats: not recorded')
    if lg.get('rtf') is not None and not (isinstance(lg.get('rtf'), float) and math.isnan(lg['rtf'])):
        parts.append(f"RTF from logs {lg['rtf']:.3f} (R² {lg['r2']:.2f})")
    else:
        parts.append(f"RTF from logs: {lg.get('error', 'n/a')}")
    return '; '.join(parts)
