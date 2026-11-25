"""
a05a_gain_probe — analysis of the t05a flight (noc/tests/t05a_gain_probe.py) against the
pre-registered criteria in noc/config/t05a_gain_probe_criteria.json (read, never edited).

Inputs (raw): <log_dir>/gain_calls.json, <log_dir>/t05a_gain_probe.npz, <log_dir>/uavpos.log.
Everything is recomputed from these; meta.json values are only cross-checked.

Sections
  1. Latency (gated, Gate 1a): set_servo_gain and get_servo_parameters round trips
     separately, and set+get per pair; mean, p95, max over the hover calls named in the
     criteria file (kinds CHANGE and REPEAT). PASS iff p95(set+get) < threshold.
  2. Read-back (gated): every call's read-back equals the commanded 6 gains (rtol from file).
  3. Position / thrust_xy around each Kpxy change (not gated; windows from the file:
     [t_c-2, t_c) and [t_c, t_c+3], t_c = wall time of the set call).
  4. Servo keeps running (not gated; evidence only):
     a. uavpos.log row cadence: rows/s and max gap, per segment and around each call;
     b. effective gains from the uavpos log: least-squares fx = a*e_x + b*e_vx + c*axd (and y)
        per segment between changes; a = -Kpxy if the running servo uses the new gain.
        In hover the reference acceleration term (c = mass) is needed; without it the fit
        is noise-limited (00b Q4 fitted steady contact, where axd = 0);
     c. switch instant: per uavpos.log row, which of Kpxy in {old, new} explains f
        (with the fitted b, c) around each change call;
     d. tracking: uavpos e_x/e_y/e_z (log) and |pom - phynt desired| (npz) per segment
        (maneuver desired pos is None while maneuver is idle, CLAUDE.md), and the landing
        after all calls.
  5. Recorder loop: period (t_mono diffs) mean/median/p95/max; intervals > 1.5*DT;
     missed slots = cycles whose start was later than one period (late_s > DT);
     read_all time per cycle.

Clocks: port timestamps, uavpos.log ts and the host wall clock share one epoch (container
and host share the kernel clock); measured offset t_wall - pom.ts is reported.

Usage: .venv/bin/python -m noc.analysis.a05a_gain_probe [log_dir]
Writes noc/results/05a_gain_probe/{metrics.json, gain_probe.png}
"""

import json
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from noc.analysis.logs import read_log
from noc.analysis.baseline_06a import sha256
from noc.common.params import MASS as PARAMS_MASS

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
LOG_DIR = os.path.join(REPO, 'logs', 'noc', 't05a_gain_probe')
OUT_DIR = os.path.join(REPO, 'noc', 'results', '05a_gain_probe')
CRITERIA = os.path.join(REPO, 'noc', 'config', 't05a_gain_probe_criteria.json')
NPZ_NAME = 't05a_gain_probe.npz'

CALL_CHANGE, CALL_REPEAT = 1, 2
GAINS = ('Kpxy', 'Kpz', 'Kvxy', 'Kvz', 'Kixy', 'Kiz')
WIN_PRE, WIN_POST = 2.0, 3.0      # s, from the criteria file text ([t_c-2, t_c), [t_c, t_c+3])
DT = 0.02
SEG_LEAD_S = 8.0                  # hover segment before the first change: [t_c1 - 8, t_c1)
SETTLE_SKIP_S = 0.5               # gain fit: skip this long after each segment start


def lat_stats(x):
    x = np.asarray(x, float)
    return dict(n=int(x.size), mean=float(x.mean()), p95=float(np.percentile(x, 95)),
                max=float(x.max()), median=float(np.median(x)))


def load(log_dir):
    with open(os.path.join(log_dir, 'gain_calls.json')) as f:
        calls = json.load(f)
    with open(os.path.join(log_dir, 'meta.json')) as f:
        meta = json.load(f)
    d = dict(np.load(os.path.join(log_dir, NPZ_NAME), allow_pickle=False))
    up = read_log(os.path.join(log_dir, 'uavpos.log'))
    return calls, meta, d, up


# ---------------------------------------------------------------- 1, 2
def latency(calls, crit):
    sel = [c for c in calls if c['kind'] in (CALL_CHANGE, CALL_REPEAT)]
    s = np.array([1e3 * c['set_s'] for c in sel])
    g = np.array([1e3 * c['get_s'] for c in sel])
    thr = float(crit['latency']['p95_set_plus_get_ms_max'])
    out = dict(set_ms=lat_stats(s), get_ms=lat_stats(g), set_plus_get_ms=lat_stats(s + g),
               threshold_p95_ms=thr,
               n_pairs_over_threshold=int(np.sum(s + g >= thr)),
               by_kind={k: dict(set_ms=lat_stats([1e3 * c['set_s'] for c in sel if c['kind'] == kv]),
                                get_ms=lat_stats([1e3 * c['get_s'] for c in sel if c['kind'] == kv]))
                        for k, kv in (('change', CALL_CHANGE), ('repeat', CALL_REPEAT))})
    out['pass'] = bool(out['set_plus_get_ms']['p95'] < thr)
    return out


def readback(calls, crit):
    rtol = float(crit['readback']['rtol'])
    rows, n_ok = [], 0
    for c in calls:
        rb = c.get('read_back') or {}
        ok = all(f in rb and abs(rb[f] - c['cmd'][f]) <= rtol * max(abs(c['cmd'][f]), 1e-300) + 1e-15
                 for f in GAINS)
        n_ok += ok
        if c['kind'] == CALL_CHANGE:
            rows.append(dict(t_nominal=c['t_nominal'], cmd=c['cmd'], read_back=rb, match=ok,
                             verify_flag_in_log=c['verify']))
    return dict(n_calls=len(calls), n_match=int(n_ok), all_match=bool(n_ok == len(calls)),
                n_error=int(sum(c['error'] is not None for c in calls)), changes=rows)


# ---------------------------------------------------------------- 3
def jumps(d, t_changes):
    t, pos = d['t_wall'], d['pom.pos']
    fxy = np.hypot(d['uav_input.thrust'][:, 0], d['uav_input.thrust'][:, 1])
    out = []
    for tc in t_changes:
        a = np.flatnonzero((t >= tc - WIN_PRE) & (t < tc))
        b = np.flatnonzero((t >= tc) & (t <= tc + WIN_POST))
        p_ref = pos[a].mean(axis=0)

        def win(idx, lead):
            sidx = np.r_[idx[0] - 1, idx] if lead else idx
            dev = pos[idx] - p_ref
            return dict(n=int(idx.size),
                        max_dev_m=float(np.max(np.linalg.norm(dev, axis=1))),
                        max_dev_xyz_m=np.max(np.abs(dev), axis=0).tolist(),
                        max_step_m=float(np.max(np.linalg.norm(np.diff(pos[sidx], axis=0), axis=1))),
                        thrust_xy_mean_N=float(fxy[idx].mean()),
                        thrust_xy_range_N=float(fxy[idx].max() - fxy[idx].min()),
                        max_thrust_xy_step_N=float(np.max(np.abs(np.diff(fxy[sidx])))))
        k = b[0]
        steps = np.abs(np.diff(fxy[np.r_[k - 1, b]]))
        out.append(dict(t_change_wall=float(tc), pre=win(a, False), post=win(b, True),
                        across_change=dict(pos_step_m=float(np.linalg.norm(pos[k] - pos[k - 1])),
                                           thrust_xy_step_N=float(abs(fxy[k] - fxy[k - 1]))),
                        post_max_thrust_step_at_s=float(t[b[int(np.argmax(steps))]] - tc)))
    return out


# ---------------------------------------------------------------- 4
def segments(calls, d, meta):
    ch = [c['t_wall'] for c in calls if c['kind'] == CALL_CHANGE]
    rep = [c['t_wall'] for c in calls if c['kind'] == CALL_REPEAT]
    ev = {e['name']: e for e in json.loads(str(d['events_json']))}
    t_land = next(e['wall_start'] for e in json.loads(str(d['events_json']))
                  if e['name'].startswith('maneuver.goto') and e['args']['args'][2] == 0.0)
    return [
        ('hover Kpxy=5 (before)', ch[0] - SEG_LEAD_S, ch[0], 5.0),
        ('hover Kpxy=6', ch[0], ch[1], 6.0),
        ('hover Kpxy=5 (after)', ch[1], rep[0], 5.0),
        ('repeat block Kpxy=5', rep[0], rep[-1] + DT, 5.0),
        ('hover after repeats', rep[-1] + DT, t_land, 5.0),
    ], t_land, ev


def cadence(ts, t0, t1):
    m = (ts >= t0) & (ts < t1)
    x = ts[m]
    if x.size < 2:
        return dict(rows=int(x.size))
    gaps = np.diff(x)
    return dict(rows=int(x.size), rows_per_s=float(x.size / (t1 - t0)),
                median_gap_ms=float(1e3 * np.median(gaps)), max_gap_ms=float(1e3 * gaps.max()))


def gain_fit(up, t0, t1, edge_s=0.01):
    # edge_s: drop rows within 10 ms of the segment end (the next change call)
    m = (up['ts'] >= t0 + SETTLE_SKIP_S) & (up['ts'] < t1 - edge_s)
    out = {}
    for ax in ('x', 'y'):
        f, e, ev, ad = up['f' + ax][m], up['e_' + ax][m], up['e_v' + ax][m], up['a' + ax + 'd'][m]
        A = np.c_[e, ev, ad]
        coef, *_ = np.linalg.lstsq(A, f, rcond=None)
        res = f - A @ coef
        A2 = np.c_[e, ev]
        coef2, *_ = np.linalg.lstsq(A2, f, rcond=None)
        out[ax] = dict(n=int(m.sum()), a=float(coef[0]), b=float(coef[1]), c_acc=float(coef[2]),
                       resid_rms_N=float(np.sqrt(np.mean(res ** 2))),
                       without_acc_term=dict(a=float(coef2[0]), b=float(coef2[1]),
                                             resid_rms_N=float(np.sqrt(np.mean((f - A2 @ coef2) ** 2)))))
    return out


def switch_instants(up, calls, kv, mass, half_win=0.05):
    """Per change call: uavpos.log rows within +-half_win of the call start; each row is
    assigned the Kpxy (old or new) whose force law f = mass*ad - Kp*e - kv*ev fits better.
    Times are relative to the host t_wall of the call start; clock/timestamp resolution
    between the two is a few ms (see loop.clock_offset)."""
    ts = up['ts']
    out, prev = [], None
    for c in calls:
        if c['kind'] != CALL_CHANGE:
            continue
        new = c['cmd']['Kpxy']
        old = 5.0 if prev is None else prev
        prev = new
        m = (ts >= c['t_wall'] - half_win) & (ts < c['t_wall'] + half_win)
        rec = dict(kpxy_old=old, kpxy_new=new, set_ms=1e3 * c['set_s'])
        for ax in ('x', 'y'):
            f, e, ev, ad = up['f' + ax][m], up['e_' + ax][m], up['e_v' + ax][m], up['a' + ax + 'd'][m]
            r_old = np.abs(f - (mass * ad - old * e - kv * ev))
            r_new = np.abs(f - (mass * ad - new * e - kv * ev))
            is_new = r_new < r_old
            idx = np.flatnonzero(is_new)
            first = float(1e3 * (ts[m][idx[0]] - c['t_wall'])) if idx.size else None
            rec[ax] = dict(rows=int(m.sum()), first_new_row_ms=first,
                           n_transitions=int(np.sum(np.diff(is_new.astype(int)) != 0)),
                           min_abs_e_m=float(np.abs(e).min()))
        out.append(rec)
    return out


def servo_evidence(up, d, segs, t_land, calls):
    ts = up['ts']
    seg_rows = []
    for name, t0, t1, k in segs:
        m = (up['ts'] >= t0) & (up['ts'] < t1)
        md = (d['t_wall'] >= t0) & (d['t_wall'] < t1)
        trk = np.linalg.norm(d['pom.pos'][md] - d['phynt_des.pos'][md], axis=1)
        seg_rows.append(dict(
            name=name, t0=float(t0), t1=float(t1), duration_s=float(t1 - t0), kpxy_commanded=k,
            cadence=cadence(ts, t0, t1), fit=gain_fit(up, t0, t1),
            uavpos_e_max_abs_m={c: float(np.max(np.abs(up['e_' + c][m]))) for c in 'xyz'},
            pom_minus_phynt_des_m=dict(n_valid=int(np.isfinite(trk).sum()), mean=float(np.nanmean(trk)),
                                       max=float(np.nanmax(trk)))))
    around = []
    for c in calls:
        if c['kind'] in (CALL_CHANGE, CALL_REPEAT):
            w = cadence(ts, c['t_wall'] - 0.1, c['t_wall'] + 0.1)
            around.append(w.get('max_gap_ms', np.nan))
    around = np.asarray(around, float)
    flight = cadence(ts, segs[0][1], t_land)
    # landing: after every call
    ml = d['t_wall'] >= t_land
    land = dict(t_land_goto_wall=float(t_land),
                pom_z_at_land_goto=float(d['pom.pos'][ml][0, 2]),
                pom_z_last=float(d['pom.pos'][-1, 2]),
                phynt_des_z_last=float(d['phynt_des.pos'][-1, 2]),
                max_pom_minus_phynt_des_m=float(np.nanmax(np.linalg.norm(
                    d['pom.pos'][ml] - d['phynt_des.pos'][ml], axis=1))),
                uavpos_log_last_row_minus_land_goto_s=float(ts[-1] - t_land))
    uts = d['uav_input.ts']
    hover = (d['t_wall'] >= segs[0][1]) & (d['t_wall'] < t_land)
    return dict(segments=seg_rows,
                uavpos_log_max_gap_within_0p1s_of_calls_ms=dict(
                    n=int(around.size), max=float(np.nanmax(around)), median=float(np.nanmedian(around))),
                uavpos_log_flight_cadence=flight,
                uav_input_ts_strictly_increasing_in_hover=bool(np.all(np.diff(uts[hover]) > 0)),
                landing=land)


# ---------------------------------------------------------------- 5
def loop(d):
    dt = np.diff(d['t_mono'])
    late = d['late_s']
    return dict(n_cycles=int(d['i'].size), nominal_period_ms=1e3 * DT,
                period_ms=dict(mean=float(1e3 * dt.mean()), median=float(1e3 * np.median(dt)),
                               p95=float(1e3 * np.percentile(dt, 95)), max=float(1e3 * dt.max()),
                               min=float(1e3 * dt.min())),
                n_intervals_over_1p5_period=int(np.sum(dt > 1.5 * DT)),
                n_missed_slots_late_over_period=int(np.sum(late > DT)),
                late_ms=dict(p95=float(1e3 * np.percentile(late, 95)), max=float(1e3 * late.max()),
                             last=float(1e3 * late[-1])),
                read_all_ms=lat_stats(1e3 * d['read_s']),
                clock_offset_twall_minus_pom_ts_ms=dict(
                    median=float(1e3 * np.nanmedian(d['t_wall'] - d['pom.ts'])),
                    p95_abs=float(1e3 * np.nanpercentile(np.abs(d['t_wall'] - d['pom.ts']), 95))))


# ---------------------------------------------------------------- plot
def plot(path, calls, d, up, t_changes, segs):
    t0 = segs[0][1]
    sel = [c for c in calls if c['kind'] in (CALL_CHANGE, CALL_REPEAT)]
    fig, ax = plt.subplots(4, 1, figsize=(10, 11))
    tc = np.array([c['t_wall'] for c in sel]) - t0
    ax[0].plot(tc, [1e3 * c['set_s'] for c in sel], '.', label='set_servo_gain')
    ax[0].plot(tc, [1e3 * c['get_s'] for c in sel], '.', label='get_servo_parameters')
    ax[0].plot(tc, [1e3 * (c['set_s'] + c['get_s']) for c in sel], '.', label='set+get')
    ax[0].axhline(10, color='k', lw=0.8, ls='--', label='p95 limit 10 ms')
    ax[0].set_ylabel('round trip [ms]'); ax[0].legend(fontsize=8)
    t = d['t_wall'] - t0
    for k, lbl in enumerate('xyz'):
        ax[1].plot(t, d['pom.pos'][:, k] - d['phynt_des.pos'][:, k], lw=0.8, label=f'pom - phynt desired {lbl}')
    ax[1].set_ylabel('[m]'); ax[1].legend(fontsize=8)
    ax[2].plot(t, np.hypot(d['uav_input.thrust'][:, 0], d['uav_input.thrust'][:, 1]), lw=0.8)
    ax[2].set_ylabel('uav_input thrust_xy [N]')
    ax[3].plot(t, d['kpxy_cmd'], lw=1.2, label='Kpxy commanded')
    ax[3].set_ylabel('Kpxy'); ax[3].set_xlabel(f's from {segs[0][0]} start')
    for a in ax:
        for x in t_changes:
            a.axvline(x - t0, color='r', lw=0.6, alpha=0.6)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    log_dir = argv[0] if argv else LOG_DIR
    with open(CRITERIA) as f:
        crit = json.load(f)
    calls, meta, d, up = load(log_dir)
    t_changes = [c['t_wall'] for c in calls if c['kind'] == CALL_CHANGE]
    segs, t_land, _ = segments(calls, d, meta)
    res = dict(
        inputs=dict(log_dir=os.path.relpath(log_dir, REPO), criteria=os.path.relpath(CRITERIA, REPO),
                    criteria_sha256=sha256(CRITERIA), npz_sha256=sha256(os.path.join(log_dir, NPZ_NAME)),
                    gain_calls_sha256=sha256(os.path.join(log_dir, 'gain_calls.json')),
                    uavpos_log_sha256=sha256(os.path.join(log_dir, 'uavpos.log')),
                    git_rev_at_run=meta['git_rev'], where=meta['where'], genomix_host=meta['genomix_host'],
                    abort=meta['abort'], error=meta['error'], read_error_counts=meta['read_error_counts']),
        latency=latency(calls, crit),
        readback=readback(calls, crit),
        position_jump=jumps(d, t_changes),
        servo=servo_evidence(up, d, segs, t_land, calls),
        switch=switch_instants(up, calls, kv=meta['initial_gains']['read']['Kvxy'],
                               mass=float(PARAMS_MASS)),
        loop=loop(d),
    )
    m_lat = meta['latency']['set_plus_get_ms']
    res['crosscheck_meta_latency_p95'] = dict(meta=m_lat['p95'], recomputed=res['latency']['set_plus_get_ms']['p95'])
    os.makedirs(OUT_DIR, exist_ok=True)
    with open(os.path.join(OUT_DIR, 'metrics.json'), 'w') as f:
        json.dump(res, f, indent=1)
    plot(os.path.join(OUT_DIR, 'gain_probe.png'), calls, d, up, t_changes, segs)
    print(json.dumps(res, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
