"""
a05_impedance_baseline — analysis of the t05 flight (fixed-gain impedance, steady wall contact)
against noc/config/t05_impedance_baseline_criteria.json (read, never edited).

Inputs (raw): <log_dir>/meta.json, events.json, ft.log (log_ft.sh), pom.log, maneuver.log,
phynt.log, rotorcraft.log (+ opti.log for the RTF estimate). Definitions are quoted from the
criteria file; the gate thresholds are read from it.

  C1  no abort, no error, no read error (pending-phase errors excluded, as t03/t04)
  C2  F_ft = |median of the 0.5 s (sim time) moving average of Fn - bias| over the last 10 s
      (sim time) before the retreat goto, within rel_tol of F_pred = Kpxy * d0 = 0.92 N
  C3  rotor speeds within [wmin / 0.9, 0.9 wmax] while airborne

Reported, not gated: impact (velocity at contact, F/T peak, rebound, continuity of contact,
settling time to the steady force, with the run's RTF), WO efx vs F/T, x position / d0 / tip
penetration in contact, prediction variants, RTF (meta /stats, gyro vs optitrack, F/T stamps vs
wall). t04 (admittance) values from the same functions on logs/noc/t04_ft_check: context only.

The scenario (goto roles, windows) is read from meta.json['scenario'] (criteria change_log:
timeline_nominal_s is not read).

Usage: .venv/bin/python -m noc.analysis.a05_impedance_baseline [log_dir]
Writes noc/results/05_impedance_baseline/{metrics.json, contact.png} and
noc/results/05_impedance_baseline.md
"""

import json
import math
import os
import subprocess
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from noc.analysis import a04_ft_check as A4
from noc.analysis import rtf_logs
from noc.analysis.baseline_06a import sha256
from noc.analysis.logs import read_dir
from noc.common import ft_log
from noc.common import params as P

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
LOG_DIR = os.path.join(REPO, 'logs', 'noc', 't05_baseline')
T04_DIR = os.path.join(REPO, 'logs', 'noc', 't04_ft_check')
OUT_DIR = os.path.join(REPO, 'noc', 'results', '05_impedance_baseline')
REPORT = os.path.join(REPO, 'noc', 'results', '05_impedance_baseline.md')
CRITERIA = os.path.join(REPO, 'noc', 'config', 't05_impedance_baseline_criteria.json')
FT_NAME = 'ft.log'

ENVELOPE_S = 0.1          # criteria definitions.ft_wall_time
MA_S = 0.5                # criteria definitions.filtered
LAST_S = 10.0             # criteria definitions.contact_last_10s
Z_FLY = 0.5               # criteria definitions.airborne_span
GRID_HZ = 100.0
T04_CONTEXT_N = 0.616     # 04_ft_check.md section 4 (short envelope), admittance chain, K_x = 10
# impact (reported, not gated; chosen before the t05 flight, applied identically to t04)
IMPULSE_N = 0.5           # contact impulse: |Fn - bias| > 0.5 N (04b_impulse_origin.md threshold)
STEP_S = 0.002            # physics step: consecutive samples of one impulse
GAP_S = 0.25              # separation: no impulse for > 0.25 s sim (t04 steady gaps: median 16 ms, p95 137 ms)
PEAK_S = 1.0              # peak search after the onset (sim s)
PEAK_MA_S = 0.1           # mean-force peak: 0.1 s moving average
REBOUND_S = 2.0           # a separation starting within this time after the onset = rebound
SETTLE_BAND = 0.10        # settled: 0.5 s MA within max(10 % F_ss, 2 std over the last 10 s) of F_ss
SETTLE_MIN_OUT_S = 0.6    # excursions out of the band shorter than this (one impulse: <= 0.5 s) are ignored


def load_criteria(path=CRITERIA):
    with open(path) as f:
        c = json.load(f)
    r = subprocess.run(['git', '-C', REPO, 'log', '-1', '--format=%H %cI', '--', os.path.relpath(path, REPO)],
                       capture_output=True, text=True)
    return c, dict(path=os.path.relpath(path, REPO), sha256=sha256(path), committed=r.stdout.strip() or None)


# ---------------------------------------------------------------- helpers (unit-tested)
def moving_average(t, x, width):
    """Centred moving average: mean of x over samples with t within +/- width/2 (t sorted)."""
    c = np.concatenate([[0.0], np.cumsum(x)])
    lo = np.searchsorted(t, t - width / 2, side='left')
    hi = np.searchsorted(t, t + width / 2, side='right')
    return (c[hi] - c[lo]) / (hi - lo)


def sim_of_wall(t_ft_wall, stamp, t_event):
    """Header stamp of the F/T sample whose mapped wall time is nearest to t_event."""
    return float(stamp[int(np.argmin(np.abs(t_ft_wall - t_event)))])


def contact_force(stamp, f_filt, t_end, last=LAST_S):
    m = (stamp >= t_end - last) & (stamp < t_end)
    if not m.any():
        return dict(n=0, F_ft=None)
    x = f_filt[m]
    return dict(n=int(m.sum()), F_ft=float(abs(np.median(x))), median=float(np.median(x)), mean=float(np.mean(x)),
                min=float(np.min(x)), max=float(np.max(x)), window_sim=[float(t_end - last), float(t_end)])


def airborne_span(pom, z_fly=Z_FLY):
    m = np.isfinite(pom['z']) & (pom['z'] > z_fly)
    if not m.any():
        return None
    return float(pom['ts'][m][0]), float(pom['ts'][m][-1])


def rotor_check(rc, span, wmin, wmax, frac):
    m = (rc['ts'] >= span[0]) & (rc['ts'] <= span[1])
    W = np.c_[[rc[f'meas_v{i}'][m] for i in range(P.N_ROTORS)]].T
    w = W[np.isfinite(W)]
    if w.size == 0:
        return dict(n=0, passed=False)
    hi, lo = frac * wmax, wmin / frac
    return dict(n=int(w.size), max_hz=float(w.max()), min_hz=float(w.min()), upper_hz=hi, lower_hz=lo,
                max_frac_of_wmax=float(w.max() / wmax), passed=bool(w.max() <= hi and w.min() >= lo))


def impulse_events(stamp, F, t_from, t_to, thr=IMPULSE_N, step=STEP_S):
    """Contact impulses (04b): runs of consecutive samples with |F| > thr. Returns start times."""
    m = (stamp >= t_from) & (stamp < t_to) & (np.abs(F) > thr)
    t = stamp[m]
    if t.size == 0:
        return t
    new = np.r_[True, np.diff(t) > 1.5 * step]
    return t[new]


def impact(S, pom, t_contact_wall, t_retreat_wall, rtf):
    """Impact metrics in simulation time (wall-clock values = sim / rtf). S: ft signal dict.
    The simulated contact is a train of short impulses (04b_impulse_origin.md), so contact is
    judged on impulses and on moving averages, not on single samples."""
    st, F, tw = S['stamp'], S['Fn'], S['tw']
    t0 = sim_of_wall(tw, st, t_contact_wall)
    t1 = sim_of_wall(tw, st, t_retreat_wall)
    ev = impulse_events(st, F, t0, t1)
    if ev.size == 0:
        return dict(onset_sim=None, note=f'no |F| > {IMPULSE_N} N between the contact goto and the retreat')
    t_on = float(ev[0])
    i_on = int(np.argmin(np.abs(st - t_on)))
    tw_on = float(tw[i_on])
    gaps = np.diff(np.r_[ev, t1])
    seps = [(float(a), float(g)) for a, g in zip(ev, gaps) if g > GAP_S and a + g < t1 - 1e-9]
    reb = [x for x in seps if x[0] < t_on + REBOUND_S]
    mp = (st >= t_on) & (st < t_on + PEAK_S)
    ma_short = moving_average(st, F, PEAK_MA_S)
    ma = S['filt']
    steady = (st >= t1 - LAST_S) & (st < t1)
    F_ss = float(abs(np.median(ma[steady]))) if steady.any() else math.nan
    band = max(SETTLE_BAND * F_ss, 2 * float(np.std(ma[steady]))) if steady.any() else math.nan
    chk = (st >= t_on) & (st < t1 - MA_S / 2)
    out_band = chk & (np.abs(np.abs(ma) - F_ss) > band)
    # runs outside the band; a single impulse moves the 0.5 s MA for at most 0.5 s -> ignore runs <= SETTLE_MIN_OUT_S
    idx = np.flatnonzero(out_band)
    runs = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1) if idx.size else []
    long_runs = [r_ for r_ in runs if st[r_[-1]] - st[r_[0]] > SETTLE_MIN_OUT_S]
    if long_runs:
        t_last = float(st[long_runs[-1][-1]])
        settle, censored = t_last - t_on, bool(t_last > t1 - MA_S / 2 - 1.0)
    else:
        settle, censored = 0.0, False
    dur = t1 - t_on
    res = dict(onset_sim=t_on, onset_wall=tw_on, onset_after_goto_sim_s=t_on - t0,
               peak_raw_N=float(np.max(np.abs(F[mp]))) if mp.any() else None,
               peak_ma_0p1s_N=float(np.max(np.abs(ma_short[mp]))) if mp.any() else None,
               impulse_rate_hz=float(ev.size / dur) if dur > 0 else None,
               impulse_gap_median_s=float(np.median(np.diff(ev))) if ev.size > 1 else None,
               impulse_gap_max_s=float(np.max(gaps)) if gaps.size else None,
               separations=[dict(start_after_onset_sim_s=a - t_on, duration_sim_s=d) for a, d in seps],
               rebound=bool(reb), contact_continuous=not seps,
               F_steady_N=F_ss, settle_band_N=band,
               settle_sim_s=settle, settle_wall_s=settle / rtf if rtf else None, settle_censored=censored,
               rtf=rtf, definitions=dict(impulse_N=IMPULSE_N, gap_s=GAP_S, rebound_s=REBOUND_S, peak_s=PEAK_S,
                                         peak_ma_s=PEAK_MA_S, settle='0.5 s MA within max(10 % F_ss, 2 std) of F_ss; '
                                                'excursions <= 0.6 s ignored',
                                         F_ss='median of the 0.5 s MA over the last 10 s before the retreat'))
    if pom is not None and pom.n:
        res['vx_at_onset_wall_m_s'] = float(np.interp(tw_on, pom['ts'], pom['vx'])) if 'vx' in pom else None
        res['vx_at_onset_sim_m_s'] = (res['vx_at_onset_wall_m_s'] / rtf
                                      if (rtf and res['vx_at_onset_wall_m_s'] is not None) else None)
        res['x_at_onset_m'] = float(np.interp(tw_on, pom['ts'], pom['x']))
        w = (pom['ts'] >= tw_on) & (pom['ts'] <= tw_on + REBOUND_S / (rtf or 1.0))
        if w.any():
            x = pom['x'][w]
            k = int(np.argmax(x))
            res['x_max_after_onset_m'] = float(x[k])
            res['x_backoff_after_max_m'] = float(x[k] - x[k:].min())
    return res


def ft_signal(log_dir, L, free1_wall):
    """F/T in simulation time: stamps, mapped wall time, Fn - bias (world x), 0.5 s MA."""
    A, info = ft_log.read_ft(os.path.join(log_dir, FT_NAME))
    if info['n'] <= 10 or L.get('pom') is None or not L['pom'].n or None in free1_wall:
        return None, info
    o = np.argsort(A['stamp'], kind='stable')
    A = {k: v[o] for k, v in A.items()}
    tw, _ = A4.ft_wall_time(A, ENVELOPE_S)
    Fn = A4.body_to_world_x(L, tw, np.column_stack([A['fx'], A['fy'], A['fz']]))
    f1 = [sim_of_wall(tw, A['stamp'], x) for x in free1_wall]
    mb = (A['stamp'] >= f1[0]) & (A['stamp'] < f1[1])
    bias = float(Fn[mb].mean())
    F = Fn - bias
    return dict(tw=tw, stamp=A['stamp'], Fn=F, filt=moving_average(A['stamp'], F, MA_S), bias=bias,
                free1_sim=f1, n_free1=int(mb.sum())), info


def t04_context(log_dir=T04_DIR):
    """Same impact / steady metrics on the t04 admittance run (context only)."""
    if not os.path.isdir(log_dir):
        return dict(error=f'{log_dir} missing')
    with open(os.path.join(log_dir, 'events.json')) as f:
        events = json.load(f)
    L = read_dir(log_dir, names=('pom',))
    W = A4.window_walls(events)
    S, info = ft_signal(log_dir, L, W.get('FREE1', (None, None)))
    con = goto_by_nominal(events, 34.0)        # t04 WAYPOINTS: contact goto (1.55, 2 s) at 34 s
    ret = goto_by_nominal(events, 54.0)        # retreat at 54 s
    if S is None or con is None or ret is None:
        return dict(error='t04 F/T or events incomplete')
    m = (S['tw'] >= con['wall_start']) & (S['tw'] <= ret['wall_start'])
    rtf = float((S['stamp'][m][-1] - S['stamp'][m][0]) / (S['tw'][m][-1] - S['tw'][m][0]))
    return dict(run='t04_ft_check (admittance, AF K_x = 10)', F_ft_report_N=T04_CONTEXT_N,
                rtf_ft_stamps=rtf, impact=impact(S, L['pom'], con['wall_start'], ret['wall_start'], rtf),
                note='same functions and thresholds as t05; t04 hold before the retreat is 18 s wall')


def wall_equilibrium(x_ref, kp, k_wall, x_wall, reach):
    """Series springs Kp (reference) and K_WALL (wall): tip surface = x + reach."""
    pen0 = x_ref + reach - x_wall
    F = kp * k_wall / (kp + k_wall) * pen0
    return dict(F_N=F, d0_m=F / kp, penetration_m=F / k_wall)


# ---------------------------------------------------------------- analysis
def goto_by_nominal(events, t_nom):
    for e in events:
        if e['name'].startswith('maneuver.goto') and math.isclose(e['t_nominal'], t_nom, abs_tol=1e-6):
            return e
    return None


WO_MIN_ROWS = 10
LAG_MA_S = 0.2            # moving average applied to F/T and WO before the lag search
LAG_MAX_S = 1.0
SPAN_PRE_S, SPAN_POST_S = 2.0, 5.0     # lag span: [contact goto - 2 s, retreat goto + 5 s] (t04 definition)


def wo_series(L, nz, window):
    """WO efx with its time stamps. phynt.log when it covers the window; otherwise the
    phynt.external_wrench port recorded by the flight script at 50 Hz (npz). With af = 0 phynt
    stops writing phynt.log (t05: log_info total frozen at 44 entries after enable(af=0))."""
    ph = L.get('phynt')
    if ph is not None and ph.n:
        m = (ph['ts'] >= window[0]) & (ph['ts'] <= window[1])
        if m.sum() >= WO_MIN_ROWS:
            return dict(ts=ph['ts'], efx=ph['efx'], source='phynt.log', n_log_rows=int(ph.n))
    if nz is not None and 'ext_wrench.force' in nz:
        ok = nz['ext_wrench.valid.force'] & np.isfinite(nz['ext_wrench.ts'])
        t, f = nz['ext_wrench.ts'][ok], nz['ext_wrench.force'][ok, 0]
        t, idx = np.unique(t, return_index=True)
        return dict(ts=t, efx=f[idx], source='npz ext_wrench (phynt.external_wrench port, 50 Hz reads)',
                    n_log_rows=int(ph.n) if ph is not None else 0)
    return None


def wo_vs_ft(S, wo, c2, ev_contact, ev_retreat):
    if wo is None:
        return dict(source=None, note='no WO data (phynt.log empty and no npz ext_wrench)')
    a, b = c2['window_wall']
    m = (wo['ts'] >= a) & (wo['ts'] <= b)
    efx = wo['efx'][m]
    out = dict(source=wo['source'], n_log_rows=wo['n_log_rows'], n=int(m.sum()),
               note='signed: both negative when the wall pushes the robot in -x; window = C2 window on the wall clock')
    if efx.size < 3:
        return out
    mw = (S['tw'] >= a) & (S['tw'] <= b)
    grid = np.arange(a + MA_S, b - MA_S, 1 / GRID_HZ)
    ft_g = np.interp(grid, S['tw'][mw], moving_average(S['tw'][mw], S['Fn'][mw], MA_S))
    wo_g = np.interp(grid, wo['ts'][m], moving_average(wo['ts'][m], efx, MA_S))
    out.update(efx_median_N=float(np.median(efx)), efx_mean_N=float(np.mean(efx)),
               ft_median_N=c2['median'], ft_mean_N=c2['mean'],
               diff_median_N=float(np.median(efx) - c2['median']), diff_mean_N=float(np.mean(efx) - c2['mean']),
               rmse_ma_N=float(np.sqrt(np.mean((wo_g - ft_g) ** 2))))
    if ev_contact and ev_retreat:
        s0, s1 = ev_contact['wall_start'] - SPAN_PRE_S, ev_retreat['wall_start'] + SPAN_POST_S
        g = np.arange(s0, s1, 1 / GRID_HZ)
        ms = (S['tw'] >= s0 - 1) & (S['tw'] <= s1 + 1)
        mo = (wo['ts'] >= s0 - 1) & (wo['ts'] <= s1 + 1)
        if ms.sum() > 10 and mo.sum() > 10:
            ft = np.interp(g, S['tw'][ms], moving_average(S['tw'][ms], S['Fn'][ms], LAG_MA_S))
            woo = np.interp(g, wo['ts'][mo], moving_average(wo['ts'][mo], wo['efx'][mo], LAG_MA_S))
            lag, corr = A4.lag_xcorr(g, ft, woo, LAG_MAX_S, GRID_HZ)
            win = (g >= a) & (g <= b)
            r_win, b_win = A4.shifted_rmse(g, ft, g, woo, lag, win)
            r_span, b_span = A4.shifted_rmse(g, ft, g, woo, lag, np.ones_like(g, bool))
            corr_curve = {}
            for lg_ in (0.0, 0.2, 0.5, 0.8, 1.0):
                kk = int(round(lg_ * GRID_HZ))
                corr_curve[str(lg_)] = float(np.corrcoef(ft[:ft.size - kk], woo[kk:])[0, 1])
            out['xcorr_by_lag_s'] = corr_curve
            out['edges'] = edge_delays(S, wo, ev_contact['wall_start'], ev_retreat['wall_start'], c2['median'])
            out.update(lag_s=float(lag), lag_corr=float(corr), lag_span_wall=[float(s0), float(s1)],
                       rmse_lag_comp_window_N=r_win, bias_lag_comp_window_N=b_win,
                       rmse_lag_comp_span_N=r_span, bias_lag_comp_span_N=b_span,
                       lag_definition=f'cross-correlation of {LAG_MA_S} s moving averages on a {GRID_HZ:g} Hz wall '
                                      f'grid, +/- {LAG_MAX_S} s; positive = WO lags F/T; WO sampled at 50 Hz '
                                      '(resolution ~20 ms) when taken from the npz')
    return out


def edge_delays(S, wo, t_contact, t_retreat, F_ss, frac=0.5, win=8.0):
    """Time (wall s) after the contact / retreat goto at which the 0.2 s moving average of F/T and
    of WO crosses frac * F_ss. The release edge is the clean one; the onset of F/T is dominated by
    the impact transient."""
    out = {}
    for name, t, x in (('ft', S['tw'], moving_average(S['tw'], S['Fn'], LAG_MA_S)),
                       ('wo', wo['ts'], moving_average(wo['ts'], wo['efx'], LAG_MA_S))):
        m = (t > t_contact) & (t < t_contact + win)
        hit = np.flatnonzero(x[m] < frac * F_ss)
        out[f'{name}_onset_s'] = float(t[m][hit[0]] - t_contact) if hit.size else None
        m = (t > t_retreat) & (t < t_retreat + win)
        hit = np.flatnonzero(x[m] > frac * F_ss)
        out[f'{name}_release_s'] = float(t[m][hit[0]] - t_retreat) if hit.size else None
    out['release_delay_wo_minus_ft_s'] = (None if None in (out['wo_release_s'], out['ft_release_s'])
                                          else out['wo_release_s'] - out['ft_release_s'])
    out['onset_delay_wo_minus_ft_s'] = (None if None in (out['wo_onset_s'], out['ft_onset_s'])
                                        else out['wo_onset_s'] - out['ft_onset_s'])
    out['definition'] = f'{frac:g} x F_ss crossing of {LAG_MA_S} s moving averages, wall clock'
    return out


PHASES = ('ground', 'takeoff', 'free', 'contact', 'contact hold', 'retreat', 'land')


def phase_at(t_nom, scenario):
    ph = 'ground'
    for g in scenario.get('gotos', []):
        if t_nom >= g['t']:
            ph = g['role']
    if ph == 'contact':
        c = [g for g in scenario['gotos'] if g['role'] == 'contact'][0]
        if t_nom >= c['t'] + c['args'][4]:
            ph = 'contact hold'
    return ph


def long_intervals(nz, events, scenario, top=10, thr_ms=30.0):
    """Loop periods > thr_ms: the top ones with time, phase and where the time went."""
    if nz is None or 'loop.t_start_mono' not in nz:
        return None
    per = np.diff(nz['loop.t_start_mono']) * 1e3
    io_ms = 1e3 * (nz['loop.read_pom_s'] + nz['loop.nominal_s'] + np.nan_to_num(nz['loop.write_s']))
    mon = 1e3 * nz['read_s']
    tw, tn = nz['t_wall'], nz['t_nominal']

    def classify(k):
        w0 = tw[k] - (mon[k] + io_ms[k]) / 1e3
        w1 = w0 + per[k] / 1e3
        evs = [e for e in events if w0 - 0.01 <= e['wall_start'] <= w1]
        names = [e['name'] for e in evs]
        if any(n == 'phynt.set_wo_zero' for n in names):
            c = 'phynt.set_wo_zero (blocking activity call)'
        elif any(n.startswith('window') and n.endswith('end') for n in names):
            c = 'window end: live F/T statistics'
        elif any(n.startswith('verify_chain') for n in names):
            c = 'verify_chain + snapshot'
        elif mon[k] > 20:
            c = 'monitoring reads > 20 ms'
        elif io_ms[k] > 20:
            c = 'loop I/O > 20 ms'
        elif any('goto' in n for n in names):
            c = 'maneuver.goto call'
        else:
            c = 'outside the timed calls (F/T tail, recorder, sleep/scheduling)'
        return c, [dict(name=e['name'], blocked_s=round(e.get('wall_end', e['wall_start']) - e['wall_start'], 3))
                   for e in evs]
    long_ = np.flatnonzero(per > thr_ms)
    counts = {}
    for k in long_:
        c, _ = classify(k)
        counts[c] = counts.get(c, 0) + 1
    rows = []
    for k in long_[np.argsort(-per[long_])][:top]:
        c, evs = classify(k)
        rows.append(dict(cycle=int(k), t_nominal=float(tn[k]), phase=phase_at(tn[k], scenario), interval_ms=float(per[k]),
                         pom_ms=float(1e3 * nz['loop.read_pom_s'][k]), nominal_ms=float(1e3 * nz['loop.nominal_s'][k]),
                         write_ms=float(1e3 * nz['loop.write_s'][k]), monitoring_ms=float(mon[k]),
                         events=evs, dominant=c))
    return dict(n_over=int(long_.size), threshold_ms=thr_ms, counts=counts, top=rows,
                monitoring_ms=dict(median=float(np.median(mon)), p95=float(np.percentile(mon, 95))),
                loop_io_ms=dict(median=float(np.median(io_ms)), p95=float(np.percentile(io_ms, 95))),
                by_phase={p_: int(sum(1 for k in long_ if phase_at(tn[k], scenario) == p_)) for p_ in PHASES})


def analyse(log_dir, crit):
    C, E, D, Pr = crit['criteria'], crit['experiment'], crit['definitions'], crit['prediction']
    with open(os.path.join(log_dir, 'meta.json')) as f:
        meta = json.load(f)
    with open(os.path.join(log_dir, 'events.json')) as f:
        events = json.load(f)
    L = read_dir(log_dir, names=('pom', 'maneuver', 'phynt', 'rotorcraft', 'uavpos'))
    R = dict(inputs=dict(log_dir=os.path.relpath(log_dir, REPO),
                         sha256={f: sha256(os.path.join(log_dir, f)) for f in sorted(os.listdir(log_dir))
                                 if os.path.isfile(os.path.join(log_dir, f))}),
             meta={k: meta.get(k) for k in ('git_rev', 'where', 'mode', 'abort', 'error', 'read_error_counts',
                                            'read_error_counts_pending', 'pending', 'ft_stream')},
             missing_logs=[n for n, v in L.items() if v is None or v.n == 0])

    # C1
    n_err = int(sum((meta.get('read_error_counts') or {}).values()))
    R['C1'] = dict(abort=meta.get('abort'), error=None if meta.get('error') is None else meta['error'][-300:],
                   read_errors=n_err, passed=bool(meta.get('abort') is None and meta.get('error') is None and n_err == 0))

    # scenario (goto roles) from meta.json
    sc = meta.get('scenario') or {}
    role_t = {g['role']: g['t'] for g in sc.get('gotos', [])}
    R['scenario'] = sc
    ev_retreat = goto_by_nominal(events, role_t['retreat']) if 'retreat' in role_t else None
    ev_contact = goto_by_nominal(events, role_t['contact']) if 'contact' in role_t else None

    # F/T in simulation time
    W = A4.window_walls(events)
    S, info = ft_signal(log_dir, L, W.get('FREE1', (None, None)))
    R['ft_file'] = info
    c2 = dict(F_pred_N=Pr['F_pred_N'], rel_tol=Pr['rel_tol'], band_N=Pr['band_N'],
              min_samples=C['C2_contact_force']['min_samples'], passed=False)
    if S is not None and ev_retreat:
        A = dict(stamp=S['stamp'])
        tw, Fn, bias, filt = S['tw'], S['Fn'] + S['bias'], S['bias'], S['filt']
        t_end = sim_of_wall(tw, A['stamp'], ev_retreat['wall_start'])
        S['t_end'] = t_end
        cf = contact_force(A['stamp'], filt, t_end)
        c2.update(cf, bias_N=bias, free1_sim=S['free1_sim'], n_free1=S['n_free1'])
        if cf['n']:
            lo, hi = Pr['band_N']
            mw = (A['stamp'] >= t_end - LAST_S) & (A['stamp'] < t_end)
            c2['rel_err'] = (cf['F_ft'] - Pr['F_pred_N']) / Pr['F_pred_N']
            c2['frac_filtered_in_band'] = float(np.mean((np.abs(filt[mw]) >= lo) & (np.abs(filt[mw]) <= hi)))
            c2['raw_min_max_N'] = [float((Fn - bias)[mw].min()), float((Fn - bias)[mw].max())]
            c2['window_wall'] = [float(tw[mw][0]), float(tw[mw][-1])]
            c2['passed'] = bool(cf['n'] >= c2['min_samples'] and abs(c2['rel_err']) <= Pr['rel_tol'])
    else:
        S = {}
        c2['reason'] = 'missing F/T, pom.log, FREE1, scenario or retreat event'
    R['C2'] = c2

    # C3
    rl = E['rotor_limits_hz']
    span = airborne_span(L['pom']) if L.get('pom') is not None and L['pom'].n else None
    if span and L.get('rotorcraft') is not None and L['rotorcraft'].n:
        R['C3'] = dict(rotor_check(L['rotorcraft'], span, rl['wmin'], rl['wmax'], C['C3_rotor_margin']['upper_frac']),
                       airborne_span_wall=list(span))
    else:
        R['C3'] = dict(passed=False, reason='missing pom.log / rotorcraft.log or never airborne')
    R['all_pass'] = bool(R['C1']['passed'] and R['C2']['passed'] and R['C3']['passed'])

    # reported, not gated
    rep = {}
    if S and 'window_wall' in c2:
        rep['wo_vs_ft'] = wo_vs_ft(S, wo_series(L, load_npz(log_dir), c2['window_wall']), c2,
                                   ev_contact, ev_retreat)
    if W.get('CONTACT', (None, None))[1] and L.get('pom') is not None and L['pom'].n:
        a, b = W['CONTACT']
        pm = L['pom']
        m = (pm['ts'] >= a) & (pm['ts'] <= b)
        x = pm['x'][m]
        pos = dict(window_wall=[a, b], n=int(m.sum()))
        if m.any():
            pos.update(x_mean=float(x.mean()), x_std=float(x.std()), x_min=float(x.min()), x_max=float(x.max()))
            tip = A4.tip_surface_x(L, a, b, list(P.TIP_CENTER_B), P.TIP_RADIUS)
            pos['tip_surface_x_mean'] = float(tip.mean())
            pos['penetration_mean_m'] = float(tip.mean() - P.X_WALL)
            pos['penetration_max_m'] = float(tip.max() - P.X_WALL)
            nz = load_npz(log_dir)
            if nz is not None and 'loop.p_d' in nz:
                xd = np.interp(pm['ts'][m], nz['t_wall'], nz['loop.p_d'][:, 0])
                pos['x_d_source'] = 'npz loop.p_d (nominal held by the impedance loop)'
            elif L.get('maneuver') is not None and L['maneuver'].n:
                xd = np.interp(pm['ts'][m], L['maneuver']['ts'], L['maneuver']['x'])
                pos['x_d_source'] = 'maneuver.log'
            else:
                xd = None
            if xd is not None:
                d0 = xd - x
                pos.update(x_d_mean=float(xd.mean()), d0_mean_m=float(d0.mean()), d0_std_m=float(d0.std()))
        rep['position'] = pos
        Kp = E['uavpos_gains_expected']['Kpxy']
        rep['prediction_variants'] = dict(
            F_pred_N=Pr['F_pred_N'],
            F_Kpxy_d0_measured_N=Kp * pos['d0_mean_m'] if 'd0_mean_m' in pos else None,
            wall_equilibrium=wall_equilibrium(E['x_contact_m'], Kp, P.K_WALL, P.X_WALL,
                                              P.TIP_CENTER_B[0] + P.TIP_RADIUS),
            wall_equilibrium_note='idealised: K_WALL = 500 N/m from the world file (params.py ASSUMPTION), '
                                  'tip z offset and attitude ignored')
    if S and W.get('CONTACT', (None, None))[1]:
        a, b = W['CONTACT']
        m = (S['tw'] >= a) & (S['tw'] <= b)
        rtf_ft = float((S['stamp'][m][-1] - S['stamp'][m][0]) / (S['tw'][m][-1] - S['tw'][m][0])) if m.sum() > 2 else None
    else:
        rtf_ft = None
    rep['rtf'] = dict(rtf_logs.run_rtf(log_dir), ft_stamps_over_contact=rtf_ft)
    rep['loop'] = loop_stats(load_npz(log_dir))
    rep['loop_long_intervals'] = long_intervals(load_npz(log_dir), events, sc)
    rtf_run = rtf_ft or ((rep['rtf'].get('from_logs') or {}).get('rtf'))
    if S and ev_contact and ev_retreat:
        rep['impact'] = impact(S, L.get('pom'), ev_contact['wall_start'], ev_retreat['wall_start'], rtf_run)
        rep['impact']['rtf_source'] = 'F/T stamps over CONTACT' if rtf_ft else 'gyro vs optitrack'
    try:
        rep['t04_context'] = t04_context()
    except Exception as e:      # context only; never blocks the report
        rep['t04_context'] = dict(error=f'{type(e).__name__}: {e}')
    rep['t04_admittance_context'] = dict(F_ft_N=T04_CONTEXT_N, source='04_ft_check.md section 4 (short envelope)',
                                         chain='AF K_x = 10 in series with Kpxy = 5', note='context only')
    R['reported'] = rep
    return R, S, L


# ---------------------------------------------------------------- outputs
def _f(x, fmt='{:.3f}'):
    return '–' if x is None or (isinstance(x, float) and math.isnan(x)) else fmt.format(x)


def loop_md(lp):
    if not lp:
        return 'no loop record in the npz'
    pm, wm = lp.get('period_ms') or {}, lp.get('write_ms') or {}
    return (f"ConstantK; K used {lp['K_distinct']}, K_v {lp['K_v_distinct']}; max |p_r − p_d| "
            f"{lp['max_abs_p_r_minus_p_d']:.2e} m (identity expected). Period mean {_f(pm.get('mean'), '{:.2f}')} / "
            f"p95 {_f(pm.get('p95'), '{:.2f}')} / max {_f(pm.get('max'), '{:.1f}')} ms, {pm.get('n_over_30')} over 30 ms; "
            f"write mean {_f(wm.get('mean'), '{:.2f}')} / p95 {_f(wm.get('p95'), '{:.2f}')} ms; nominal from a live "
            f"maneuver sample {100 * lp['nominal_live_frac']:.0f} % of the periods (rest: held); loop errors "
            f"{lp['n_loop_errors']}.")


def summary_md(R):
    """Turkish summary of the validation (data-driven; numbers from this run)."""
    c2, rep = R['C2'], R['reported']
    imp, pos, pv = rep.get('impact') or {}, rep.get('position') or {}, rep.get('prediction_variants') or {}
    rt = rep.get('rtf') or {}
    rec = rt.get('recorded') or {}
    head = ('## Özet: temel impedance kontrolcüsü doğrulandı' if R['all_pass'] else
            '## Özet: temel impedance kontrolcüsü bu koşuda doğrulanmadı')
    d0 = pos.get('d0_mean_m')
    seps = imp.get('separations')
    L = [head, '',
         f"Sabit kazançlı uavpos (Kpxy = 5, K = K̄, referans şekillendirme özdeşlik) duvarla kalıcı temasta [ÖLÇÜM: F/T]:",
         '',
         f"- **Kalıcı kuvvet:** son 10 s sim, 0.5 s MA medyanı **{_f(c2.get('F_ft'))} N**; öngörü Kpxy·d₀ = 5 × 0.184 = "
         f"0.920 N, fark **{_f(None if c2.get('rel_err') is None else 100 * c2['rel_err'], '{:+.1f}')} %** "
         f"(sınır ±15 %). Ortalama {_f(None if c2.get('mean') is None else abs(c2['mean']))} N.",
         f"- **d₀:** ölçülen x_d − x = **{_f(d0, '{:.4f}')} ± {_f(pos.get('d0_std_m'), '{:.4f}')} m**; ön kayıtlı 0.184 m "
         f"({_f(None if d0 is None else 100 * (d0 - 0.184) / 0.184, '{:+.1f}')} %). Kpxy·d₀(ölçülen) = "
         f"{_f(pv.get('F_Kpxy_d0_measured_N'))} N [HESAP]; F/T ile fark "
         f"{_f(None if (pv.get('F_Kpxy_d0_measured_N') is None or c2.get('F_ft') is None) else 100 * (c2['F_ft'] - pv['F_Kpxy_d0_measured_N']) / pv['F_Kpxy_d0_measured_N'], '{:+.1f}')} %.",
         f"- **Temasın sürekliliği:** ilk darbeden geri çekilmeye kadar 0.25 s'den uzun darbesiz aralık "
         f"{'yok' if seps == [] else (str(len(seps)) + ' adet') if seps is not None else '–'}; geri sekme "
         f"{'yok' if imp.get('rebound') is False else 'var' if imp.get('rebound') else '–'}. Simüle temas sürekli bir "
         f"kuvvet değil, darbe dizisi ({_f(imp.get('impulse_rate_hz'), '{:.1f}')} Hz sim, aralık medyanı "
         f"{_f(imp.get('impulse_gap_median_s'))} s, en uzun {_f(imp.get('impulse_gap_max_s'))} s; 04b).",
         f"- **RTF:** /stats başlangıç {_f((rec.get('start') or {}).get('window'))}, son "
         f"{_f((rec.get('end') or {}).get('window'))}; temas sırasında F/T damgaları {_f(rt.get('ft_stamps_over_contact'))}. "
         "Kalıcı kuvvet statik; RTF'den bağımsız.",
         f"- **Bağlam (yalnız):** t04, admittance zinciri (AF K_x = 10, Kpxy = 5 ile seri): F/T {T04_CONTEXT_N} N."]
    return '\n'.join(L)


def wo_md(wo):
    if not wo or wo.get('source') is None:
        return f"no WO data: {(wo or {}).get('note', '–')}"
    e = wo.get('edges') or {}
    xc = wo.get('xcorr_by_lag_s') or {}
    return '\n'.join([
        f"- **Source:** {wo['source']}. phynt.log has {wo['n_log_rows']} rows: phynt stops writing its log once "
        'af = 0 (log_info total frozen after phynt.enable(af=0)); the WO itself keeps running (external_wrench port '
        'valid and updating).',
        f"- **Level (C2 window, last 10 s sim of contact):** WO efx median {_f(wo.get('efx_median_N'), '{:+.3f}')} N, "
        f"F/T median {_f(wo.get('ft_median_N'), '{:+.3f}')} N, difference WO − F/T {_f(wo.get('diff_median_N'), '{:+.3f}')} N "
        f"(means: {_f(wo.get('diff_mean_N'), '{:+.3f}')} N); RMSE of the 0.5 s moving averages {_f(wo.get('rmse_ma_N'))} N "
        f"(n = {wo.get('n')} WO samples).",
        f"- **Delay (edges, wall clock):** 50 % of the steady force after the retreat goto: F/T {_f(e.get('ft_release_s'))} s, "
        f"WO {_f(e.get('wo_release_s'))} s, **WO later by {_f(e.get('release_delay_wo_minus_ft_s'))} s**. At the onset: "
        f"F/T {_f(e.get('ft_onset_s'))} s, WO {_f(e.get('wo_onset_s'))} s after the contact goto (F/T onset dominated "
        'by the impact transient, so the release edge is the usable one).',
        f"- **Cross-correlation** (0.2 s MAs, ±1 s): best lag {_f(wo.get('lag_s'), '{:.2f}')} s with r = "
        f"{_f(wo.get('lag_corr'), '{:.2f}')}; the curve is flat (r at 0 / 0.2 / 0.5 / 0.8 / 1.0 s: "
        + ' / '.join(_f(xc.get(k), '{:.2f}') for k in ('0.0', '0.2', '0.5', '0.8', '1.0')) +
        f") and the lag-compensated RMSE ({_f(wo.get('rmse_lag_comp_window_N'))} N) is not smaller than the "
        'uncompensated one: this lag is not reliable on the impulsive F/T signal.',
        '- WO efx is an estimate, not a measurement (CLAUDE.md). WO gains K = 1 (06a set_wo_gains), i.e. a first-order '
        'observer with ~1 s time constant on the wall clock, consistent with the release delay [KESTİRİM].'])


def long_intervals_md(li):
    if not li:
        return 'no loop timing record'
    L = [f"**Periods > {li['threshold_ms']:g} ms: {li['n_over']}.** Where the time went (all of them): "
         + '; '.join(f'{k} {v}' for k, v in sorted(li['counts'].items(), key=lambda x: -x[1])) + '. By phase: '
         + ', '.join(f'{k} {v}' for k, v in li['by_phase'].items() if v) + '. Monitoring reads (8 sources after the '
         f"write) median {li['monitoring_ms']['median']:.1f} ms, p95 {li['monitoring_ms']['p95']:.1f} ms; loop I/O "
         f"(pom + maneuver read + write) median {li['loop_io_ms']['median']:.1f} ms.", '',
         '| # | t nominal [s] | phase | interval [ms] | pom / maneuver / write [ms] | monitoring [ms] | events in the cycle | where the time went |',
         '|---|---|---|---|---|---|---|---|']
    for n, r_ in enumerate(li['top'], 1):
        ev = ', '.join(f"{e['name']} ({e['blocked_s']:.3f} s)" for e in r_['events']) or '–'
        L.append(f"| {n} | {r_['t_nominal']:.2f} | {r_['phase']} | {r_['interval_ms']:.1f} | {r_['pom_ms']:.1f} / "
                 f"{r_['nominal_ms']:.1f} / {r_['write_ms']:.1f} | {r_['monitoring_ms']:.1f} | {ev} | {r_['dominant']} |")
    c = li['counts']
    L += ['', '**Causes [KESTİRİM from the table] and proposed fixes (not applied):**', '']
    if any('set_wo_zero' in k for k in c):
        L.append('- `phynt.set_wo_zero(duration=2)` is an activity called without `ack`: the script blocks until it '
                 'ends (~2.5 s wall) and the loop writes nothing meanwhile; uavpos holds the last p_r. In t05 this '
                 'happened in free hover with maneuver idle, so the reference would not have changed anyway. '
                 'Fix: call it with `ack=True` and keep stepping the loop.')
    if any('monitoring' in k for k in c):
        L.append(f"- Monitoring reads: 8 genomix round trips per cycle after the write (median "
                 f"{li['monitoring_ms']['median']:.1f} ms, p95 {li['monitoring_ms']['p95']:.1f} ms); they cause most "
                 'overruns. Fix: read only uav_input and ext_wrench every cycle and the others (phynt_ref, phynt_des, '
                 'wrench_meas, uavpos_ref, rotor_meas) at ~10 Hz, or move all monitoring reads to a background thread. '
                 'The loop I/O itself (pom + maneuver + write) stays the critical path.')
    if any('window end' in k for k in c):
        L.append('- Window ends: the live F/T statistics convert the whole F/T tail to arrays. Fix: drop the live '
                 'statistics (the analysis computes them offline) or compute them incrementally.')
    if any('outside the timed calls' in k for k in c):
        L.append('- Outside the timed calls: F/T tail polling/parsing, the recorder, prints and Python garbage '
                 'collection with growing lists are not timed in this version. Fix: time each part of the cycle and '
                 'log it; try gc.disable() during the loop with gc.collect() in hover.')
    L.append('- The loop schedules on absolute targets, so after an overrun it catches up without sleeping; no '
             'period is skipped, but p_r is updated late during the overrun.')
    return '\n'.join(L)


def impact_table(i5, i4, rtf4):
    def row(name, key, fmt='{:.3f}', f=None):
        g = (lambda d: d.get(key)) if f is None else f
        return f"| {name} | {_f(g(i5), fmt) if not isinstance(g(i5), (bool, str)) else g(i5)} | " \
               f"{_f(g(i4), fmt) if not isinstance(g(i4), (bool, str)) else g(i4)} |"
    if not i5.get('onset_sim') and not i4.get('onset_sim'):
        return f"no contact onset found (|F| > {IMPULSE_N} N): {i5.get('note')}"
    L = ['| | t05 impedance | t04 admittance (context only) |', '|---|---|---|',
         row('RTF used', 'rtf'),
         row('velocity at contact, pom vx (wall clock) [m/s]', 'vx_at_onset_wall_m_s'),
         row('velocity at contact, sim time = wall / RTF [m/s]', 'vx_at_onset_sim_m_s'),
         row('onset after the contact goto [sim s]', 'onset_after_goto_sim_s'),
         row('F/T peak, raw, first 1 s [N]', 'peak_raw_N', '{:.2f}'),
         row('F/T peak, 0.1 s moving average, first 1 s [N]', 'peak_ma_0p1s_N', '{:.2f}'),
         row('impulse rate in contact [Hz, sim]', 'impulse_rate_hz', '{:.1f}'),
         row('impulse gap median / max [sim s]', 'impulse_gap_median_s', '{}',
             f=lambda d: None if d.get('impulse_gap_median_s') is None else
             f"{d['impulse_gap_median_s']:.3f} / {d['impulse_gap_max_s']:.3f}"),
         row('x back-off after the max, 2 s [m]', 'x_backoff_after_max_m', '{:.4f}'),
         row('rebound (separation within 2 s)', 'rebound', f=lambda d: str(d.get('rebound'))),
         row('contact continuous until the retreat', 'contact_continuous', f=lambda d: str(d.get('contact_continuous'))),
         row('number of separations', 'separations', '{:d}', f=lambda d: len(d.get('separations') or [])),
         row('steady force F_ss, median 0.5 s MA, last 10 s [N]', 'F_steady_N'),
         row('settling band [N]', 'settle_band_N'),
         row('settling time into the band [sim s]', 'settle_sim_s', '{:.2f}'),
         row('settling time [wall s] = sim / RTF', 'settle_wall_s', '{:.2f}'),
         row('settling censored (last exit within 1 s of the end)', 'settle_censored',
             f=lambda d: str(d.get('settle_censored')))]
    return '\n'.join(L) + ('\n\nDefinitions: the simulated contact is a train of short impulses (04b); onset = first '
                           'impulse |F| > 0.5 N after the contact goto; separation = no impulse for > 0.25 s; rebound = '
                           'a separation within 2 s of the onset; settling on the 0.5 s moving average (mean force), band '
                           'max(10 % F_ss, 2 std over the last 10 s), excursions ≤ 0.6 s ignored. t04: same code on '
                           f'`logs/noc/t04_ft_check` (RTF from F/T stamps {_f(rtf4)}); its hold before the retreat is '
                           'shorter (18 s wall), so its steady force and settling are less settled.')


def report_md(R, info):
    c1, c2, c3, rep = R['C1'], R['C2'], R['C3'], R['reported']
    ok = lambda b: 'PASS' if b else '**FAIL**'
    pos = rep.get('position', {})
    wo = rep.get('wo_vs_ft', {})
    rt = rep['rtf']
    rec = rt.get('recorded') or {}
    pv = rep.get('prediction_variants', {})
    weq = pv.get('wall_equilibrium', {})
    L = ['# 05: fixed-gain impedance baseline (t05_impedance_baseline)', '',
         f"Status: **{'PASS' if R['all_pass'] else 'FAIL'}** (pre-registered criteria)", '',
         summary_md(R), '',
         f"- **Data:** `{R['inputs']['log_dir']}/`; flight code at git `{R['meta']['git_rev']}`, "
         f"run from `{R['meta']['where']}`, mode `{R['meta']['mode']}`.",
         f"- **Criteria:** `{info['path']}` (sha256 {info['sha256'][:12]}…, committed {info['committed']}). Not changed.",
         '- **Script:** `noc/analysis/a05_impedance_baseline.py`; outputs `noc/results/05_impedance_baseline/`.',
         '- **Reproduce:** `.venv/bin/python -m noc.analysis.a05_impedance_baseline`. No randomness.',
         f"- **RTF [ÖLÇÜM/HESAP]:** /stats start {_f((rec.get('start') or {}).get('window'))}, "
         f"end {_f((rec.get('end') or {}).get('window'))}; gyro↔optitrack {_f((rt.get('from_logs') or {}).get('rtf'))}; "
         f"F/T stamps over CONTACT {_f(rt.get('ft_stamps_over_contact'))}. "
         'The contact force is static and does not depend on RTF; the 30 s hold is wall clock.', '',
         '## Criteria', '',
         '| Criterion | Threshold | Value | |', '|---|---|---|---|',
         f"| C1 no abort / error / read error | none | abort={c1['abort'] is not None}, "
         f"error={c1['error'] is not None}, read errors {c1['read_errors']} | {ok(c1['passed'])} |",
         f"| C2 \\|median 0.5 s MA (Fn − bias)\\|, last 10 s sim of contact | {c2['band_N'][0]}–{c2['band_N'][1]} N "
         f"(0.92 ± 15 %), ≥ {c2['min_samples']} samples | {_f(c2.get('F_ft'))} N "
         f"({_f(None if c2.get('rel_err') is None else 100 * c2['rel_err'], '{:+.1f}')} %), n = {c2.get('n')} | {ok(c2['passed'])} |",
         f"| C3 rotor speeds while airborne | {_f(c3.get('lower_hz'), '{:.2f}')}–{_f(c3.get('upper_hz'), '{:.1f}')} Hz | "
         f"{_f(c3.get('min_hz'), '{:.1f}')}–{_f(c3.get('max_hz'), '{:.1f}')} Hz | {ok(c3['passed'])} |", '',
         '## Contact force (not gated beyond C2)', '',
         f"- F/T bias (FREE1, world x): {_f(c2.get('bias_N'), '{:+.4f}')} N.",
         f"- Filtered signal in the window: median {_f(c2.get('median'), '{:+.3f}')}, mean {_f(c2.get('mean'), '{:+.3f}')}, "
         f"min {_f(c2.get('min'), '{:+.3f}')}, max {_f(c2.get('max'), '{:+.3f}')} N; "
         f"{_f(None if c2.get('frac_filtered_in_band') is None else 100 * c2['frac_filtered_in_band'], '{:.1f}')} % "
         'of the filtered samples inside the band.',
         f"- Raw (unfiltered) min/max in the window: {c2.get('raw_min_max_N')} N.",
         f"- Prediction variants [HESAP]: Kpxy·d0 (pre-registered) {_f(pv.get('F_pred_N'))} N; "
         f"Kpxy·d0 measured {_f(pv.get('F_Kpxy_d0_measured_N'))} N; idealised wall equilibrium (K_WALL 500 N/m) "
         f"{_f(weq.get('F_N'))} N, d0 {_f(weq.get('d0_m'), '{:.4f}')} m.",
         f"- **Context only:** t04, admittance chain (AF K_x = 10 in series with Kpxy = 5): F/T {T04_CONTEXT_N} N.", '',
         '## Impact (reported, not gated; simulation time unless noted)', '',
         impact_table(rep.get('impact') or {}, ((rep.get('t04_context') or {}).get('impact')) or {},
                      (rep.get('t04_context') or {}).get('rtf_ft_stamps')), '',
         '## Impedance loop', '',
         loop_md(rep.get('loop')), '',
         long_intervals_md(rep.get('loop_long_intervals')), '',
         '## WO estimate vs F/T', '',
         wo_md(wo), '',
         '## Position in contact (CONTACT window, wall clock)', '',
         f"- pom x: mean {_f(pos.get('x_mean'), '{:.4f}')}, std {_f(pos.get('x_std'), '{:.4f}')}, "
         f"range {_f(pos.get('x_min'), '{:.4f}')}–{_f(pos.get('x_max'), '{:.4f}')} m.",
         f"- x_d (maneuver) {_f(pos.get('x_d_mean'), '{:.4f}')} m; d0 = x_d − x: {_f(pos.get('d0_mean_m'), '{:.4f}')} "
         f"± {_f(pos.get('d0_std_m'), '{:.4f}')} m (pre-registered 0.184).",
         f"- Tip surface vs wall face (x = 2.00): mean {_f(pos.get('penetration_mean_m'), '{:+.4f}')} m, "
         f"max {_f(pos.get('penetration_max_m'), '{:+.4f}')} m (positive = into the wall).", '',
         '## Notes', '',
         '- F/T is the physics-engine constraint wrench at ee_joint, not the wall force itself (m_ee (a − g) and friction).',
         '- WO efx and uavpos fx are estimates, not measurements (CLAUDE.md).',
         '- Window edges are mapped wall → sim through the F/T samples (0.1 s lower envelope).']
    return '\n'.join(L) + '\n'


def plot(path, R, S, L):
    if not S:
        return
    fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    t0 = S['tw'][0]
    ax[0].plot(S['tw'] - t0, S['Fn'], lw=0.3, color='0.7', label='F/T Fn − bias (raw)')
    ax[0].plot(S['tw'] - t0, S['filt'], lw=1.0, label='0.5 s MA (sim time)')
    if L.get('phynt') is not None and L['phynt'].n:
        ax[0].plot(L['phynt']['ts'] - t0, L['phynt']['efx'], lw=0.8, label='WO efx')
    lo, hi = R['C2']['band_N']
    for v in (-lo, -hi):
        ax[0].axhline(v, ls='--', lw=0.8, color='k')
    if 'window_wall' in R['C2']:
        ax[0].axvspan(R['C2']['window_wall'][0] - t0, R['C2']['window_wall'][1] - t0, alpha=0.15)
    ax[0].set_ylim(-2.5, 1.0)
    ax[0].set_ylabel('N'); ax[0].legend(fontsize=7)
    pm = L['pom']
    ax[1].plot(pm['ts'] - t0, pm['x'], label='pom x')
    if L.get('maneuver') is not None and L['maneuver'].n:
        ax[1].plot(L['maneuver']['ts'] - t0, L['maneuver']['x'], '--', label='maneuver x_d')
    ax[1].set_ylabel('m'); ax[1].set_xlabel('wall s'); ax[1].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


NPZ_NAME = 't05_impedance_baseline.npz'
CHECK_DIR = os.path.join(REPO, 'logs', 'noc', 't05_baseline_check')


def load_npz(log_dir):
    p = os.path.join(log_dir, NPZ_NAME)
    if not os.path.exists(p):
        return None
    with np.load(p) as d:
        return {k: d[k] for k in d.files if not k.endswith('_json')}


def loop_stats(nz):
    """Impedance loop record (t05 with noc/control/impedance_loop.py): period, write time, K used."""
    if nz is None or 'loop.period_s' not in nz:
        return None
    # element 0 = gap since the pre-flight step that wrote before the connection: not a loop period
    p_ = nz['loop.period_s'][1:]
    per = p_[np.isfinite(p_)] * 1e3
    wr = nz['loop.write_s'][np.isfinite(nz['loop.write_s'])] * 1e3
    K = np.unique(nz['loop.K'], axis=0)
    Kv = np.unique(nz['loop.K_v'], axis=0)
    out = dict(n=int(nz['i'].size),
               period_ms=dict(mean=float(per.mean()), p95=float(np.percentile(per, 95)), max=float(per.max()),
                              n_over_30=int((per > 30).sum())) if per.size else None,
               write_ms=dict(mean=float(wr.mean()), p95=float(np.percentile(wr, 95)), max=float(wr.max())) if wr.size else None,
               K_distinct=K.tolist(), K_v_distinct=Kv.tolist(),
               nominal_live_frac=float(np.mean(nz['loop.nominal_live'])),
               max_abs_p_r_minus_p_d=float(np.nanmax(np.abs(nz['loop.p_r'] - nz['loop.p_d']))),
               n_loop_errors=int(sum(1 for e in nz['loop.error'] if e)))
    return out


def n_samples(log_dir):
    """Recorded 50 Hz cycles of the flight loop (0 when it never started)."""
    p = os.path.join(log_dir, NPZ_NAME)
    if not os.path.exists(p):
        return 0
    with np.load(p) as d:
        return int(d['i'].size) if 'i' in d.files else 0


def preflight_record(log_dir, info, check_dir=CHECK_DIR):
    """No flight loop sample: nothing is evaluated against the criteria; the failure is recorded."""
    with open(os.path.join(log_dir, 'meta.json')) as f:
        meta = json.load(f)
    chk = None
    if check_dir and os.path.exists(os.path.join(check_dir, 'check.json')):
        with open(os.path.join(check_dir, 'check.json')) as f:
            chk = json.load(f)
    a = meta.get('after_start') or {}
    R = dict(status='PREFLIGHT_ERROR', criteria_evaluated=False, n_samples=0,
             inputs=dict(log_dir=os.path.relpath(log_dir, REPO),
                         sha256={f: sha256(os.path.join(log_dir, f)) for f in sorted(os.listdir(log_dir))
                                 if os.path.isfile(os.path.join(log_dir, f))}),
             git_rev=meta.get('git_rev'), where=meta.get('where'), mode=meta.get('mode'),
             error_tail=(meta.get('error') or '').strip().splitlines()[-1:] or None,
             after_start=a, ft_stream=meta.get('ft_stream'), rtf=meta.get('rtf'),
             ft_logger={k: (meta.get('ft_logger') or {}).get(k) for k in ('n_messages', 'n_bad', 'alive_at_stop')},
             check=None if chk is None else dict(error_tail=(chk.get('error') or '').strip().splitlines()[-1:] or None,
                                                 ft_stream=chk.get('ft_stream'),
                                                 n_ft_messages=(chk.get('ft_logger') or {}).get('n_messages')),
             criteria=info)
    return R


def preflight_md(R):
    rs = R.get('rtf') or {}
    L = ['# 05: fixed-gain impedance baseline (t05_impedance_baseline)', '',
         '**Status: pre-flight error. This is not a trial against the criteria.** The flight loop never ran '
         '(0 samples): no takeoff, no contact, nothing evaluated. The criteria file was not changed.', '',
         f"- **Data:** `{R['inputs']['log_dir']}/`; code at git `{R['git_rev']}`, run from `{R['where']}`, mode `{R['mode']}`.",
         f"- **Criteria:** `{R['criteria']['path']}` (sha256 {R['criteria']['sha256'][:12]}…), not evaluated.",
         f"- **Error:** `{(R['error_tail'] or ['–'])[0]}`",
         f"- **F/T logger:** {R['ft_logger']['n_messages']} messages, {R['ft_logger']['n_bad']} bad lines; "
         f"stream check: {R['ft_stream'] if R['ft_stream'] else 'not run (aborted before it)'}.",
         f"- **RTF /stats:** start {(rs.get('start') or {}).get('window')}, end {(rs.get('end') or {}).get('window')}.",
         '- **Reproduce:** `.venv/bin/python -m noc.analysis.a05_impedance_baseline` (detects 0 samples).']
    if R.get('check'):
        c = R['check']
        L += [f"- **Ground check (`logs/noc/t05_baseline_check/`):** error `{(c['error_tail'] or ['–'])[0]}`; "
              f"F/T stream check: {c['ft_stream'] if c['ft_stream'] else 'not run (aborted before it)'}; "
              f"{c['n_ft_messages']} F/T messages recorded."]
    a = R.get('after_start') or {}
    if a:
        L += ['', '## Impedance initialisation (logged by setup_06a.after_start)', '',
              '```', json.dumps({k: a[k] for k in a if k != 'chain_left'}, indent=1, default=str)[:4000], '```']
    L += ['', 'Diagnosis and next step: `noc/results/05_preflight_diagnosis.md`.']
    return '\n'.join(L) + '\n'


def main(argv=None, out_dir=OUT_DIR, report=REPORT, check_dir=CHECK_DIR):
    argv = sys.argv[1:] if argv is None else argv
    log_dir = argv[0] if argv else LOG_DIR
    crit, info = load_criteria()
    if n_samples(log_dir) == 0:
        R = preflight_record(log_dir, info, check_dir)
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, 'metrics.json'), 'w') as f:
            json.dump(R, f, indent=1, default=float)
        with open(report, 'w') as f:
            f.write(preflight_md(R))
        print(preflight_md(R))
        return 2
    R, S, L = analyse(log_dir, crit)
    R['criteria'] = info
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'metrics.json'), 'w') as f:
        json.dump(R, f, indent=1, default=float)
    plot(os.path.join(out_dir, 'contact.png'), R, S, L)
    with open(report, 'w') as f:
        f.write(report_md(R, info))
    print(report_md(R, info))
    return 0 if R['all_pass'] else 1


if __name__ == '__main__':
    sys.exit(main())
