"""
a06_k_sweep — analysis of the t06 flight (static K sweep in steady wall contact, reference shaping)
against noc/config/t06_k_sweep_criteria.json (read, never edited).

Inputs (raw): <log_dir>/meta.json (meta.levels: ramp / hold bounds, wall), events.json, ft.log,
pom.log, rotorcraft.log, uavpos.log, t06_k_sweep.npz (loop.p_d, loop.K, loop.K_v, ext_wrench),
opti.log (RTF estimate). F/T processing as t05 (a05_impedance_baseline: Fn world x, 0.1 s envelope,
FREE1 bias, 0.5 s sim MA).

  C1  no abort, no error, no read error (as t05)
  C2  every level: |F_meas - K_x d0_meas| <= 10 % of K_x d0_meas over the last 8 s (sim) of the hold
  C3  rotor speeds within [wmin / 0.9, 0.9 wmax] while airborne
  C4  max r_xy = hypot(uavpos fx, fy) while airborne < 5 N

Reported, not gated: F_meas vs K_x line (slope ~ d0, intercept ~ 0: a check, not a model parameter),
WO - F/T per level, ramp tracking of K_x(t) d0, loop period, RTF.

Usage: .venv/bin/python -m noc.analysis.a06_k_sweep [log_dir]
Writes noc/results/06_k_sweep/{metrics.json, force_vs_k.png, sweep.png} and noc/results/06_k_sweep.md
"""

import json
import math
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from noc.analysis import a04_ft_check as A4
from noc.analysis import a05_impedance_baseline as A5
from noc.analysis import rtf_logs
from noc.analysis.baseline_06a import sha256
from noc.analysis.logs import read_dir

REPO = A5.REPO
LOG_DIR = os.path.join(REPO, 'logs', 'noc', 't06_k_sweep')
OUT_DIR = os.path.join(REPO, 'noc', 'results', '06_k_sweep')
REPORT = os.path.join(REPO, 'noc', 'results', '06_k_sweep.md')
CRITERIA = os.path.join(REPO, 'noc', 'config', 't06_k_sweep_criteria.json')
NPZ_NAME = 't06_k_sweep.npz'
LEVEL_LAST_S = 8.0        # criteria definitions.level_window
D0_T05 = 0.184            # context only (t05 / t04 d0)
Z_FLY = A5.Z_FLY


def load_npz(log_dir):
    p = os.path.join(log_dir, NPZ_NAME)
    if not os.path.exists(p):
        return None
    with np.load(p) as d:
        return {k: d[k] for k in d.files if not k.endswith('_json')}


# ---------------------------------------------------------------- helpers (unit-tested)
def level_window(stamp, tw, hold_wall, last=LEVEL_LAST_S):
    """Simulation-time window [t_end - last, t_end) of a hold; clipped to the hold start."""
    t_end = A5.sim_of_wall(tw, stamp, hold_wall[1])
    t_start = A5.sim_of_wall(tw, stamp, hold_wall[0])
    a = t_end - last
    clipped = a < t_start
    return (max(a, t_start), t_end), bool(clipped), t_end - t_start


def line_fit(K, F):
    """Least squares F = a K + b; also the slope of the line through the origin."""
    K, F = np.asarray(K, float), np.asarray(F, float)
    a, b = np.polyfit(K, F, 1)
    res = F - (a * K + b)
    a0 = float(np.sum(K * F) / np.sum(K * K))
    ss = float(np.sum((F - F.mean()) ** 2))
    return dict(slope_N_per_N_per_m=float(a), intercept_N=float(b), r2=1.0 - float(np.sum(res ** 2)) / ss if ss else None,
                slope_through_origin=a0, max_abs_residual_N=float(np.max(np.abs(res))))


def series_at(t_src, x_src, t):
    return np.interp(t, t_src, x_src)


# ---------------------------------------------------------------- analysis
def level_record(S, pom, nz, lv, crit):
    C2 = crit['criteria']['C2_level_force']
    hw = lv.get('hold_wall') or [None, None]
    out = dict(level=lv['level'], K_x=lv['K_x'], K_vx=lv['K_vx'], hold_wall=hw, passed=False)
    if None in hw or not S:
        out['reason'] = 'missing hold wall times or F/T'
        return out
    (a, b), clipped, span = level_window(S['stamp'], S['tw'], hw)
    m = (S['stamp'] >= a) & (S['stamp'] < b)
    out.update(window_sim=[float(a), float(b)], clipped=clipped, hold_sim_span_s=float(span), n=int(m.sum()))
    if not m.any():
        out['reason'] = 'no F/T samples in the window'
        return out
    f = S['filt'][m]
    wa, wb = float(S['tw'][m][0]), float(S['tw'][m][-1])
    out.update(window_wall=[wa, wb], F_median_signed_N=float(np.median(f)), F_meas_N=float(abs(np.median(f))),
               F_mean_N=float(np.mean(f)), rtf_ft=float((b - a) / (wb - wa)) if wb > wa else None)
    mp = (pom['ts'] >= wa) & (pom['ts'] <= wb)
    if mp.sum() < 3 or nz is None:
        out['reason'] = 'no pom samples or no npz in the window'
        return out
    xd = series_at(nz['t_wall'], nz['loop.p_d'][:, 0], pom['ts'][mp])
    d0 = xd - pom['x'][mp]
    out.update(d0_meas_m=float(np.median(d0)), d0_mean_m=float(np.mean(d0)), d0_std_m=float(np.std(d0)),
               x_mean_m=float(np.mean(pom['x'][mp])), x_d_median_m=float(np.median(xd)), n_pom=int(mp.sum()))
    mk = (nz['t_wall'] >= wa) & (nz['t_wall'] <= wb)
    if mk.any():
        out.update(K_x_recorded=[float(nz['loop.K'][mk, 0].min()), float(nz['loop.K'][mk, 0].max())],
                   K_vx_recorded=[float(nz['loop.K_v'][mk, 0].min()), float(nz['loop.K_v'][mk, 0].max())],
                   K_yz_recorded=np.unique(nz['loop.K'][mk, 1:], axis=0).tolist())
    Fp = lv['K_x'] * out['d0_meas_m']
    out.update(F_pred_N=float(Fp), diff_N=float(out['F_meas_N'] - Fp), rel_err=float((out['F_meas_N'] - Fp) / Fp)
               if Fp else None, F_context_N=float(lv['K_x'] * D0_T05))
    out['passed'] = bool(out['n'] >= C2['min_samples'] and out['rel_err'] is not None
                         and abs(out['rel_err']) <= C2['rel_tol'])
    return out


def wo_level(S, wo, lv):
    if wo is None or 'window_wall' not in lv:
        return None
    a, b = lv['window_wall']
    m = (wo['ts'] >= a) & (wo['ts'] <= b)
    if m.sum() < 3:
        return dict(n=int(m.sum()))
    e = float(np.median(wo['efx'][m]))
    return dict(n=int(m.sum()), source=wo['source'], efx_median_N=e, ft_median_N=lv['F_median_signed_N'],
                diff_N=e - lv['F_median_signed_N'])


def ramp_record(S, nz, seg, d0, d0_from):
    rw = seg.get('ramp_wall') or [None, None]
    out = dict(level=seg['level'], K_from=seg['K_x_from'], K_to=seg['K_x'], ramp_wall=rw, d0_m=d0, d0_from=d0_from)
    if None in rw or not S or nz is None or d0 is None:
        out['reason'] = 'missing ramp times, F/T, npz or d0'
        return out
    a, b = rw
    m = (S['tw'] >= a) & (S['tw'] <= b)
    out['n'] = int(m.sum())
    if m.sum() < 3:
        return out
    Kt = series_at(nz['t_wall'], nz['loop.K'][:, 0], S['tw'][m])
    exp = -Kt * d0                        # signed: the wall pushes the robot in -x (F/T negative)
    err = S['filt'][m] - exp
    i0, i1 = np.flatnonzero(m)[[0, -1]]
    dF = float(S['filt'][i1] - S['filt'][i0])
    dF_exp = float(-(seg['K_x'] - seg['K_x_from']) * d0)
    out.update(duration_wall_s=float(b - a), rmse_N=float(np.sqrt(np.mean(err ** 2))),
               max_abs_err_N=float(np.max(np.abs(err))), mean_err_N=float(np.mean(err)),
               dF_achieved_N=dF, dF_expected_N=dF_exp, dF_ratio=dF / dF_exp if dF_exp else None,
               note='filtered F/T (0.5 s sim MA) vs K_x(t) d0 on the F/T samples of the ramp (wall span); the MA '
                    'spans most of a 1 s ramp, so the achieved change is smoothed')
    return out


def analyse(log_dir, crit):
    C = crit['criteria']
    E = crit['experiment']
    with open(os.path.join(log_dir, 'meta.json')) as f:
        meta = json.load(f)
    with open(os.path.join(log_dir, 'events.json')) as f:
        events = json.load(f)
    L = read_dir(log_dir, names=('pom', 'phynt', 'rotorcraft', 'uavpos'))
    nz = load_npz(log_dir)
    R = dict(inputs=dict(log_dir=os.path.relpath(log_dir, REPO),
                         sha256={f: sha256(os.path.join(log_dir, f)) for f in sorted(os.listdir(log_dir))
                                 if os.path.isfile(os.path.join(log_dir, f))}),
             meta={k: meta.get(k) for k in ('git_rev', 'where', 'mode', 'abort', 'error', 'read_error_counts',
                                            'read_error_counts_pending', 'pending', 'ft_stream', 'finalize_error')},
             missing_logs=[n for n, v in L.items() if v is None or v.n == 0])
    n_err = int(sum((meta.get('read_error_counts') or {}).values()))
    R['C1'] = dict(abort=meta.get('abort'), error=None if meta.get('error') is None else meta['error'][-300:],
                   read_errors=n_err, passed=bool(meta.get('abort') is None and meta.get('error') is None and n_err == 0))

    W = A4.window_walls(events)
    pom = L.get('pom') if L.get('pom') is not None and L['pom'].n else None
    S, info = (A5.ft_signal(log_dir, L, W.get('FREE1', (None, None))) if pom is not None else (None, {}))
    R['ft_file'] = info
    S = S or {}
    levels = meta.get('levels') or []
    holds = [lv for lv in levels if lv.get('hold_nominal') is not None]
    R['levels'] = [level_record(S, pom, nz, lv, crit) for lv in holds] if pom is not None else []
    c2 = C['C2_level_force']
    R['C2'] = dict(rel_tol=c2['rel_tol'], min_samples=c2['min_samples'], n_levels=len(R['levels']),
                   n_expected=len(crit['sweep']['K_x_levels_N_per_m']),
                   passed=bool(len(R['levels']) == len(crit['sweep']['K_x_levels_N_per_m'])
                               and all(r['passed'] for r in R['levels'])))
    if S:
        R['C2']['bias_N'], R['C2']['free1_sim'], R['C2']['n_free1'] = S['bias'], S['free1_sim'], S['n_free1']

    span = A5.airborne_span(pom) if pom is not None else None
    rl = E['rotor_limits_hz']
    if span and L.get('rotorcraft') is not None and L['rotorcraft'].n:
        R['C3'] = dict(A5.rotor_check(L['rotorcraft'], span, rl['wmin'], rl['wmax'], C['C3_rotor_margin']['upper_frac']),
                       airborne_span_wall=list(span))
    else:
        R['C3'] = dict(passed=False, reason='missing pom.log / rotorcraft.log or never airborne')
    up = L.get('uavpos')
    if span and up is not None and up.n:
        mu = (up['ts'] >= span[0]) & (up['ts'] <= span[1])
        rxy = np.hypot(up['fx'][mu], up['fy'][mu])
        rxy = rxy[np.isfinite(rxy)]
        lim = C['C4_lateral_command']['r_xy_max_N']
        R['C4'] = dict(n=int(rxy.size), max_N=float(rxy.max()) if rxy.size else None,
                       p99_N=float(np.percentile(rxy, 99)) if rxy.size else None,
                       t_max_wall=float(up['ts'][mu][np.nanargmax(np.hypot(up['fx'][mu], up['fy'][mu]))]) if rxy.size else None,
                       limit_N=lim, passed=bool(rxy.size and rxy.max() < lim))
    else:
        R['C4'] = dict(passed=False, reason='missing uavpos.log or never airborne')
    R['all_pass'] = bool(R['C1']['passed'] and R['C2']['passed'] and R['C3']['passed'] and R['C4']['passed'])

    rep = {}
    ok = [r for r in R['levels'] if 'F_meas_N' in r and 'd0_meas_m' in r]
    if len(ok) >= 2:
        fit = line_fit([r['K_x'] for r in ok], [r['F_meas_N'] for r in ok])
        d0m = float(np.mean([r['d0_meas_m'] for r in ok]))
        fit.update(d0_meas_mean_m=d0m, slope_minus_d0_m=fit['slope_N_per_N_per_m'] - d0m,
                   slope_rel_to_d0=(fit['slope_N_per_N_per_m'] - d0m) / d0m,
                   note='check only; not used as a model parameter')
        rep['force_vs_K'] = fit
    ww = [r['window_wall'] for r in R['levels'] if 'window_wall' in r]
    wo = A5.wo_series(L, nz, (ww[0][0], ww[-1][1])) if ww else None
    rep['wo_vs_ft'] = [dict(level=r['level'], **(wo_level(S, wo, r) or {})) for r in R['levels']]
    d0_of = {r['level']: r.get('d0_meas_m') for r in R['levels']}
    ramps = []
    for i, seg in enumerate(levels):
        tgt = seg['level'] if seg['level'] != 'END' else (levels[i - 1]['level'] if i else None)
        ramps.append(ramp_record(S, nz, seg, d0_of.get(tgt), tgt if seg['level'] != 'END' else f'{tgt} (END ramp ends at Kbar)'))
    rep['ramp_tracking'] = ramps
    rep['loop'] = dict(timing_summary=meta.get('timing_summary'),
                       n_loop_errors=int(sum(1 for e in nz['loop.error'] if e)) if nz is not None else None,
                       nominal_live_frac=float(np.mean(nz['loop.nominal_live'])) if nz is not None else None)
    rep['rtf'] = dict(rtf_logs.run_rtf(log_dir), ft_stamps_per_level={r['level']: r.get('rtf_ft') for r in R['levels']})
    R['reported'] = rep
    return R, S, L, nz


# ---------------------------------------------------------------- outputs
_f = A5._f


def summary_md(R):
    lv = R['levels']
    fit = R['reported'].get('force_vs_K') or {}
    rec = (R['reported']['rtf'].get('recorded') or {})
    head = ('## Özet: referans şekillendirme beş K_x seviyesinde doğru kalıcı kuvveti verdi' if R['all_pass'] else
            '## Özet: referans şekillendirme bu koşuda tüm ölçütleri sağlamadı')
    worst = max((abs(r['rel_err']) for r in lv if r.get('rel_err') is not None), default=None)
    return '\n'.join([
        head, '',
        f"- K_x = {', '.join(_f(r['K_x'], '{:g}') for r in lv)} N/m; her seviyede F/T [ÖLÇÜM] ile K_x·d₀_ölçülen [HESAP] "
        f"arasındaki en büyük fark **{_f(None if worst is None else 100 * worst, '{:.1f}')} %** (sınır ±10 %).",
        f"- F–K_x doğrusu [HESAP]: eğim **{_f(fit.get('slope_N_per_N_per_m'), '{:.4f}')} m** (ortalama d₀_ölçülen "
        f"{_f(fit.get('d0_meas_mean_m'), '{:.4f}')} m, fark {_f(None if fit.get('slope_rel_to_d0') is None else 100 * fit['slope_rel_to_d0'], '{:+.1f}')} %), "
        f"sıfırdan sapma **{_f(fit.get('intercept_N'), '{:+.3f}')} N**, R² {_f(fit.get('r2'), '{:.4f}')}. Yalnızca kontrol.",
        f"- RTF /stats başlangıç {_f((rec.get('start') or {}).get('window'))}, son {_f((rec.get('end') or {}).get('window'))}; "
        'kalıcı kuvvet statik, RTF\'den bağımsız.'])


def report_md(R, info, crit):
    ok = lambda b: 'PASS' if b else '**FAIL**'
    c1, c2, c3, c4, rep = R['C1'], R['C2'], R['C3'], R['C4'], R['reported']
    rt = rep['rtf']
    rec = rt.get('recorded') or {}
    ts = (rep['loop'].get('timing_summary') or {})
    pm = ts.get('period_ms') or {}
    L = ['# 06: static K sweep by reference shaping (t06_k_sweep)', '',
         f"Status: **{'PASS' if R['all_pass'] else 'FAIL'}** (pre-registered criteria)", '',
         summary_md(R), '',
         f"- **Data:** `{R['inputs']['log_dir']}/`; flight code at git `{R['meta']['git_rev']}`, run from "
         f"`{R['meta']['where']}`, mode `{R['meta']['mode']}`.",
         f"- **Criteria:** `{info['path']}` (sha256 {info['sha256'][:12]}…, committed {info['committed']}).",
         '- **Script:** `noc/analysis/a06_k_sweep.py`; outputs `noc/results/06_k_sweep/`.',
         '- **Reproduce:** `.venv/bin/python -m noc.analysis.a06_k_sweep`. No randomness.',
         f"- **RTF [ÖLÇÜM/HESAP]:** /stats start {_f((rec.get('start') or {}).get('window'))}, end "
         f"{_f((rec.get('end') or {}).get('window'))}; gyro↔optitrack {_f((rt.get('from_logs') or {}).get('rtf'))}; "
         'F/T stamps per level: ' + ', '.join(f"{k} {_f(v)}" for k, v in rt['ft_stamps_per_level'].items()) + '.', '',
         '## Criteria', '',
         '| Criterion | Threshold | Value | |', '|---|---|---|---|',
         f"| C1 no abort / error / read error | none | abort={c1['abort'] is not None}, error={c1['error'] is not None}, "
         f"read errors {c1['read_errors']} | {ok(c1['passed'])} |",
         f"| C2 every level \\|F_meas − K_x·d₀_meas\\| | ≤ {100 * c2['rel_tol']:.0f} %, ≥ {c2['min_samples']} samples, "
         f"{c2['n_expected']} levels | {c2['n_levels']} levels, "
         f"{sum(1 for r in R['levels'] if r['passed'])} pass | {ok(c2['passed'])} |",
         f"| C3 rotor speeds while airborne | {_f(c3.get('lower_hz'), '{:.2f}')}–{_f(c3.get('upper_hz'), '{:.1f}')} Hz | "
         f"{_f(c3.get('min_hz'), '{:.1f}')}–{_f(c3.get('max_hz'), '{:.1f}')} Hz | {ok(c3['passed'])} |",
         f"| C4 max r_xy = \\|(fx, fy)\\| uavpos while airborne | < {c4.get('limit_N')} N | {_f(c4.get('max_N'), '{:.2f}')} N "
         f"(p99 {_f(c4.get('p99_N'), '{:.2f}')}) | {ok(c4['passed'])} |", '',
         '## Per level (last 8 s sim of each 20 s wall hold)', '',
         f"F/T bias (FREE1, world x) {_f(c2.get('bias_N'), '{:+.4f}')} N. F_meas [ÖLÇÜM: F/T]; d₀_meas = median(x_d − x) "
         'from pom over the same window [ÖLÇÜM: pom]; K_x·d₀_meas [HESAP].', '',
         '| level | K_x [N/m] | K_vx [N s/m] | F_meas [N] | d₀_meas [m] | K_x·d₀_meas [N] | diff [N] | diff [%] | n | clipped | K_x recorded | |',
         '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in R['levels']:
        L.append(f"| {r['level']} | {r['K_x']:g} | {_f(r['K_vx'])} | {_f(r.get('F_meas_N'))} | {_f(r.get('d0_meas_m'), '{:.4f}')} | "
                 f"{_f(r.get('F_pred_N'))} | {_f(r.get('diff_N'), '{:+.3f}')} | "
                 f"{_f(None if r.get('rel_err') is None else 100 * r['rel_err'], '{:+.1f}')} | {r.get('n')} | "
                 f"{r.get('clipped')} | {r.get('K_x_recorded')} | {ok(r['passed'])} |")
    fit = rep.get('force_vs_K') or {}
    L += ['', '## F_meas vs K_x (check only, not a model parameter)', '',
          '![force vs K](06_k_sweep/force_vs_k.png)', '',
          f"- Least squares F = a K_x + b: a = **{_f(fit.get('slope_N_per_N_per_m'), '{:.4f}')} m**, b = "
          f"**{_f(fit.get('intercept_N'), '{:+.4f}')} N**, R² {_f(fit.get('r2'), '{:.5f}')}, max residual "
          f"{_f(fit.get('max_abs_residual_N'), '{:.4f}')} N.",
          f"- Mean d₀_meas {_f(fit.get('d0_meas_mean_m'), '{:.4f}')} m: slope − d₀ = {_f(fit.get('slope_minus_d0_m'), '{:+.4f}')} m "
          f"({_f(None if fit.get('slope_rel_to_d0') is None else 100 * fit['slope_rel_to_d0'], '{:+.1f}')} %). Through the "
          f"origin: slope {_f(fit.get('slope_through_origin'), '{:.4f}')} m.",
          f"- Context only: K_x·0.184 m (t05 d₀) = " + ', '.join(_f(r.get('F_context_N')) for r in R['levels']) + ' N.', '',
          '## WO − F/T per level (reported)', '',
          '| level | WO efx median [N] | F/T median [N] | WO − F/T [N] | n WO |', '|---|---|---|---|---|']
    for w in rep['wo_vs_ft']:
        L.append(f"| {w['level']} | {_f(w.get('efx_median_N'), '{:+.3f}')} | {_f(w.get('ft_median_N'), '{:+.3f}')} | "
                 f"{_f(w.get('diff_N'), '{:+.3f}')} | {w.get('n')} |")
    src = next((w.get('source') for w in rep['wo_vs_ft'] if w.get('source')), None)
    L += ['', f"WO source: {src}. Signed (both negative when the wall pushes in −x). WO is an estimate (CLAUDE.md).", '',
          '## Ramp tracking (reported): filtered F/T vs −K_x(t)·d₀', '',
          '| ramp | K_x from → to | wall s | RMSE [N] | max \\|err\\| [N] | ΔF achieved / expected [N] | d₀ from |',
          '|---|---|---|---|---|---|---|']
    for r in rep['ramp_tracking']:
        L.append(f"| {r['level']} | {r['K_from']:g} → {r['K_to']:g} | {_f(r.get('duration_wall_s'), '{:.2f}')} | "
                 f"{_f(r.get('rmse_N'))} | {_f(r.get('max_abs_err_N'))} | {_f(r.get('dF_achieved_N'), '{:+.3f}')} / "
                 f"{_f(r.get('dF_expected_N'), '{:+.3f}')} | {r.get('d0_from')} |")
    L += ['', 'The 0.5 s sim moving average covers most of a ~1 s wall ramp (≈ 0.7 s sim at RTF 0.7), so the achieved '
          'change at the ramp end lags; the next hold shows the settled value. Dynamic: interpret with the RTF.', '',
          '![sweep](06_k_sweep/sweep.png)', '',
          '## Impedance loop', '',
          f"Period mean {_f(pm.get('mean'), '{:.2f}')} / p95 {_f(pm.get('p95'), '{:.2f}')} / max {_f(pm.get('max'), '{:.1f}')} ms, "
          f"{pm.get('n_over_25')} over 25 ms, {pm.get('n_over_30')} over 30 ms (n = {pm.get('n')}); loop errors "
          f"{rep['loop'].get('n_loop_errors')}; nominal from a live maneuver sample "
          f"{_f(None if rep['loop'].get('nominal_live_frac') is None else 100 * rep['loop']['nominal_live_frac'], '{:.0f}')} % of the periods.",
          '', '## Notes', '',
          '- F/T is the physics-engine constraint wrench at ee_joint, not the wall force itself.',
          '- The uavpos force law is f = m a_d + K (p_d − p) + K_v (v_d − v) + m g only through the reference shaping '
          '(Kbar fixed); in steady contact v = v_d = 0, so F = K_x d₀ is the quasi-static prediction.',
          '- Window edges are mapped wall → sim through the F/T samples (0.1 s lower envelope), as t05.']
    return '\n'.join(L) + '\n'


def plot(out_dir, R, S, L, nz):
    lv = [r for r in R['levels'] if 'F_meas_N' in r]
    if lv:
        fig, ax = plt.subplots(figsize=(6, 4.2))
        K = np.array([r['K_x'] for r in lv])
        ax.plot(K, [r['F_meas_N'] for r in lv], 'o', label='F/T F_meas (median, last 8 s sim)')
        if all('F_pred_N' in r for r in lv):
            ax.plot(K, [r['F_pred_N'] for r in lv], 'x', label='K_x · d₀_meas')
        fit = R['reported'].get('force_vs_K')
        if fit:
            k = np.linspace(0, K.max() * 1.05, 50)
            ax.plot(k, fit['slope_N_per_N_per_m'] * k + fit['intercept_N'], '--', lw=0.8,
                    label=f"fit a={fit['slope_N_per_N_per_m']:.4f} m, b={fit['intercept_N']:+.3f} N")
        ax.set_xlim(0, None); ax.set_ylim(0, None)
        ax.set_xlabel('K_x [N/m]'); ax.set_ylabel('contact force [N]'); ax.legend(fontsize=7); ax.grid(alpha=0.3)
        fig.tight_layout(); fig.savefig(os.path.join(out_dir, 'force_vs_k.png'), dpi=110); plt.close(fig)
    if S and nz is not None:
        fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
        t0 = S['tw'][0]
        ax[0].plot(S['tw'] - t0, -S['Fn'], lw=0.3, color='0.75', label='−(Fn − bias) raw')
        ax[0].plot(S['tw'] - t0, -S['filt'], lw=1.0, label='−0.5 s MA')
        d0 = np.interp(S['tw'], L['pom']['ts'], series_at(nz['t_wall'], nz['loop.p_d'][:, 0], L['pom']['ts']) - L['pom']['x'])
        ax[0].plot(S['tw'] - t0, series_at(nz['t_wall'], nz['loop.K'][:, 0], S['tw']) * d0, lw=0.8,
                   label='K_x(t)·(x_d − x)(t) [HESAP]')
        for r in lv:
            ax[0].axvspan(r['window_wall'][0] - t0, r['window_wall'][1] - t0, alpha=0.12)
        ax[0].set_ylim(-0.5, 4.0); ax[0].set_ylabel('N'); ax[0].legend(fontsize=7)
        ax[1].plot(nz['t_wall'] - t0, nz['loop.K'][:, 0], label='K_x'); ax[1].plot(nz['t_wall'] - t0, nz['loop.K_v'][:, 0], label='K_vx')
        ax[1].set_ylabel('gain'); ax[1].set_xlabel('wall s'); ax[1].legend(fontsize=7)
        fig.tight_layout(); fig.savefig(os.path.join(out_dir, 'sweep.png'), dpi=110); plt.close(fig)


def main(argv=None, out_dir=OUT_DIR, report=REPORT, criteria=CRITERIA):
    argv = sys.argv[1:] if argv is None else argv
    log_dir = argv[0] if argv else LOG_DIR
    crit, info = A5.load_criteria(criteria)
    R, S, L, nz = analyse(log_dir, crit)
    R['criteria'] = info
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'metrics.json'), 'w') as f:
        json.dump(R, f, indent=1, default=float)
    plot(out_dir, R, S, L, nz)
    md = report_md(R, info, crit)
    with open(report, 'w') as f:
        f.write(md)
    print(md)
    return 0 if R['all_pass'] else 1


if __name__ == '__main__':
    sys.exit(main())
