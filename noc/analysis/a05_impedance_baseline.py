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

Reported, not gated: WO efx vs F/T, x position / d0 / tip penetration in contact, prediction
variants, RTF (meta /stats, gyro vs optitrack, F/T stamps vs wall), t04 admittance context.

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

    # F/T in simulation time
    A, info = ft_log.read_ft(os.path.join(log_dir, FT_NAME))
    R['ft_file'] = info
    W = A4.window_walls(events)
    gotos = crit['timeline_nominal_s']['gotos']
    ev_retreat = goto_by_nominal(events, gotos[4][0])
    ev_approach = goto_by_nominal(events, gotos[3][0])
    c2 = dict(F_pred_N=Pr['F_pred_N'], rel_tol=Pr['rel_tol'], band_N=Pr['band_N'],
              min_samples=C['C2_contact_force']['min_samples'], passed=False)
    S = {}
    if info['n'] > 10 and 'pom' not in R['missing_logs'] and ev_retreat and W.get('FREE1', (None, None))[1]:
        o = np.argsort(A['stamp'], kind='stable')
        A = {k: v[o] for k, v in A.items()}
        tw, _ = A4.ft_wall_time(A, ENVELOPE_S)
        Fn = A4.body_to_world_x(L, tw, np.column_stack([A['fx'], A['fy'], A['fz']]))
        f1 = [sim_of_wall(tw, A['stamp'], x) for x in W['FREE1']]
        mb = (A['stamp'] >= f1[0]) & (A['stamp'] < f1[1])
        bias = float(Fn[mb].mean())
        filt = moving_average(A['stamp'], Fn - bias, MA_S)
        t_end = sim_of_wall(tw, A['stamp'], ev_retreat['wall_start'])
        cf = contact_force(A['stamp'], filt, t_end)
        c2.update(cf, bias_N=bias, free1_sim=f1, n_free1=int(mb.sum()))
        if cf['n']:
            lo, hi = Pr['band_N']
            mw = (A['stamp'] >= t_end - LAST_S) & (A['stamp'] < t_end)
            c2['rel_err'] = (cf['F_ft'] - Pr['F_pred_N']) / Pr['F_pred_N']
            c2['frac_filtered_in_band'] = float(np.mean((np.abs(filt[mw]) >= lo) & (np.abs(filt[mw]) <= hi)))
            c2['raw_min_max_N'] = [float((Fn - bias)[mw].min()), float((Fn - bias)[mw].max())]
            c2['window_wall'] = [float(tw[mw][0]), float(tw[mw][-1])]
            c2['passed'] = bool(cf['n'] >= c2['min_samples'] and abs(c2['rel_err']) <= Pr['rel_tol'])
        S = dict(tw=tw, stamp=A['stamp'], Fn=Fn - bias, filt=filt, t_end=t_end)
    else:
        c2['reason'] = 'missing F/T, pom.log, FREE1 or retreat event'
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
    if S and L.get('phynt') is not None and L['phynt'].n and 'window_wall' in c2:
        a, b = c2['window_wall']
        ph = L['phynt']
        mp = (ph['ts'] >= a) & (ph['ts'] <= b)
        efx = ph['efx'][mp]
        mw = (S['tw'] >= a) & (S['tw'] <= b)
        grid = np.arange(a + MA_S, b - MA_S, 1 / GRID_HZ)
        ft_g = np.interp(grid, S['tw'][mw], moving_average(S['tw'][mw], S['Fn'][mw], MA_S))
        wo_g = np.interp(grid, ph['ts'][mp], moving_average(ph['ts'][mp], efx, MA_S)) if mp.sum() > 2 else grid * np.nan
        rep['wo_vs_ft'] = dict(efx_median_N=float(np.median(efx)) if efx.size else None,
                               efx_mean_N=float(np.mean(efx)) if efx.size else None,
                               ft_median_N=c2['median'], ft_mean_N=c2['mean'],
                               diff_median_N=float(np.median(efx) - c2['median']) if efx.size else None,
                               diff_mean_N=float(np.mean(efx) - c2['mean']) if efx.size else None,
                               rmse_ma_N=float(np.sqrt(np.nanmean((wo_g - ft_g) ** 2))) if grid.size else None,
                               note='signed: both negative when the wall pushes the robot in -x')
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
            if L.get('maneuver') is not None and L['maneuver'].n:
                xd = np.interp(pm['ts'][m], L['maneuver']['ts'], L['maneuver']['x'])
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
    rep['t04_admittance_context'] = dict(F_ft_N=T04_CONTEXT_N, source='04_ft_check.md section 4 (short envelope)',
                                         chain='AF K_x = 10 in series with Kpxy = 5', note='context only')
    R['reported'] = rep
    return R, S, L


# ---------------------------------------------------------------- outputs
def _f(x, fmt='{:.3f}'):
    return '–' if x is None or (isinstance(x, float) and math.isnan(x)) else fmt.format(x)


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
         '## WO estimate vs F/T (same window, wall clock)', '',
         f"- WO efx median {_f(wo.get('efx_median_N'), '{:+.3f}')} N, F/T median {_f(wo.get('ft_median_N'), '{:+.3f}')} N, "
         f"difference {_f(wo.get('diff_median_N'), '{:+.3f}')} N; means: difference {_f(wo.get('diff_mean_N'), '{:+.3f}')} N; "
         f"RMSE of the 0.5 s moving averages {_f(wo.get('rmse_ma_N'))} N.", '',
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


def main(argv=None, out_dir=OUT_DIR, report=REPORT):
    argv = sys.argv[1:] if argv is None else argv
    log_dir = argv[0] if argv else LOG_DIR
    crit, info = load_criteria()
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
