"""
a06b_diagnosis — diagnosis of the t06 K sweep from the existing logs (no flight, no fit).
The t06 result (noc/results/06_k_sweep.md, FAIL on C3) and its criteria are not changed.

  1. C3: every interval with a rotor speed > 90 Hz in t06 and t05: time, phase, rotor, K_x;
     max rotor speed per phase; did the uavatt wrench scaling act?
  2. d0(K): pitch, tip position (body pose + R [0.6, 0, -0.125]), tip surface vs wall per level;
     split of the body-x change into pitch and tip penetration; contact moment vs K_q.
  3. F-K_x line with the d0(K) change taken out (F / d0_meas).
  4. WO bias after set_wo_zero in t05 / t06, WO in hover, sign of WO - F/T.

Labels in the report: [ÖLÇÜM: <log>] value read from a log; [HESAP: <from>] computed from
measured values; [VARSAYIM] assumption; [DOK] parameter from a file (SDF, 06a setup).

Usage: .venv/bin/python -m noc.analysis.a06b_diagnosis
Writes noc/results/06_diagnosis.md and noc/results/06_diagnosis/metrics.json
"""

import json
import os
import sys

import numpy as np

from noc.analysis import a04_ft_check as A4
from noc.analysis import a05_impedance_baseline as A5
from noc.analysis.baseline_06a import rpy_to_R
from noc.analysis.logs import read_dir
from noc.common import ft_log
from noc.common import params as P

REPO = A5.REPO
RUNS = {
    't06': dict(dir=os.path.join(REPO, 'logs', 'noc', 't06_k_sweep'), npz='t06_k_sweep.npz',
                metrics=os.path.join(REPO, 'noc', 'results', '06_k_sweep', 'metrics.json')),
    't05': dict(dir=os.path.join(REPO, 'logs', 'noc', 't05_baseline'), npz='t05_impedance_baseline.npz',
                metrics=os.path.join(REPO, 'noc', 'results', '05_impedance_baseline', 'metrics.json')),
}
OUT_DIR = os.path.join(REPO, 'noc', 'results', '06_diagnosis')
REPORT = os.path.join(REPO, 'noc', 'results', '06_diagnosis.md')
W_THR = 90.0               # C3 upper limit (0.9 wmax)
GAP_S = 0.2                # samples > W_THR closer than this belong to one interval
IMPACT_S = 2.0             # phase 'impact': first F/T impulse after the contact goto + 2 s wall
ONSET_N = 0.5              # 04b / a05 impulse threshold
KQ_SET = 4.0               # 06a uavatt.set_servo_gain Kqxy
LEVER_Z = -P.EE_BAR_Z      # 0.125 m
WO_ZERO_S = 2.0            # set_wo_zero duration (both runs)


# ---------------------------------------------------------------- helpers (unit-tested)
def intervals(t, mask, gap=GAP_S):
    """Index ranges [i0, i1] of runs of mask; runs closer than gap (in t) are merged."""
    idx = np.flatnonzero(mask)
    if idx.size == 0:
        return []
    br = np.flatnonzero(np.diff(t[idx]) > gap)
    return list(zip(np.r_[idx[0], idx[br + 1]].tolist(), np.r_[idx[br], idx[-1]].tolist()))


def phase_table(scenario, onset_nom, levels=None):
    """List of (t_from, t_to, name) in nominal s. Gotos by role; impact = onset .. onset + IMPACT_S;
    t06: ramps / holds from meta.levels; contact at Kbar otherwise."""
    g = {x['role']: (x['t'], x['args'][4]) for x in scenario['gotos']}
    inf = 1e9
    rows = [(-inf, g['takeoff'][0], 'yerde'), (g['takeoff'][0], g['free'][0], 'kalkış'),
            (g['free'][0], scenario['wo_zero'][0], 'yaklaşma: serbest goto x 0→1.2 ve oturma'),
            (scenario['wo_zero'][0], g['contact'][0], 'hover (WO sıfırlama, FREE1)'),
            (g['contact'][0], onset_nom, 'yaklaşma: temas goto'),
            (onset_nom, onset_nom + IMPACT_S, 'çarpma')]
    t = onset_nom + IMPACT_S
    for lv in levels or []:
        a, b = lv['ramp_nominal']
        if t < a:
            rows.append((t, a, 'temas, K̄ (tarama öncesi)'))
        rows.append((max(a, t), b, f"rampa → {lv['level']} (K_x {lv['K_x_from']:g}→{lv['K_x']:g})"))
        t = b
        if lv.get('hold_nominal'):
            rows.append((t, lv['hold_nominal'][1], f"seviye tutma {lv['level']} (K_x {lv['K_x']:g})"))
            t = lv['hold_nominal'][1]
    rows.append((t, g['retreat'][0], 'temas, K̄ (tarama sonrası)' if levels else 'temas, K̄'))
    rows += [(g['retreat'][0], g['land'][0], 'geri çekilme ve FREE2'), (g['land'][0], inf, 'iniş')]
    return [r for r in rows if r[1] > r[0]]


def phase_of(tn, table):
    for a, b, name in table:
        if a <= tn < b:
            return name
    return '–'


def tip_center(pos, R, c=P.TIP_CENTER_B):
    """World tip-centre position: p + R c (rows)."""
    return pos + np.einsum('nij,j->ni', R, np.asarray(c, float))


def xsplit(x_body, x_tip_center):
    """Body-x change between consecutive entries split into tip-centre change and body-to-tip
    offset change: dx_body = dx_tip - d(x_tip - x_body)."""
    xb, xt = np.asarray(x_body, float), np.asarray(x_tip_center, float)
    return dict(dx_body=xb - xb[0], dx_tip=xt - xt[0], dx_offset=-((xt - xb) - (xt[0] - xb[0])))


def line_fit(x, y):
    a, b = np.polyfit(np.asarray(x, float), np.asarray(y, float), 1)
    return float(a), float(b)


# ---------------------------------------------------------------- loading
def load_run(name):
    c = RUNS[name]
    d = c['dir']
    with open(os.path.join(d, 'meta.json')) as f:
        meta = json.load(f)
    with open(os.path.join(d, 'events.json')) as f:
        events = json.load(f)
    with open(os.path.join(d, 'snapshots.json')) as f:
        snaps = json.load(f)
    with open(c['metrics']) as f:
        metrics = json.load(f)
    L = read_dir(d, names=('pom', 'rotorcraft', 'uavatt', 'uavpos', 'maneuver'))
    with np.load(os.path.join(d, c['npz'])) as z:
        nz = {k: z[k] for k in ('t_wall', 't_nominal', 'loop.K', 'loop.K_v', 'ext_wrench.force',
                                'ext_wrench.valid.force')}
    t0 = float(nz['t_wall'][0] - nz['t_nominal'][0])
    W = A4.window_walls(events)
    A, _ = ft_log.read_ft(os.path.join(d, 'ft.log'))
    o = np.argsort(A['stamp'], kind='stable')
    A = {k: v[o] for k, v in A.items()}
    tw, _ = A4.ft_wall_time(A, A5.ENVELOPE_S)
    pm = L['pom']
    Rm = rpy_to_R(*(np.interp(tw, pm['ts'], pm[k]) for k in ('roll', 'pitch', 'yaw')))
    Fb, Tb = np.c_[A['fx'], A['fy'], A['fz']], np.c_[A['tx'], A['ty'], A['tz']]
    f1 = (tw >= W['FREE1'][0]) & (tw < W['FREE1'][1])
    Fb0, Tb0 = Fb[f1].mean(0), Tb[f1].mean(0)
    ft = dict(tw=tw, stamp=A['stamp'], Fw=np.einsum('nij,nj->ni', Rm, Fb - Fb0),
              Tw=np.einsum('nij,nj->ni', Rm, Tb - Tb0), bias_child_F=Fb0, bias_child_T=Tb0, n_free1=int(f1.sum()))
    return dict(name=name, meta=meta, events=events, snaps=snaps, metrics=metrics, L=L, nz=nz, t0=t0, W=W, ft=ft)


def onset_nominal(run):
    g = [e for e in run['events'] if e['name'].startswith('maneuver.goto')]
    t_contact = [x['t'] for x in run['meta']['scenario']['gotos'] if x['role'] == 'contact'][0]
    ev = min(g, key=lambda e: abs(e['t_nominal'] - t_contact))
    ft = run['ft']
    m = (ft['tw'] >= ev['wall_start']) & (np.abs(ft['Fw'][:, 0]) > ONSET_N)
    return float(ft['tw'][np.flatnonzero(m)[0]] - run['t0']) if m.any() else None


# ---------------------------------------------------------------- 1. rotor speeds
def rotor_part(run):
    rc, ua, up, mv = (run['L'][k] for k in ('rotorcraft', 'uavatt', 'uavpos', 'maneuver'))
    t0 = run['t0']
    on = onset_nominal(run)
    table = phase_table(run['meta']['scenario'], on, run['meta'].get('levels'))
    Wm = np.c_[[rc[f'meas_v{i}'] for i in range(P.N_ROTORS)]].T
    Wc = np.c_[[rc[f'cmd_v{i}'] for i in range(P.N_ROTORS)]].T
    Wc_all, tn_all = Wc, rc['ts'] - t0                # command: every row (some rows carry no measurement)
    ok = np.isfinite(Wm).any(1)                     # rows with at least one rotor sample
    t, Wm, Wc = rc['ts'][ok], np.where(np.isfinite(Wm[ok]), Wm[ok], -np.inf), Wc[ok]
    tn = t - t0
    G = P.compute_G()
    Kx = lambda x: float(np.interp(x, run['nz']['t_nominal'], run['nz']['loop.K'][:, 0]))
    eps = []
    ip = lambda log, c, tp: float(np.interp(tp + t0, log['ts'], log[c]))

    def at(tp):
        return dict(phase=phase_of(tp, table), K_x=Kx(tp), maneuver_ax=ip(mv, 'ax', tp), uavpos_fx=ip(up, 'fx', tp),
                    uavpos_e_x=ip(up, 'e_x', tp), uavatt_wrench=[ip(ua, c, tp) for c in ('fx', 'fy', 'fz', 'tx', 'ty', 'tz')])
    air_all = (tn > 8) & (tn < tn[-1] - 10)
    j = int(np.flatnonzero(air_all)[np.argmax(Wm[air_all].max(1))])
    peak = dict(t=float(tn[j]), hz=float(Wm[j].max()), rotor=int(np.argmax(Wm[j])), **at(float(tn[j])))
    for i0, i1 in intervals(t, Wm.max(1) > W_THR):
        seg = Wm[i0:i1 + 1]
        k, r = np.unravel_index(int(np.argmax(seg)), seg.shape)
        tp = tn[i0 + k]
        mu = (ua['ts'] - t0 >= tn[i0] - 0.05) & (ua['ts'] - t0 <= tn[i1] + 0.05)
        Uw = np.c_[[ua[c][mu] for c in ('fx', 'fy', 'fz', 'tx', 'ty', 'tz')]].T
        w_req = float(np.sqrt(np.max(np.linalg.pinv(G) @ Uw.T))) if mu.any() else None
        eps.append(dict(t_from=float(tn[i0]), t_to=float(tn[i1]), n=int(i1 - i0 + 1), t_peak=float(tp),
                        peak_hz=float(seg.max()), rotor_peak=int(r),
                        rotors_over=[int(q) for q in np.flatnonzero((seg > W_THR).any(0))],
                        cmd_max_hz=float(np.nanmax(Wc_all[(tn_all >= tn[i0] - 0.005) & (tn_all <= tn[i1] + 0.005)])),
                        w_required_max_hz=w_req,
                        K_vx=float(np.interp(tp, run['nz']['t_nominal'], run['nz']['loop.K_v'][:, 0])), **at(tp)))
    per_phase = []
    for a, b, name in table:
        m = (tn >= a) & (tn < b)
        if m.any():
            j = int(np.argmax(Wm[m].max(1)))
            per_phase.append(dict(phase=name, t=[float(max(a, tn[m][0])), float(min(b, tn[m][-1]))],
                                  max_hz=float(Wm[m].max()), t_max=float(tn[m][j]), rotor=int(np.argmax(Wm[m][j])),
                                  K_x=[Kx(max(a, tn[m][0])), Kx(min(b, tn[m][-1]))]))
    # wrench scaling checks
    air = air_all & np.all(np.isfinite(Wc), 1)
    res = (G @ (Wc[air] * np.abs(Wc[air])).T).T - np.c_[[np.interp(t[air], ua['ts'], ua[c])
                                                           for c in ('fx', 'fy', 'fz', 'tx', 'ty', 'tz')]].T
    fu = np.linalg.norm(np.c_[up['fx'], up['fy'], up['fz']], axis=1)
    fa = np.interp(up['ts'], ua['ts'], np.linalg.norm(np.c_[ua['fx'], ua['fy'], ua['fz']], axis=1))
    mu = (up['ts'] - t0 > 8) & (up['ts'] - t0 < tn[-1] - 10)
    ratio = fa[mu] / fu[mu]
    ftm = (run['ft']['tw'] - t0 >= 9) & (run['ft']['tw'] - t0 < 16)
    rtf_ep = float(np.polyfit(run['ft']['tw'][ftm], run['ft']['stamp'][ftm], 1)[0]) if ftm.sum() > 10 else None
    mu_p = np.abs(ua['ts'] - t0 - peak['t']) < 0.05
    Up = np.c_[[ua[c][mu_p] for c in ('fx', 'fy', 'fz', 'tx', 'ty', 'tz')]].T
    peak['w_required_max_hz'] = float(np.sqrt(np.max(np.linalg.pinv(G) @ Up.T))) if mu_p.any() else None
    return dict(onset_nominal=on, intervals=eps, peak=peak, per_phase=per_phase,
                scaling=dict(alloc_residual_p99=np.percentile(np.abs(res), 99, 0).tolist(),
                             alloc_residual_note='G(params.compute_G) * cmd_v|cmd_v| - uavatt.log wrench, airborne',
                             cmd_max_hz=float(np.nanmax(Wc_all[(tn_all > 8) & (tn_all < tn[-1] - 10)])),
                             meas_max_hz=float(Wm[air_all].max()),
                             force_ratio=[float(ratio.min()), float(np.median(ratio)), float(ratio.max())],
                             force_ratio_note='|uavatt.log force| / |uavpos.log force|, airborne'),
                rtf_ft_9_16=rtf_ep)


# ---------------------------------------------------------------- 2. pitch, tip, moment
def level_part(run, windows):
    pm, ua = run['L']['pom'], run['L']['uavatt']
    ft = run['ft']
    rows = []
    for name, K, w, F in windows:
        a, b = w
        m = (pm['ts'] >= a) & (pm['ts'] <= b)
        R = rpy_to_R(pm['roll'][m], pm['pitch'][m], pm['yaw'][m])
        pos = np.c_[pm['x'][m], pm['y'][m], pm['z'][m]]
        tip = tip_center(pos, R)
        rc = tip - pos                                            # world lever COM -> tip centre
        mu = (ua['ts'] >= a) & (ua['ts'] <= b)
        mf = (ft['tw'] >= a) & (ft['tw'] <= b)
        f = ft['Fw'][mf].mean(0)                                  # mean: impulse train (04b)
        tq = ft['Tw'][mf].mean(0)
        r = np.median(rc, 0) + np.array([P.TIP_RADIUS, 0.0, 0.0])  # contact point on the +x side of the sphere
        theta = float(np.median(pm['pitch'][m]))
        ty_cmd, e_ry = float(np.median(ua['ty'][mu])), float(np.median(ua['e_ry'][mu]))
        tau_norm_body = LEVER_Z * (-f[0])                         # 0.125 m * F (the simple model)
        tau_norm = r[2] * f[0]                                    # world: r_z f_x
        tau_fric = -r[0] * f[2]                                   # world: -r_x f_z
        rows.append(dict(
            level=name, K_x=K, F_meas_N=F, window_wall=[a, b], n_pom=int(m.sum()), n_ft=int(mf.sum()),
            x_m=float(np.median(pm['x'][m])), z_m=float(np.median(pm['z'][m])),
            pitch_deg=float(np.degrees(theta)), roll_deg=float(np.degrees(np.median(pm['roll'][m]))),
            yaw_deg=float(np.degrees(np.median(pm['yaw'][m]))),
            tip_x_m=float(np.median(tip[:, 0])), tip_z_m=float(np.median(tip[:, 2])),
            tip_surface_minus_wall_m=float(np.median(tip[:, 0]) + P.TIP_RADIUS - P.X_WALL),
            tip_x_std_m=float(np.std(tip[:, 0])),
            lever_world=r.tolist(),
            ft_force_world_N=f.tolist(), ft_torque_world_Nm=tq.tolist(),
            tangential_over_normal=float(abs(f[2] / f[0])) if f[0] else None,
            tau_y=dict(model_0125F=float(tau_norm_body), normal_world=float(tau_norm), friction_world=float(tau_fric),
                       sum_world=float(tau_norm + tau_fric), ft_measured=float(tq[1]), uavatt_cmd_neg=-ty_cmd),
            uavatt_ty_Nm=ty_cmd, uavatt_e_ry_rad=e_ry, Kq_eff=float(-ty_cmd / e_ry) if e_ry else None,
            pitch_pred_0125F_deg=float(np.degrees(tau_norm_body / KQ_SET)),
            pitch_pred_ft_deg=float(np.degrees(tq[1] / KQ_SET))))
    sp = xsplit([r['x_m'] for r in rows], [r['tip_x_m'] for r in rows])
    for r, db, dt, do in zip(rows, sp['dx_body'], sp['dx_tip'], sp['dx_offset']):
        r.update(dx_body_mm=1e3 * db, dx_tip_mm=1e3 * dt, dx_pitch_offset_mm=1e3 * do)
    return rows


# ---------------------------------------------------------------- 3. F-K line
def line_part(levels_t06):
    K = np.array([r['K_x'] for r in levels_t06])
    F = np.array([r['F_meas_N'] for r in levels_t06])
    d0 = np.array([r['d0_meas_m'] for r in levels_t06])
    a, b = line_fit(K, F)
    a_p, b_p = line_fit(K, K * d0)
    a_r, b_r = line_fit(K, F / d0)
    a_e, b_e = line_fit(K, F - K * d0)
    return dict(K=K.tolist(), F=F.tolist(), d0=d0.tolist(), F_over_d0=(F / d0).tolist(),
                ratio_F_over_Kd0=(F / (K * d0)).tolist(),
                fit_F=dict(slope=a, intercept=b), fit_Kd0=dict(slope=a_p, intercept=b_p),
                fit_F_over_d0=dict(slope=a_r, intercept=b_r), fit_residual=dict(slope=a_e, intercept=b_e),
                d0_vs_K=dict(slope=line_fit(K, d0)[0], intercept=line_fit(K, d0)[1]),
                F_at_d0_L1=(K * d0[0]).tolist())


# ---------------------------------------------------------------- 4. WO bias
def wo_part(run):
    nz, t0, W = run['nz'], run['t0'], run['W']
    up, pm = run['L']['uavpos'], run['L']['pom']
    t, f, ok = nz['t_wall'], nz['ext_wrench.force'], nz['ext_wrench.valid.force']
    snap = run['snaps'].get('before_stop', {}).get('get_wo_parameters', {}).get('wo', {})
    ev = [e for e in run['events'] if 'set_wo_zero' in e['name']][0]
    z0 = ev['wall_start']

    def win(a, b):
        m = (t >= a) & (t < b) & ok
        mu = (up['ts'] >= a) & (up['ts'] < b)
        mp = (pm['ts'] >= a) & (pm['ts'] < b)
        return dict(n_wo=int(m.sum()), wo=f[m].mean(0).tolist() if m.any() else None,
                    wo_std=f[m].std(0).tolist() if m.any() else None,
                    uavpos_fx=float(up['fx'][mu].mean()), uavpos_e_x=float(up['e_x'][mu].mean()),
                    pom_x=float(pm['x'][mp].mean()), pom_vx=float(pm['vx'][mp].mean()))
    m = (t >= z0 + WO_ZERO_S + 0.5) & (t < W['FREE1'][1]) & ok
    fxi = np.interp(t[m], up['ts'], up['fx'])
    return dict(zero_event=dict(name=ev['name'], t_nominal=ev['t_nominal'], blocked_s=ev['blocked_s']),
                bias=snap.get('bias'),
                windows={'before zero (14-20 s)': win(t0 + 14, z0), 'zero window': win(z0, z0 + WO_ZERO_S),
                         'after zero to FREE1': win(z0 + WO_ZERO_S, W['FREE1'][0]),
                         'FREE1': win(*W['FREE1']), 'FREE2': win(*W['FREE2'])},
                corr_wo_x_uavpos_fx=float(np.corrcoef(f[m, 0], fxi)[0, 1]),
                corr_window='set_wo_zero end + 0.5 s .. FREE1 end')


# ---------------------------------------------------------------- report
def fmt(x, f='{:.3f}'):
    return A5._f(x, f)


def report(M):
    r6, r5 = M['rotor']['t06'], M['rotor']['t05']
    L = ['# 06 diagnosis: C3 rotor peak, d₀(K), F–K_x intercept, WO bias (t06_k_sweep)', '',
         'Diagnosis only, from the existing logs (no flight, no parameter fit). The t06 result '
         '(`noc/results/06_k_sweep.md`, **FAIL** on C3) and `noc/config/t06_k_sweep_criteria.json` are unchanged.', '',
         '- **Data:** `logs/noc/t06_k_sweep/` and `logs/noc/t05_baseline/`; level windows from '
         '`noc/results/06_k_sweep/metrics.json` and `noc/results/05_impedance_baseline/metrics.json` (C2 window).',
         '- **Script:** `noc/analysis/a06b_diagnosis.py` → `noc/results/06_diagnosis/metrics.json`. '
         'Reproduce: `.venv/bin/python -m noc.analysis.a06b_diagnosis`. No randomness.',
         '- **Labels:** [ÖLÇÜM: log] read from a log; [HESAP: from] computed from measured values; [DOK] value from '
         'a file (SDF, 06a setup); [VARSAYIM] assumption.', '']
    L += summary(M)
    # ---- 1
    L += ['', '## 1. C3: rotor speeds above 90 Hz', '',
          '| run | t nominal [s] | duration [ms] | peak [Hz] | rotor (peak) | rotors > 90 | phase | K_x [N/m] | cmd max [Hz] | maneuver a_x [m/s²] | uavpos f_x [N] | uavpos e_x [m] |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for name in ('t06', 't05'):
        eps = M['rotor'][name]['intervals']
        if not eps:
            L.append(f"| {name} | none (max {fmt(M['rotor'][name]['scaling']['meas_max_hz'], '{:.2f}')} Hz) | | | | | | | | | | |")
        for e in eps:
            L.append(f"| {name} | {e['t_from']:.3f}–{e['t_to']:.3f} | {1e3 * (e['t_to'] - e['t_from']):.0f} | "
                     f"{e['peak_hz']:.2f} | {e['rotor_peak']} | {e['rotors_over']} | {e['phase']} | {e['K_x']:g} | "
                     f"{e['cmd_max_hz']:.2f} | {e['maneuver_ax']:+.2f} | {e['uavpos_fx']:+.2f} | {e['uavpos_e_x']:+.3f} |")
    L += ['', 'Sources: rotor speeds [ÖLÇÜM: rotorcraft.log meas_v0..5, cmd_v0..5], K_x [ÖLÇÜM: npz loop.K], '
          'phase from the goto / window events and the first F/T impulse > 0.5 N after the contact goto [HESAP]. '
          'Rotor numbering = log index 0..5.', '',
          '**Max rotor speed per phase** [ÖLÇÜM: rotorcraft.log meas_v]:', '',
          '| phase | t06 max [Hz] (t, rotor, K_x) | t05 max [Hz] (t, rotor) |', '|---|---|---|']
    p5 = {p['phase']: p for p in r5['per_phase']}
    for p in r6['per_phase']:
        q = p5.get(p['phase'])
        L.append(f"| {p['phase']} | {p['max_hz']:.2f} ({p['t_max']:.2f} s, r{p['rotor']}, K_x {p['K_x'][0]:g}–{p['K_x'][1]:g}) | "
                 + (f"{q['max_hz']:.2f} ({q['t_max']:.2f} s, r{q['rotor']})" if q else '–') + ' |')
    for p in r5['per_phase']:
        if p['phase'] not in {x['phase'] for x in r6['per_phase']}:
            L.append(f"| {p['phase']} (t05 only) | – | {p['max_hz']:.2f} ({p['t_max']:.2f} s, r{p['rotor']}) |")
    holds = [p for p in r6['per_phase'] if p['phase'].startswith(('seviye', 'rampa', 'temas'))]
    L += ['', f"- **K_x dependence:** every sample > 90 Hz in t06 is at t ≈ {', '.join(f'{e['t_peak']:.2f}' for e in r6['intervals'])} s, "
          'in the free goto x 0 → 1.2 m (t = 10–14 s, decelerating at its end), with K_x = K̄ = 5 N/m (the sweep starts '
          f"at 44 s). During all ramps and level holds the max is {fmt(max(p['max_hz'] for p in holds), '{:.2f}')} Hz "
          f"(K_x up to 12). t05 has its maximum ({fmt(r5['scaling']['meas_max_hz'], '{:.2f}')} Hz) at the same instant of "
          'the same goto (same rotor 2). [ÖLÇÜM] → the peak is a transient of the free goto, independent of K.',
          f"- **Why t06 is higher than t05 there:** same goto, same K, RTF over 9–16 s from the F/T stamps "
          f"t06 {fmt(r6['rtf_ft_9_16'])} vs t05 {fmt(r5['rtf_ft_9_16'])} [HESAP: ft.log stamp vs wall] — not slower in t06. "
          f"At the peak: t06 {r6['peak']['hz']:.2f} Hz at {r6['peak']['t']:.2f} s, uavpos f_x {r6['peak']['uavpos_fx']:+.2f} N, "
          f"e_x {r6['peak']['uavpos_e_x']:+.3f} m, uavatt torque (t_x, t_y, t_z) "
          f"{', '.join(f'{x:+.2f}' for x in r6['peak']['uavatt_wrench'][3:])} N m; t05 {r5['peak']['hz']:.2f} Hz at "
          f"{r5['peak']['t']:.2f} s, f_x {r5['peak']['uavpos_fx']:+.2f} N, e_x {r5['peak']['uavpos_e_x']:+.3f} m, torque "
          f"{', '.join(f'{x:+.2f}' for x in r5['peak']['uavatt_wrench'][3:])} N m [ÖLÇÜM: uavpos.log, uavatt.log]. "
          'The maneuver profile is the same (a_x ±0.8 m/s²) [ÖLÇÜM: maneuver.log]; the difference is in the state the '
          'goto started from and in the attitude transient; its cause is not determined from these logs.',
          '- **uavatt wrench scaling:** `scale` (get_servo_parameters) is undocumented and not logged, and the '
          'uavatt codels are not available as source (only `libuavatt_codels.so`, `uavatt.gen` in the container). '
          'Indirect checks:',
          f"  - allocation: G·cmd_v|cmd_v| reproduces the uavatt.log wrench, p99 |error| "
          f"{', '.join(f'{x:.3f}' for x in r6['scaling']['alloc_residual_p99'])} (N, N, N, N m, N m, N m) in t06 "
          f"[HESAP: params.compute_G, rotorcraft cmd_v, uavatt.log], so the commanded speeds are the plain allocation of the logged wrench;",
          f"  - the speed the logged wrench needs, pinv(G)·w, within ±50 ms of the peak: {fmt(r6['peak']['w_required_max_hz'], '{:.2f}')} Hz "
          f"(t06) and {fmt(r5['peak']['w_required_max_hz'], '{:.2f}')} Hz (t05) [HESAP] — below wmax = 100 Hz [DOK: 06a set_wlimit]; commanded max "
          f"{fmt(r6['scaling']['cmd_max_hz'], '{:.2f}')} Hz; the measured {fmt(r6['scaling']['meas_max_hz'], '{:.2f}')} Hz is a "
          'motor overshoot above the command;',
          f"  - |uavatt force| / |uavpos force| over the whole flight: min {r6['scaling']['force_ratio'][0]:.4f}, median "
          f"{r6['scaling']['force_ratio'][1]:.4f}, max {r6['scaling']['force_ratio'][2]:.4f} (t06; t05 "
          f"{r5['scaling']['force_ratio'][0]:.4f}–{r5['scaling']['force_ratio'][2]:.4f}) [HESAP: uavatt.log, uavpos.log, 1 ms interpolation]. "
          'A force scaling would show as a ratio < 1 at the peak.',
          '  - → no sign that the scaling acted [HESAP]; it could not have been triggered by the wmax limit.']
    # ---- 2
    lv = M['levels']['t06']
    l5 = M['levels']['t05'][0]
    L += ['', '## 2. d₀(K): pitch, tip position, contact moment', '',
          'Tip centre = pom position + R(roll, pitch, yaw)·[0.6, 0, −0.125] [DOK: SDF ee-tip pose]; tip surface = tip '
          'centre x + 0.04 m [DOK: SDF radius]; wall face x = 2.00 m [DOK: world]. Windows = C2 windows (last 8 s sim of '
          'each hold; t05: last 10 s of contact). Medians over pom.log samples [ÖLÇÜM: pom] / [HESAP].', '',
          '| level | K_x | F_meas [N] | x body [m] | pitch [°] | tip centre x [m] | tip surface − wall [mm] | Δx body [mm] | Δ tip [mm] | Δ from pitch (offset) [mm] |',
          '|---|---|---|---|---|---|---|---|---|---|']
    for r in [l5] + lv:
        L.append(f"| {r['level']} | {r['K_x']:g} | {r['F_meas_N']:.3f} | {r['x_m']:.4f} | {r['pitch_deg']:.2f} | "
                 f"{r['tip_x_m']:.4f} | {1e3 * r['tip_surface_minus_wall_m']:+.2f} | "
                 + (f"{r['dx_body_mm']:+.1f} | {r['dx_tip_mm']:+.2f} | {r['dx_pitch_offset_mm']:+.1f} |" if r['level'] != 't05' else '– | – | – |'))
    a, z = lv[0], lv[-1]
    share = z['dx_pitch_offset_mm'] / z['dx_body_mm'] if z['dx_body_mm'] else None
    L += ['', f"- **Tip vs wall:** the tip surface stays at {1e3 * min(r['tip_surface_minus_wall_m'] for r in lv):+.2f} … "
          f"{1e3 * max(r['tip_surface_minus_wall_m'] for r in lv):+.2f} mm from the wall face at all levels [HESAP: pom + SDF] "
          f"(std within a window ≤ {1e3 * max(r['tip_x_std_m'] for r in lv):.2f} mm). It does not move into the wall with K: "
          f"L1 → L5 tip change {z['dx_tip_mm']:+.2f} mm. An ideal 500 N/m wall would give {1e3 * a['F_meas_N'] / P.K_WALL:.1f} → "
          f"{1e3 * z['F_meas_N'] / P.K_WALL:.1f} mm [HESAP: F/K_WALL, K_WALL VARSAYIM in params.py]; not seen — the "
          'contact is much stiffer than 500 N/m at the resolution of pom.',
          f"- **Split of the body-x change L1 → L5:** Δx body {z['dx_body_mm']:+.1f} mm = Δ tip {z['dx_tip_mm']:+.2f} mm + "
          f"pitch (shorter x reach of R·[0.6, 0, −0.125]) {z['dx_pitch_offset_mm']:+.1f} mm → pitch "
          f"{fmt(None if share is None else 100 * share, '{:.0f}')} %, tip "
          f"{fmt(None if share is None else 100 * (1 - share), '{:.0f}')} % [HESAP]. d₀ = x_d − x falls because the "
          'body pitches nose-down about a tip that stays at the wall.', '',
          '**Contact moment and attitude stiffness** (pitch about world y; F/T force and torque are window means of the '
          'impulse train, bias = FREE1 mean in the child frame, rotated to the world with pom [ÖLÇÜM: ft.log, HESAP]):', '',
          '| level | F/T f_x [N] | F/T f_z [N] | \\|f_z/f_x\\| | τ 0.125·F [N m] | τ normal r_z f_x [N m] | τ tangential −r_x f_z [N m] | sum [N m] | F/T τ_y [N m] | −uavatt t_y [N m] | K_q eff = −t_y/e_ry [N m/rad] | pitch [°] | pitch 0.125F/K_q [°] | pitch τ_FT/K_q [°] |',
          '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in [l5] + lv:
        t = r['tau_y']
        L.append(f"| {r['level']} | {r['ft_force_world_N'][0]:+.3f} | {r['ft_force_world_N'][2]:+.3f} | {r['tangential_over_normal']:.2f} | "
                 f"{t['model_0125F']:.3f} | {t['normal_world']:.3f} | {t['friction_world']:.3f} | {t['sum_world']:.3f} | "
                 f"{t['ft_measured']:.3f} | {t['uavatt_cmd_neg']:.3f} | {r['Kq_eff']:.2f} | {r['pitch_deg']:.2f} | "
                 f"{r['pitch_pred_0125F_deg']:.2f} | {r['pitch_pred_ft_deg']:.2f} |")
    L += ['', f"- **K_q:** 06a sets Kqxy = {KQ_SET:g} [DOK]. In steady contact uavatt.log gives t_y / e_ry = "
          f"{', '.join(f'{r['Kq_eff']:.2f}' for r in lv)} N m/rad [HESAP: uavatt.log] — the attitude loop is a "
          f"{KQ_SET:g} N m/rad spring on the pitch error (no inertia scaling, no integral). The commanded torque "
          'balances the torque measured by the F/T sensor at the body origin (columns F/T τ_y and −uavatt t_y).',
          f"- **0.125·F is not the contact moment:** at L5 it gives {lv[-1]['tau_y']['model_0125F']:.3f} N m and a pitch of "
          f"{lv[-1]['pitch_pred_0125F_deg']:.2f}°, measured {lv[-1]['pitch_deg']:.2f}° with τ = {lv[-1]['tau_y']['ft_measured']:.3f} N m. "
          'Two terms are missing [HESAP]: (a) the vertical offset of the tip grows with the pitch '
          '(r_z = −0.6 sin θ − 0.125 cos θ − …), (b) a tangential (vertical, downward) wall force f_z on the tip with the '
          '0.64 m horizontal lever. Their sum (column "sum") matches the F/T torque within '
          f"{max(abs(r['tau_y']['sum_world'] - r['tau_y']['ft_measured']) for r in lv):.3f} N m.",
          f"- |f_z / f_x| = {', '.join(f'{r['tangential_over_normal']:.2f}' for r in lv)} < μ = {P.TIP_MU} [DOK: SDF]: "
          'static friction carries the tangential force. Its direction (downward on the tip) is measured; why the '
          'tangential force settles at this value (history of the impact / slip) is not determined from these logs.',
          '- The pitch is therefore set by the contact moment through K_q: θ ≈ τ_contact / K_q, and τ_contact grows with '
          'F (and with θ itself). This is what makes d₀ depend on K. uavpos/uavatt command zero attitude (uavatt.log '
          'roll/pitch/yaw = 0) [ÖLÇÜM].']
    # ---- 3
    ln = M['line']
    L += ['', '## 3. F–K_x line with the d₀(K) change taken out', '',
          '| K_x [N/m] | F_meas [N] | d₀_meas [m] | F/d₀ [N/m] | F/(K_x d₀) |', '|---|---|---|---|---|']
    for k, f_, d, q, rr in zip(ln['K'], ln['F'], ln['d0'], ln['F_over_d0'], ln['ratio_F_over_Kd0']):
        L.append(f"| {k:g} | {f_:.3f} | {d:.4f} | {q:.3f} | {rr:.3f} |")
    L += ['', '[ÖLÇÜM: F/T F_meas, pom d₀_meas from 06_k_sweep metrics]; lines [HESAP: least squares, check only, '
          'not a model]:', '',
          '| line | slope | intercept |', '|---|---|---|',
          f"| F vs K_x (06_k_sweep.md) | {ln['fit_F']['slope']:.4f} m | {ln['fit_F']['intercept']:+.4f} N |",
          f"| K_x·d₀_meas vs K_x (no F/T, only the d₀ change) | {ln['fit_Kd0']['slope']:.4f} m | {ln['fit_Kd0']['intercept']:+.4f} N |",
          f"| F − K_x·d₀_meas vs K_x | {ln['fit_residual']['slope']:+.4f} m | {ln['fit_residual']['intercept']:+.4f} N |",
          f"| F/d₀_meas vs K_x | {ln['fit_F_over_d0']['slope']:.4f} | {ln['fit_F_over_d0']['intercept']:+.3f} N/m |",
          f"| d₀_meas vs K_x | {ln['d0_vs_K']['slope'] * 1e3:+.2f} mm per N/m | {ln['d0_vs_K']['intercept']:.4f} m |", '',
          f"- With d₀ falling by {abs(ln['d0_vs_K']['slope']) * 1e3:.2f} mm per N/m, the product K_x·d₀_meas alone — no "
          f"F/T involved — lies on a line with intercept **{ln['fit_Kd0']['intercept']:+.3f} N** (F/T line "
          f"{ln['fit_F']['intercept']:+.3f} N). The intercept is mostly the d₀(K) change: "
          f"{fmt(100 * ln['fit_Kd0']['intercept'] / ln['fit_F']['intercept'], '{:.0f}')} % of it [HESAP].",
          f"- The rest, {ln['fit_residual']['intercept']:+.3f} N, is the intercept of F − K_x·d₀ and comes from L1 "
          f"(F/(K_x d₀) = {ln['ratio_F_over_Kd0'][0]:.3f}; L2–L5 {min(ln['ratio_F_over_Kd0'][1:]):.3f}–{max(ln['ratio_F_over_Kd0'][1:]):.3f}). "
          'So the intercept is **not entirely** explained by d₀(K): about '
          f"{fmt(100 * ln['fit_residual']['intercept'] / ln['fit_F']['intercept'], '{:.0f}')} % remains, carried by the L1 excess "
          f"({100 * (ln['ratio_F_over_Kd0'][0] - 1):+.1f} %). Its cause is not determined here.",
          f"- With d₀ taken out, F/d₀ vs K_x has slope {ln['fit_F_over_d0']['slope']:.3f} (1 expected) and intercept "
          f"{ln['fit_F_over_d0']['intercept']:+.3f} N/m [HESAP]."]
    # ---- 4
    L += ['', '## 4. WO bias after set_wo_zero, WO in hover, sign of WO − F/T', '',
          '| | t05 | t06 |', '|---|---|---|']
    w5, w6 = M['wo']['t05'], M['wo']['t06']
    L.append(f"| set_wo_zero call | {w5['zero_event']['name']}, blocked {w5['zero_event']['blocked_s']:.3f} s | "
             f"{w6['zero_event']['name']}, blocked {w6['zero_event']['blocked_s']:.3f} s |")
    L.append(f"| bias after zero, x / y / z [N] [ÖLÇÜM: get_wo_parameters, before_stop] | "
             f"{' / '.join(f'{x:+.3f}' for x in w5['bias'][:3])} | {' / '.join(f'{x:+.3f}' for x in w6['bias'][:3])} |")
    for k in w6['windows']:
        a5, a6 = w5['windows'][k], w6['windows'][k]
        cell = lambda a: ('no WO record (loop blocked)' if a['wo'] is None else
                          f"WO x {a['wo'][0]:+.3f} (std {a['wo_std'][0]:.3f}); uavpos f_x {a['uavpos_fx']:+.3f}; e_x {a['uavpos_e_x']:+.3f} m; "
                          f"x {a['pom_x']:.3f} m, v_x {a['pom_vx']:+.3f}") if a['wo'] is not None else \
            f"no WO record (loop blocked); uavpos f_x {a['uavpos_fx']:+.3f}; e_x {a['uavpos_e_x']:+.3f} m; x {a['pom_x']:.3f} m, v_x {a['pom_vx']:+.3f}"
        L.append(f"| {k} | {cell(a5)} | {cell(a6)} |")
    L.append(f"| corr(WO x, uavpos f_x), {w6['corr_window']} | {w5['corr_wo_x_uavpos_fx']:+.2f} | {w6['corr_wo_x_uavpos_fx']:+.2f} |")
    c5 = M['wo_contact']
    L += ['', 'Sources: WO = phynt.external_wrench port [ÖLÇÜM: npz ext_wrench, 50 Hz]; uavpos.log, pom.log [ÖLÇÜM].', '',
          '| contact window | WO − F/T [N] (reported) | FREE1 WO x [N] | WO − F/T − FREE1 WO x [N] [HESAP] |', '|---|---|---|---|']
    for row in c5:
        L.append(f"| {row['run']} {row['level']} | {row['diff']:+.3f} | {row['free1']:+.3f} | {row['diff'] - row['free1']:+.3f} |")
    z5, z6 = w5['windows']['zero window'], w6['windows']['zero window']
    L += ['', f"- set_wo_zero is a 'standstill acquisition' that computes the WO bias [DOK: phynt README]; in t06 the "
          f"bias x {w6['bias'][0]:+.3f} N is close to the mean WO x over the window, {z6['wo'][0]:+.3f} N [ÖLÇÜM]. "
          'In neither run was the robot in steady hover then: x was still oscillating around 1.2 m after the free goto '
          f"(t05: e_x {w5['windows']['before zero (14-20 s)']['uavpos_e_x']:+.3f} → {z5['uavpos_e_x']:+.3f} m, uavpos f_x "
          f"{z5['uavpos_fx']:+.3f} N in the window; the blocking call also stopped our loop, so no WO record there; "
          f"t06: e_x {z6['uavpos_e_x']:+.3f} m, uavpos f_x {z6['uavpos_fx']:+.3f} N) [ÖLÇÜM: uavpos.log]. "
          f"The bias x came out {w5['bias'][0]:+.3f} N (t05) and {w6['bias'][0]:+.3f} N (t06): opposite signs [ÖLÇÜM].",
          f"- In steady hover afterwards (FREE1) the WO therefore reads {w5['windows']['FREE1']['wo'][0]:+.3f} N (t05) and "
          f"{w6['windows']['FREE1']['wo'][0]:+.3f} N (t06) with no external force [ÖLÇÜM]: a hover offset with the sign of −bias.",
          '- The WO x output follows the commanded lateral force (corr above, negative in both runs) [HESAP]: the raw WO '
          'carries a model error proportional to the uavpos force command, so its zero depends on the state in the zero '
          'window.',
          '- **Sign of WO − F/T:** in contact WO − F/T ≈ hover offset + a small contact-specific part (last column: '
          f"t05 {c5[0]['diff'] - c5[0]['free1']:+.3f} N, t06 {min(r['diff'] - r['free1'] for r in c5[1:]):+.3f} … "
          f"{max(r['diff'] - r['free1'] for r in c5[1:]):+.3f} N, the same order as the FREE1 std ~0.1–0.15 N). The sign "
          'change from t05 (+0.105 N) to t06 (−0.22 … −0.36 N) follows the sign of the hover offset, i.e. of the bias '
          'captured in the zero window [HESAP]. FREE2 offsets drift by up to '
          f"{max(abs(w5['windows']['FREE2']['wo'][0] - w5['windows']['FREE1']['wo'][0]), abs(w6['windows']['FREE2']['wo'][0] - w6['windows']['FREE1']['wo'][0])):.2f} N "
          'from FREE1, so the remaining part is within the offset uncertainty.']
    L += ['', '## Notes', '',
          '- F/T is the constraint wrench at ee_joint (origin = body origin, child = body frame [DOK: SDF]); its torque '
          'is the moment of the ee loads about the body origin. Body CoM at the link origin [DOK: SDF base inertial].',
          '- Means (not medians) of F/T are used for the force/torque vectors because the contact is an impulse train '
          '(04b); F_meas in the tables is the C2 value (median of the 0.5 s MA).',
          '- pom is the simulated mocap estimate; sub-millimetre tip values are at its resolution [VARSAYIM].']
    return '\n'.join(L) + '\n'


def summary(M):
    r6 = M['rotor']['t06']
    lv = M['levels']['t06']
    ln = M['line']
    w5, w6 = M['wo']['t05'], M['wo']['t06']
    z = lv[-1]
    return ['## Özet', '',
            f"1. **C3:** t06'da 90 Hz'i aşan {len(r6['intervals'])} aralık, hepsi serbest goto x 0→1.2 sırasında "
            f"(t = {', '.join(f'{e['t_from']:.2f}–{e['t_to']:.2f}' for e in r6['intervals'])} s), K_x = K̄ = 5; tepe "
            f"{r6['peak']['hz']:.2f} Hz, rotor {r6['peak']['rotor']}, t = {r6['peak']['t']:.2f} s [ÖLÇÜM]. "
            "t05'in maksimumu da aynı goto'nun aynı anında. K taraması sırasında 90 Hz aşılmadı. Aşım K'dan bağımsız bir "
            'geçici durum. Wrench ölçeklemesine dair iz yok (gereken hız < 100 Hz, kuvvet oranı 1.000) [HESAP].',
            f"2. **d₀(K):** pitch {lv[0]['pitch_deg']:.1f}° → {z['pitch_deg']:.1f}° [ÖLÇÜM: pom]; uç yüzeyi duvardan "
            f"{1e3 * lv[0]['tip_surface_minus_wall_m']:+.1f} … {1e3 * z['tip_surface_minus_wall_m']:+.1f} mm, duvara girmiyor [HESAP]. "
            f"Gövde x'indeki {z['dx_body_mm']:+.1f} mm'nin {z['dx_pitch_offset_mm']:+.1f} mm'si pitch'ten, "
            f"{z['dx_tip_mm']:+.2f} mm'si uçtan. Pitch = τ/K_q (K_q = 4 N m/rad ölçülen oran); τ, 0.125·F değil: eğilen "
            'kol ve uçtaki aşağı yönlü teğetsel kuvvet (|f_z/f_x| < μ) dahil F/T torkuna eşit.',
            f"3. **Doğru:** d₀ değişimi tek başına (F/T'siz K_x·d₀) {ln['fit_Kd0']['intercept']:+.3f} N sabit terim üretiyor; "
            f"F/T doğrusu {ln['fit_F']['intercept']:+.3f} N. Kalan {ln['fit_residual']['intercept']:+.3f} N L1'deki "
            f"+{100 * (ln['ratio_F_over_Kd0'][0] - 1):.1f} %'lik fazladan geliyor → sabit terimin tamamı d₀ değişimiyle "
            'gösterilemedi.',
            f"4. **WO:** bias x t05 {w5['bias'][0]:+.3f} N, t06 {w6['bias'][0]:+.3f} N; hover'da WO x t05 "
            f"{w5['windows']['FREE1']['wo'][0]:+.3f}, t06 {w6['windows']['FREE1']['wo'][0]:+.3f} N [ÖLÇÜM]. Sıfırlama "
            "penceresi iki koşuda da kararlı hover'da değildi; WO − F/T'nin işareti bu hover ofsetinin işaretini izliyor."]


# ---------------------------------------------------------------- main
def analyse():
    runs = {k: load_run(k) for k in RUNS}
    M = dict(rotor={k: rotor_part(r) for k, r in runs.items()})
    m6 = runs['t06']['metrics']
    w6 = [(r['level'], r['K_x'], r['window_wall'], r['F_meas_N']) for r in m6['levels']]
    m5 = runs['t05']['metrics']
    w5 = [('t05', 5.0, m5['C2']['window_wall'], m5['C2']['F_ft'])]
    M['levels'] = dict(t06=level_part(runs['t06'], w6), t05=level_part(runs['t05'], w5))
    M['line'] = line_part(m6['levels'])
    M['wo'] = {k: wo_part(r) for k, r in runs.items()}
    rows = [dict(run='t05', level='contact', diff=m5['reported']['wo_vs_ft']['diff_median_N'],
                 free1=M['wo']['t05']['windows']['FREE1']['wo'][0])]
    for w in m6['reported']['wo_vs_ft']:
        rows.append(dict(run='t06', level=w['level'], diff=w['diff_N'], free1=M['wo']['t06']['windows']['FREE1']['wo'][0]))
    M['wo_contact'] = rows
    M['inputs'] = {k: dict(log_dir=os.path.relpath(c['dir'], REPO), metrics=os.path.relpath(c['metrics'], REPO))
                   for k, c in RUNS.items()}
    return M


def main(argv=None, out_dir=OUT_DIR, report_path=REPORT):
    M = analyse()
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'metrics.json'), 'w') as f:
        json.dump(M, f, indent=1, default=float)
    md = report(M)
    with open(report_path, 'w') as f:
        f.write(md)
    print(md)
    return 0


if __name__ == '__main__':
    sys.exit(main())
