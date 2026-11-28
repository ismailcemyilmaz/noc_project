"""07a: formulation A offline (acados, no Gazebo). Config: noc/config/07a_form_a_offline.json.

Writes noc/results/07a_form_a_offline/{metrics.json, preview.png} and noc/results/07a_form_a_offline.md.
Run: .venv/bin/python -m noc.opt.run_07a
Every number in the report is a computation on the offline model or on logged t06 values ([HESAP]);
nothing here is a measurement of the robot.
"""

import argparse
import dataclasses
import json
import os
import platform
import subprocess

import numpy as np

from noc.common import acados_env
from noc.common import params as P
from noc.common import setup_06a
from noc.opt import condensed_a as C
from noc.opt import form_a as A
from noc.opt import preview_a as PV
from noc.opt import xi_assumption as XA

REPO = setup_06a.REPO
CONFIG = os.path.join(REPO, 'noc', 'config', '07a_form_a_offline.json')
OUT = os.path.join(REPO, 'noc', 'results', '07a_form_a_offline')
REPORT = os.path.join(REPO, 'noc', 'results', '07a_form_a_offline.md')
BUILD = os.path.join(REPO, 'build', 'form_a_07a')


def load_config(path=CONFIG):
    with open(path) as f:
        return json.load(f)


def make_cfg(c, **kw):
    d = dict(c['form_a'])
    d.update(kw)
    return A.FormAConfig(**d)


def stats(x):
    x = np.asarray(x, float)
    return dict(n=int(x.size), median=float(np.median(x)), p95=float(np.percentile(x, 95)),
                max=float(x.max()), min=float(x.min()))


def git_rev():
    try:
        return subprocess.run(['git', '-C', REPO, 'rev-parse', 'HEAD'], capture_output=True, text=True,
                              check=True).stdout.strip()
    except Exception:
        return None


def random_instances(cfg, n, seed):
    rng = np.random.default_rng(seed)
    out = []
    for _ in range(n):
        xi = rng.uniform(0.15, 0.20)
        K0 = rng.uniform(cfg.K_min + 0.2, min(25.0, cfg.r_xy / xi - 0.2))
        T0 = rng.choice([rng.uniform(cfg.T_min + 1e-4, cfg.T_min + 5e-3), rng.uniform(0.05, 0.3)])
        steps = rng.normal(0.0, 0.25, cfg.N + 1).cumsum()
        F_ref = np.clip(xi * K0 + rng.uniform(-1.5, 1.5) + steps, 0.2, 6.0)
        out.append(dict(K0=float(K0), T0=float(T0), xi=float(xi), F_ref=F_ref))
    return out


def fixed_active_instances(cfg):
    """Hand-made cases with a known active set (lateral, tank, K_min + ramp)."""
    N = cfg.N
    return [dict(K0=27.0, T0=0.2, xi=0.18, F_ref=np.full(N + 1, 6.0), case='lateral + ramp'),
            dict(K0=6.0, T0=cfg.T_min + 0.002, xi=0.18, F_ref=np.full(N + 1, 1.8), case='tank'),
            dict(K0=4.3, T0=0.2, xi=0.18, F_ref=np.full(N + 1, 0.3), case='K_min + ramp')]


def solver_check(solvers, cfg, inst, tol_u):
    rows = []
    h, q = solvers['hpipm'], solvers['qpoases']
    for j, s in enumerate(inst):
        xi = np.full(cfg.N + 1, s['xi'])
        rh = h.solve(s['K0'], s['T0'], xi, s['F_ref'])
        rq = q.solve(s['K0'], s['T0'], xi, s['F_ref'])
        kh = C.kkt_certificate(cfg, rh['u'], s['K0'], s['T0'], xi, s['F_ref'])
        rows.append(dict(i=j, case=s.get('case', 'random'), status_hpipm=rh['status'], status_qpoases=rq['status'],
                         max_abs_du=float(np.max(np.abs(rh['u'] - rq['u']))), n_active=kh['n_active'],
                         active=kh['active'], kkt_stationarity_hpipm=kh['max_stationarity'],
                         kkt_violation_hpipm=kh['max_violation']))
    return dict(rows=rows, max_abs_du=max(r['max_abs_du'] for r in rows),
                all_status_0=all(r['status_hpipm'] == 0 and r['status_qpoases'] == 0 for r in rows),
                n_with_active=sum(r['n_active'] > 0 for r in rows),
                active_kinds=sorted({a for r in rows for a in r['active']}),
                passed=bool(max(r['max_abs_du'] for r in rows) <= tol_u))


def model_checks(cfg, solvers):
    """The quantities the unit tests (noc/tests/test_form_a.py) check, recomputed for the report."""
    out = {}
    xi = np.full(cfg.N + 1, 0.18)
    Fr = np.linspace(1.0, 1.8, cfg.N + 1)
    H, g = C.cost_matrices(cfg, 5.556, xi, Fr)
    ev = np.linalg.eigvalsh(H)
    out['H'] = dict(max_asym=float(np.max(np.abs(H - H.T))), eig_min=float(ev.min()), eig_max=float(ev.max()),
                    cond=float(ev.max() / ev.min()))
    # unconstrained: wide bounds
    wide = dataclasses.replace(cfg, K_min=0.0, rate=1e3, T_min=-1e3, r_xy=1e3)
    m = A.FormA(wide, build_root=os.path.join(BUILD, 'wide'))
    r = m.solve(5.556, 1.0, xi, Fr)
    H2, g2 = C.cost_matrices(wide, 5.556, xi, Fr)
    u = C.unconstrained(H2, g2)
    out['unconstrained'] = dict(max_abs_du=float(np.max(np.abs(r['u'] - u))), status=r['status'],
                                n_active=C.kkt_certificate(wide, r['u'], 5.556, 1.0, xi, Fr)['n_active'])
    # N = 1
    c1 = dataclasses.replace(cfg, N=1)
    m1 = A.FormA(c1, build_root=os.path.join(BUILD, 'n1'))
    rows = []
    for K0, T0, x, F in ((5.556, 0.2, 0.18, 1.8), (5.556, 0.2, 0.18, 1.0), (4.05, 0.2, 0.18, 0.3),
                         (27.5, 0.2, 0.18, 6.0), (5.556, 0.0105, 0.18, 1.8), (7.0, 0.2, 0.17, 1.19)):
        rr = m1.solve(K0, T0, [x, x], [F, F])
        Ks, h, gK, lo, hi = C.clip_N1(c1, K0, T0, x, F)
        rows.append(dict(K0=K0, T0=T0, xi=x, F_ref=F, K_acados=float(rr['K'][1]), K_clip=Ks, lo=lo, hi=hi,
                         unclipped=-gK / h, diff=float(abs(rr['K'][1] - Ks))))
    out['N1'] = dict(rows=rows, max_diff=max(r['diff'] for r in rows))
    return out


def steady_K(cfg, xi, F):
    """MPC steady state at constant F_ref (u = 0): K* = (q xi F + R K_ref) / (q xi^2 + R)."""
    return (cfg.q * xi * F + cfg.R * cfg.K_ref) / (cfg.q * xi ** 2 + cfg.R)


def timing(solvers, cfg, c):
    pc = c['preview']
    xi = pc['xi_m']
    K0 = steady_K(cfg, xi, pc['F0_N'])
    t = 1.5     # inside the preview window: rate bound active over part of the horizon
    Fr = PV.step_ref(t + np.arange(cfg.N + 1) * cfg.dt, pc['t_step_s'], pc['F0_N'], pc['F1_N'])
    out = {}
    for name, s in solvers.items():
        tt, ww, it = [], [], []
        s.solve(K0, pc['T0_J'], np.full(cfg.N + 1, xi), Fr)     # warm-up
        for _ in range(int(c['timing']['repeats'])):
            r = s.solve(K0, pc['T0_J'], np.full(cfg.N + 1, xi), Fr)
            tt.append(r['time_tot_s']); ww.append(r['wall_s']); it.append(r['qp_iter'])
        out[name] = dict(time_tot_s=stats(tt), wall_s=stats(ww), qp_iter=stats(it), qp_solver=s.cfg.qp_solver,
                         control_period_s=c['timing']['control_period_s'],
                         p95_wall_over_period=float(np.percentile(ww, 95) / c['timing']['control_period_s']))
    return out


def plot(sim_p, sim_n, pc, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(2, 1, figsize=(8, 6), sharex=True)
    ax[0].step(sim_p['t'], sim_p['F_ref'], where='post', color='k', lw=1, label='F_ref')
    ax[0].plot(sim_p['t'], sim_p['F'], label=f"önizlemeli (RMSE {sim_p['rmse']:.3f} N)")
    ax[0].plot(sim_n['t'], sim_n['F'], '--', label=f"önizlemesiz (RMSE {sim_n['rmse']:.3f} N)")
    ax[0].set_ylabel('F = ξ K [N]')
    ax[0].legend(loc='lower right')
    ax[1].plot(sim_p['t'], sim_p['K'], label='önizlemeli')
    ax[1].plot(sim_n['t'], sim_n['K'], '--', label='önizlemesiz')
    ax[1].axhline(sim_p['K'][-1], color='gray', lw=0.8, ls=':')
    ax[1].set_ylabel('K [N/m]')
    ax[1].set_xlabel('t [s]')
    for a in ax:
        a.axvline(pc['t_step_s'], color='gray', lw=0.8)
        a.grid(alpha=0.3)
    ax[1].legend(loc='lower right')
    fig.suptitle(f"Formülasyon A, çevrimdışı: ξ = {pc['xi_m']} m sabit, F_ref {pc['F0_N']} → {pc['F1_N']} N, "
                 f"t = {pc['t_step_s']} s [HESAP]", fontsize=10)
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def run(config=CONFIG, out=OUT, report=REPORT):
    c = load_config(config)
    env = acados_env.require()
    cfg = make_cfg(c)
    os.makedirs(out, exist_ok=True)
    solvers = dict(hpipm=A.FormA(cfg, build_root=BUILD),
                   qpoases=A.FormA(dataclasses.replace(cfg, qp_solver='FULL_CONDENSING_QPOASES'), build_root=BUILD))
    pc = c['preview']
    xi, K0 = pc['xi_m'], steady_K(cfg, pc['xi_m'], pc['F0_N'])
    fref = lambda t: PV.step_ref(t, pc['t_step_s'], pc['F0_N'], pc['F1_N'])
    sim_p = PV.simulate(solvers['hpipm'], fref, pc['t_end_s'], K0, pc['T0_J'], xi, preview=True)
    sim_n = PV.simulate(solvers['hpipm'], fref, pc['t_end_s'], K0, pc['T0_J'], xi, preview=False)
    K_target = steady_K(cfg, xi, pc['F1_N'])
    ramp = PV.ramp_steps(K0, K_target, cfg.du_max)
    ramp.update(time_s=ramp['steps'] * cfg.dt, K_from=K0, K_to=K_target, horizon_s=cfg.N * cfg.dt)

    def summary(s):
        t, K = s['t'], s['K']
        pre = t < pc['t_step_s']
        post = t >= pc['t_step_s']
        reach = np.where(post & (np.abs(s['F'] - pc['F1_N']) <= 0.01))[0]
        return dict(rmse_N=s['rmse'], rmse_before_step_N=float(np.sqrt(np.mean(s['e'][pre] ** 2))),
                    rmse_after_step_N=float(np.sqrt(np.mean(s['e'][post] ** 2))),
                    first_K_change_s=PV.first_change_time(t, K), K_at_step=float(K[np.argmin(np.abs(t - pc['t_step_s']))]),
                    K_end=float(K[-1]), F_end=float(s['F'][-1]), max_abs_u=float(np.max(np.abs(s['u']))),
                    n_steps_at_rate_bound=int(np.sum(np.abs(s['u']) >= cfg.du_max - 1e-9)),
                    t_within_10mN_of_F1_s=None if reach.size == 0 else float(t[reach[0]]),
                    T_min_reached=float(s['T'].min()), all_status_0=bool(np.all(s['status'] == 0)),
                    solve_time_tot_s=stats(s['solve_time_s']), solve_wall_s=stats(s['solve_wall_s']))

    # offset-free on a plant with a force bias (e.g. WO hover offset): steady error without / with b
    bias = pc['bias_case_N']
    of = A.FormA(dataclasses.replace(cfg, offset_free=True), build_root=BUILD)
    sb_n = PV.simulate(solvers['hpipm'], fref, pc['t_end_s'], K0, pc['T0_J'], xi, preview=True, bias=bias)
    sb_o = PV.simulate(of, fref, pc['t_end_s'], K0, pc['T0_J'], xi, preview=True, bias=bias)
    last = lambda s: float(np.mean(s['e'][s['t'] >= pc['t_end_s'] - 1.0]))

    res = dict(
        experiment=c['experiment'], git_rev=git_rev(), config_file=os.path.relpath(config, REPO), config=c,
        seed=c['seed'], environment=dict(env, python=platform.python_version(), platform=platform.platform()),
        form_a=dataclasses.asdict(cfg), du_max=cfg.du_max,
        K_bounds=dict(K_min=cfg.K_min, K_max_box=cfg.K_max, K_max_lateral_at_xi=cfg.r_xy / xi,
                      validated_range_t06=[4.0, 12.0]),
        model_checks=model_checks(cfg, solvers),
        solver_check=solver_check(solvers, cfg, fixed_active_instances(cfg) +
                                  random_instances(cfg, c['solver_check']['n_random'], c['seed']), c['solver_check']['tol_u']),
        preview=dict(scenario=pc, K0=K0, K_target=K_target, ramp=ramp, with_preview=summary(sim_p),
                     without_preview=summary(sim_n)),
        offset_free=dict(bias_N=bias, f_source=of.cfg.f_source,
                         mean_error_last_1s_without_N=last(sb_n), mean_error_last_1s_with_N=last(sb_o),
                         note='plant F = xi K + bias; F_meas = plant force (stands for the WO); b = F_meas - xi_0 K_0'),
        xi_assumption=XA.analyse(),
        timing=timing(solvers, cfg, c))
    with open(os.path.join(out, 'metrics.json'), 'w') as f:
        json.dump(res, f, indent=1, default=float)
    plot(sim_p, sim_n, pc, os.path.join(out, 'preview.png'))
    np.savez(os.path.join(out, 'preview_sims.npz'),
             **{f'{k}.{n}': v for k, s in (('preview', sim_p), ('no_preview', sim_n)) for n, v in s.items()
                if isinstance(v, np.ndarray)})
    if report:
        write_report(res, report)
    return res


# ---------------------------------------------------------------- report
def _f(x, fmt='{:.3f}'):
    return '–' if x is None else fmt.format(x)


def write_report(R, path):
    c = R['form_a']
    pv, wp, np_ = R['preview'], R['preview']['with_preview'], R['preview']['without_preview']
    mc, sc, xa, tm, of = R['model_checks'], R['solver_check'], R['xi_assumption'], R['timing'], R['offset_free']
    rp = pv['ramp']
    sc_pc = pv['scenario']
    L = ['# 07a: Formülasyon A (horizon\'lu doğrusal MPC), acados, çevrimdışı', '',
         'Durum: **çevrimdışı model çalışması**. Gazebo ve uçuş yok. Buradaki her sayı modelden veya t06 loglarından '
         'türetilmiş bir **[HESAP]** değeridir; robot üzerinde ölçüm değildir. t06 değerleri `06_k_sweep/metrics.json` '
         'dosyasından alındı; orada ölçüm olarak duruyorlar ve burada **[ÖLÇÜM: t06]** etiketiyle anılıyor.', '',
         f"- **Kod:** `noc/opt/form_a.py` (acados OCP), `condensed_a.py` (numpy H, g), `preview_a.py`, `xi_assumption.py`, "
         f"`run_07a.py`. Testler: `noc/tests/test_form_a.py`.",
         f"- **Config:** `{R['config_file']}`, seed {R['seed']}. **Tekrar üretme:** `.venv/bin/python -m noc.opt.run_07a`.",
         f"- **Çıktılar:** `noc/results/07a_form_a_offline/metrics.json`, `preview.png`, `preview_sims.npz`.",
         f"- **Kod sürümü:** git `{(R['git_rev'] or '?')[:7]}` (çalıştırıldığı commit; raporla aynı commit'te bu dosyalar eklendi).",
         f"- **acados:** {R['environment'].get('acados_commit', {}).get('source_head', '?')[:10]}, "
         f"acados_template {R['environment'].get('acados_template_version')}, casadi {R['environment'].get('casadi_version')}; "
         f"Python {R['environment']['python']}.", '',
         '## Model ve varsayımlar', '',
         '| Öğe | Değer | Tür |', '|---|---|---|',
         '| Kuvvet öngörüsü | F = K_x ξ, ξ = x_d − x (gövde, pom); t06 C2 5/5 seviyede ≤ 7.3 % | model; doğrulama [ÖLÇÜM: t06] |',
         '| Durum, girdi | x = (K, T), u = ΔK; K⁺ = K + u, T⁺ = T − ½ ξ̄² u; DISCRETE | model |',
         '| Stage parametreleri | ξ̄_k, F_ref,k, b | – |',
         '| **Varsayım: ξ̄_k = ξ₀ (horizon boyunca sabit)** | ξ₀ = o adımda ölçülen ξ. Gerçekte ξ K ile düşüyor (t06: K = 4 → 12 için '
         f"{xa['levels'][0]['xi']:.4f} → {xa['levels'][-1]['xi']:.4f} m; pitch 3.3° → 8.2°). Hata aşağıda | VARSAYIM |",
         '| K_v | karar değişkeni değil: K_v = 2ζ√(m K_önceki), ζ = 0.7, m = 2.72 kg (t06 ScheduledK). Bu yüzden sönüm kutusu yok | kural |',
         '| Rijit temas, v = 0 | tank dolmaz: T_k = T₀ − ½ Σ ξ̄_i² u_i ≥ T_min | model |',
         f"| Maliyet | Σ_(k=1..N) q (ξ̄_k K_k + b − F_ref,k)² + R (K_k − K_ref)² + Σ_(k=0..N−1) S u_k²; q = {c['q']}, R = {c['R']}, S = {c['S']}, K_ref = {c['K_ref']} N/m (K̄_p) | seçim |",
         f"| Ufuk | N = {c['N']}, Δt = {c['dt']} s ({c['N'] * c['dt']:.1f} s); SQP_RTI, {c['qp_solver']} | config |",
         f"| Rampa | \\|u\\| ≤ r Δt = {c['rate']} × {c['dt']} = {R['du_max']:.3f} N/m (t06 ile aynı r) | kısıt |",
         f"| Yanal kuvvet | ξ̄_k K_k ≤ r_xy = {c['r_xy']} N (uavpos komutu; b içermez). ξ = 0.18 m'de K ≤ {R['K_bounds']['K_max_lateral_at_xi']:.2f} N/m | kısıt |",
         f"| Tank | T_k ≥ T_min = {c['T_min']} J | kısıt |",
         '| Soft seçeneği | `soft=True`: yanal kuvvet ve tank slack ile (L1 + L2 ceza `rho_l1`, `rho_l2`); varsayılan sert | seçenek |',
         '| Offset-free | `offset_free=True`: b = F_ölçülen − ξ₀ K₀, horizon boyunca sabit. Kaynak `f_source` = `wo` (varsayılan, F = −efx) veya `ft` (yalnız doğrulama) | seçenek |',
         '', '**K aralığı.** Alt sınır **K_min = 4 N/m**: t06\'da uçulup C2 ile doğrulanan en düşük seviye (L1, +7.3 %) [ÖLÇÜM: t06]. '
         'Altı denenmedi; ayrıca temas kuvveti (K ξ ≈ 0.73 N, ξ = 0.18 m) ve serbest uçuşta konum sertliği '
         '(ω_n = √(K/m) = 1.21 rad/s, K = 4) küçülür [HESAP]. Üst sınırı yanal kuvvet kısıtı verir: K ≤ r_xy/ξ '
         f"({R['K_bounds']['K_max_lateral_at_xi']:.1f} N/m, ξ = 0.18 m) [HESAP]. Kutu üst sınırı {c['K_max']} N/m yalnız sayısal, hiç aktif değil. "
         '**Uyarı:** doğrulanmış aralık 4–12 N/m; 12 N/m üstü modelin uzantısıdır.', '',
         '## Birim testleri (`noc/tests/test_form_a.py`)', '',
         '| Test | Sonuç [HESAP] | Ölçüt |', '|---|---|---|',
         f"| H simetrik, pozitif tanımlı (N = 20, ξ = 0.18) | max \\|H − Hᵀ\\| = {mc['H']['max_asym']:.1e}; λ_min = {mc['H']['eig_min']:.3f}, λ_max = {mc['H']['eig_max']:.1f} (koşul {mc['H']['cond']:.0f}) | λ_min > 0 |",
         f"| Kısıtsız: −H⁻¹g = acados | max \\|Δu\\| = {mc['unconstrained']['max_abs_du']:.1e}, aktif kısıt {mc['unconstrained']['n_active']} | ≤ 1e-6 |",
         f"| Kısıtlar aktif: FULL_CONDENSING_QPOASES = PARTIAL_CONDENSING_HPIPM (3 elle kurulmuş + {len(sc['rows']) - 3} rastgele örnek, seed {R['seed']}; {sc['n_with_active']}/{len(sc['rows'])} örnekte aktif kısıt: {', '.join(sc['active_kinds'])}) | max \\|Δu\\| = {sc['max_abs_du']:.1e}; tüm status 0: {sc['all_status_0']} | ≤ 1e-6 |",
         f"| N = 1: K* = clip(−g/h, K_lo, K_hi) ({len(mc['N1']['rows'])} durum: kırpmasız, K_min, rampa, yanal, tank) | max \\|K_acados − K_clip\\| = {mc['N1']['max_diff']:.1e} | ≤ 1e-6 |",
         '', 'Testler ayrıca KKT sertifikası (NNLS çarpanları, QP çözücüsüz), soft seçeneği (sert problem olursuz iken soft çözüyor) ve offset-free b\'yi kontrol ediyor.', '',
         '## Önizleme senaryosu', '',
         f"ξ = {sc_pc['xi_m']} m sabit; F_ref t = {sc_pc['t_step_s']} s'de {sc_pc['F0_N']} → {sc_pc['F1_N']} N; K₀ = MPC'nin F0'daki kalıcı değeri (q ξ F0 + R K_ref)/(q ξ² + R) = {pv['K0']:.3f} N/m (F0/ξ = {sc_pc['F0_N'] / sc_pc['xi_m']:.3f}), T₀ = {sc_pc['T0_J']} J; "
         f"{sc_pc['t_end_s']} s, Δt = {c['dt']} s adımlı kapalı döngü (her adım u₀ uygulanır). Önizlemeli: F_ref(t + jΔt); önizlemesiz: yalnız F_ref(t). [HESAP]", '',
         '![önizleme](07a_form_a_offline/preview.png)', '',
         '| | Önizlemeli | Önizlemesiz |', '|---|---|---|',
         f"| Kuvvet takip RMSE, 0–{sc_pc['t_end_s']} s [N] | **{wp['rmse_N']:.4f}** | **{np_['rmse_N']:.4f}** |",
         f"| RMSE basamaktan önce / sonra [N] | {wp['rmse_before_step_N']:.4f} / {wp['rmse_after_step_N']:.4f} | {np_['rmse_before_step_N']:.4f} / {np_['rmse_after_step_N']:.4f} |",
         f"| K'nın ilk değiştiği an [s] | **{_f(wp['first_K_change_s'], '{:.2f}')}** | {_f(np_['first_K_change_s'], '{:.2f}')} |",
         f"| t = {sc_pc['t_step_s']} s'de K [N/m] | {wp['K_at_step']:.3f} | {np_['K_at_step']:.3f} |",
         f"| F, F1'in 10 mN içine girdiği an [s] | {_f(wp['t_within_10mN_of_F1_s'], '{:.2f}')} | {_f(np_['t_within_10mN_of_F1_s'], '{:.2f}')} |",
         f"| Rampa sınırında geçen adım | {wp['n_steps_at_rate_bound']} | {np_['n_steps_at_rate_bound']} |",
         f"| Son K / F | {wp['K_end']:.3f} N/m / {wp['F_end']:.4f} N | {np_['K_end']:.3f} N/m / {np_['F_end']:.4f} N |",
         f"| En düşük T [J] (T_min {c['T_min']}) | {wp['T_min_reached']:.4f} | {np_['T_min_reached']:.4f} |",
         '', f"- **Rampa nedeniyle tek adımda yetişemez [HESAP]:** gereken ΔK (kalıcı değerler arası) = {rp['K_to']:.3f} − {rp['K_from']:.3f} = **{rp['dK']:.3f} N/m**; adım başına en fazla "
         f"{rp['du_max']:.3f} N/m → **{rp['steps_exact']:.1f} adım (≥ {rp['steps']} adım = {rp['time_s']:.2f} s)**. Ufuk {rp['horizon_s']:.1f} s olduğundan "
         'önizleme basamağı en çok 1 s önceden görür; önizlemeli çözüm K\'yı basamaktan önce artırıp hatayı basamağın iki yanına dağıtıyor.',
         f"- Önizleme RMSE'yi {np_['rmse_N']:.4f} → {wp['rmse_N']:.4f} N düşürüyor ({(1 - wp['rmse_N'] / np_['rmse_N']) * 100:.1f} %) [HESAP]. Bedeli basamaktan önce "
         f"oluşan hata (RMSE önce {wp['rmse_before_step_N']:.4f} N).",
         f"- R (K − K_ref)² çekişi kalıcı K'yı hedefin biraz altında tutuyor (son F {wp['F_end']:.4f} N, hedef {sc_pc['F1_N']} N) [HESAP].",
         f"- **Offset-free (aynı senaryo, tesis F = ξK + ({of['bias_N']}) N):** son 1 s ortalama hata b'siz {of['mean_error_last_1s_without_N']:+.4f} N, b ile "
         f"{of['mean_error_last_1s_with_N']:+.4f} N [HESAP]. F_ölçülen burada tesisin kuvveti (WO yerine); WO'nun kendi ofseti (06_diagnosis §4) bu hesaba girmez.", '',
         '## ξ-sabit varsayımının hatası (t06 verisiyle)', '',
         'Seviye i\'de ölçülen ξ_i ile seviye j için öngörü F̂ = K_j ξ_i. Komşu seviyeler arası ΔK = 2 N/m = r · N · Δt: varsayılan ayarlarla bir ufkun '
         'planlayabileceği en büyük K değişimi; bu yüzden komşu çiftler ufuk içi hatanın üst sınırı.', '',
         '| Seviye | K [N/m] | ξ [m] [ÖLÇÜM: t06 pom] | F [N] [ÖLÇÜM: t06 F/T] |', '|---|---|---|---|']
    L += [f"| {l['level']} | {l['K']:.0f} | {l['xi']:.4f} | {l['F']:.3f} |" for l in xa['levels']]
    L += ['', '| ξ alınan → öngörülen | ΔK | F̂ = K_j ξ_i [N] | varsayım hatası K_j(ξ_i − ξ_j) [N] (%) | toplam F̂ − F_j [N] (%) | model hatası K_j ξ_j − F_j [N] (%) |',
          '|---|---|---|---|---|---|']
    for p in xa['adjacent'] + xa['full_range']:
        L.append(f"| {p['frm']} → {p['to']} | {p['dK']:+.0f} | {p['F_hat']:.3f} | {p['e_xi_N']:+.4f} ({p['e_xi_rel'] * 100:+.2f}) | "
                 f"{p['e_tot_N']:+.4f} ({p['e_tot_rel'] * 100:+.2f}) | {p['e_mod_N']:+.4f} ({p['e_mod_rel'] * 100:+.2f}) |")
    L += ['', f"- Komşu çiftlerde (bir ufuk) varsayım hatası en çok **{xa['adjacent_abs_e_xi_N']['max']:.4f} N, "
              f"{xa['adjacent_abs_rel_e_xi']['max'] * 100:.2f} %** (ortalama {xa['adjacent_abs_rel_e_xi']['mean'] * 100:.2f} %) [HESAP]. "
              'K artarken ξ düştüğü için öngörü kuvveti fazla tahmin ediyor (pozitif hata).',
          f"- Tüm aralıkta (L1 ↔ L5, ΔK = 8 N/m, dört ufuk) hata {xa['full_range'][0]['e_xi_rel'] * 100:+.2f} % / {xa['full_range'][1]['e_xi_rel'] * 100:+.2f} % [HESAP]; "
          'her adımda ξ₀ yeniden ölçüldüğü için kapalı döngüde birikmez.',
          f"- Karşılaştırma: F = Kξ modelinin kendi hatası (ξ doğru seviyede) −1.4 … +7.3 % (t06 C2) [ÖLÇÜM: t06 / HESAP]. Ufuk içi varsayım hatası bundan küçük.",
          f"- Kontrol: ξ(K) doğrusal uyum eğimi {xa['xi_fit']['slope_m_per_N_per_m'] * 1000:.2f} mm/(N/m), kesişim {xa['xi_fit']['intercept_m']:.4f} m [HESAP]; MPC kullanmıyor.", '',
          '## Çözüm süreleri', '',
          f"Aynı problem (t = 1.5 s önizleme adımı, rampa ufkun bir kısmında aktif) {R['config']['timing']['repeats']} kez çözüldü; ısınma çözümü sayılmadı. "
          '`time_tot` acados\'un kendi süresi, `wall` Python çağrısı dahil. Bu makinede, tek çekirdek, ölçülen süreler [ÖLÇÜM: bu bilgisayar].', '',
          '| Çözücü | time_tot medyan / p95 [ms] | wall medyan / p95 [ms] | QP iter medyan | p95 wall / 20 ms |', '|---|---|---|---|---|']
    for k, v in tm.items():
        L.append(f"| {v['qp_solver']} | {v['time_tot_s']['median'] * 1e3:.3f} / {v['time_tot_s']['p95'] * 1e3:.3f} | "
                 f"{v['wall_s']['median'] * 1e3:.3f} / {v['wall_s']['p95'] * 1e3:.3f} | {v['qp_iter']['median']:.0f} | {v['p95_wall_over_period'] * 100:.1f} % |")
    sw = wp['solve_wall_s']
    L += ['', f"- Kapalı döngü önizleme koşusunda (HPIPM, {sw['n']} çözüm) wall medyan {sw['median'] * 1e3:.3f} ms, p95 {sw['p95'] * 1e3:.3f} ms, en çok {sw['max'] * 1e3:.3f} ms [ÖLÇÜM: bu bilgisayar].",
          '- Kontrol periyodu 20 ms (50 Hz döngü); MPC adımı Δt = 50 ms. İki çözücü de periyodun çok altında. Döngüde genomix okuma/yazmaları (t05: medyan ~10 ms) bu sürelere eklenecek.', '',
          '## Sınırlamalar', '',
          '- Tesis modeli MPC modeliyle aynı (F = ξK, rijit, v = 0); sonuçlar modelin içindeki davranışı gösterir, Gazebo doğrulaması değildir.',
          '- ξ sabit (0.18 m) alındı; gerçek ξ(K) düşüşü önizleme senaryosuna eklenmedi, hatası ayrı bölümde t06 verisiyle hesaplandı.',
          f"- T₀ = {sc_pc['T0_J']} J bir varsayım; tankın temas anındaki gerçek değeri henüz ölçülmedi. Bu senaryoda tank aktif değil.",
          '- Ağırlıklar (q, R, S) veriyle ayarlanmadı (config `weights_note`).']
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--config', default=CONFIG)
    a = ap.parse_args(argv)
    r = run(a.config)
    print(json.dumps(dict(preview=r['preview']['with_preview']['rmse_N'], no_preview=r['preview']['without_preview']['rmse_N'],
                          solver_check=r['solver_check']['max_abs_du'], N1=r['model_checks']['N1']['max_diff'],
                          unconstrained=r['model_checks']['unconstrained']['max_abs_du']), indent=1))


if __name__ == '__main__':
    main()
