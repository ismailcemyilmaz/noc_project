# 05: fixed-gain impedance baseline (t05_impedance_baseline)

Status: **PASS** (pre-registered criteria)

## Özet: temel impedance kontrolcüsü doğrulandı

Sabit kazançlı uavpos (Kpxy = 5, K = K̄, referans şekillendirme özdeşlik) duvarla kalıcı temasta [ÖLÇÜM: F/T]:

- **Kalıcı kuvvet:** son 10 s sim, 0.5 s MA medyanı **0.911 N**; öngörü Kpxy·d₀ = 5 × 0.184 = 0.920 N, fark **-1.0 %** (sınır ±15 %). Ortalama 0.916 N.
- **d₀:** ölçülen x_d − x = **0.1811 ± 0.0021 m**; ön kayıtlı 0.184 m (-1.6 %). Kpxy·d₀(ölçülen) = 0.905 N [HESAP]; F/T ile fark +0.6 %.
- **Temasın sürekliliği:** ilk darbeden geri çekilmeye kadar 0.25 s'den uzun darbesiz aralık yok; geri sekme yok. Simüle temas sürekli bir kuvvet değil, darbe dizisi (44.8 Hz sim, aralık medyanı 0.013 s, en uzun 0.226 s; 04b).
- **RTF:** /stats başlangıç 0.721, son 0.608; temas sırasında F/T damgaları 0.632. Kalıcı kuvvet statik; RTF'den bağımsız.
- **Bağlam (yalnız):** t04, admittance zinciri (AF K_x = 10, Kpxy = 5 ile seri): F/T 0.616 N.

- **Data:** `logs/noc/t05_baseline/`; flight code at git `3355308a6e497d72b56e8ce39577a856c3e39f38`, run from `host`, mode `impedance`.
- **Criteria:** `noc/config/t05_impedance_baseline_criteria.json` (sha256 0307ec9f166c…, committed 079e3128188946c22de1b030cb0c594c3d32b315 2026-11-25T23:02:40+01:00). Not changed.
- **Script:** `noc/analysis/a05_impedance_baseline.py`; outputs `noc/results/05_impedance_baseline/`.
- **Reproduce:** `.venv/bin/python -m noc.analysis.a05_impedance_baseline`. No randomness.
- **RTF [ÖLÇÜM/HESAP]:** /stats start 0.721, end 0.608; gyro↔optitrack 0.616; F/T stamps over CONTACT 0.632. The contact force is static and does not depend on RTF; the 30 s hold is wall clock.

## Criteria

| Criterion | Threshold | Value | |
|---|---|---|---|
| C1 no abort / error / read error | none | abort=False, error=False, read errors 0 | PASS |
| C2 \|median 0.5 s MA (Fn − bias)\|, last 10 s sim of contact | 0.782–1.058 N (0.92 ± 15 %), ≥ 1000 samples | 0.911 N (-1.0 %), n = 5000 | PASS |
| C3 rotor speeds while airborne | 17.78–90.0 Hz | 47.8–89.2 Hz | PASS |

## Contact force (not gated beyond C2)

- F/T bias (FREE1, world x): +0.0000 N.
- Filtered signal in the window: median -0.911, mean -0.916, min -1.378, max -0.404 N; 53.7 % of the filtered samples inside the band.
- Raw (unfiltered) min/max in the window: [-54.24773660514342, 0.1291132928672615] N.
- Prediction variants [HESAP]: Kpxy·d0 (pre-registered) 0.920 N; Kpxy·d0 measured 0.905 N; idealised wall equilibrium (K_WALL 500 N/m) 0.941 N, d0 0.1881 m.
- **Context only:** t04, admittance chain (AF K_x = 10 in series with Kpxy = 5): F/T 0.616 N.

## Impact (reported, not gated; simulation time unless noted)

| | t05 impedance | t04 admittance (context only) |
|---|---|---|
| RTF used | 0.632 | 0.644 |
| velocity at contact, pom vx (wall clock) [m/s] | 0.250 | 0.201 |
| velocity at contact, sim time = wall / RTF [m/s] | 0.395 | 0.312 |
| onset after the contact goto [sim s] | 0.868 | 0.714 |
| F/T peak, raw, first 1 s [N] | 445.43 | 349.70 |
| F/T peak, 0.1 s moving average, first 1 s [N] | 9.98 | 9.38 |
| impulse rate in contact [Hz, sim] | 44.8 | 27.8 |
| impulse gap median / max [sim s] | 0.013 / 0.226 | 0.018 / 0.274 |
| x back-off after the max, 2 s [m] | 0.0151 | 0.0169 |
| rebound (separation within 2 s) | False | True |
| contact continuous until the retreat | True | False |
| number of separations | 0 | 1 |
| steady force F_ss, median 0.5 s MA, last 10 s [N] | 0.911 | 0.570 |
| settling band [N] | 0.346 | 0.365 |
| settling time into the band [sim s] | 0.00 | 0.00 |
| settling time [wall s] = sim / RTF | 0.00 | 0.00 |
| settling censored (last exit within 1 s of the end) | False | False |

Definitions: the simulated contact is a train of short impulses (04b); onset = first impulse |F| > 0.5 N after the contact goto; separation = no impulse for > 0.25 s; rebound = a separation within 2 s of the onset; settling on the 0.5 s moving average (mean force), band max(10 % F_ss, 2 std over the last 10 s), excursions ≤ 0.6 s ignored. t04: same code on `logs/noc/t04_ft_check` (RTF from F/T stamps 0.644); its hold before the retreat is shorter (18 s wall), so its steady force and settling are less settled.

## Impedance loop

ConstantK; K used [[5.0, 5.0, 25.0]], K_v [[7.0, 7.0, 18.0]]; max |p_r − p_d| 4.09e-17 m (identity expected). Period mean 20.00 / p95 30.12 / max 2545.6 ms, 228 over 30 ms; write mean 1.75 / p95 4.52 ms; nominal from a live maneuver sample 22 % of the periods (rest: held); loop errors 0.

**Periods > 30 ms: 228.** Where the time went (all of them): monitoring reads > 20 ms 163; outside the timed calls (F/T tail, recorder, sleep/scheduling) 58; window end: live F/T statistics 3; maneuver.goto call 1; phynt.set_wo_zero (blocking activity call) 1; verify_chain + snapshot 1; loop I/O > 20 ms 1. By phase: ground 7, takeoff 27, free 55, contact 5, contact hold 60, retreat 44, land 30. Monitoring reads (8 sources after the write) median 9.9 ms, p95 21.1 ms; loop I/O (pom + maneuver read + write) median 4.0 ms.

| # | t nominal [s] | phase | interval [ms] | pom / maneuver / write [ms] | monitoring [ms] | events in the cycle | where the time went |
|---|---|---|---|---|---|---|---|
| 1 | 19.98 | free | 2545.6 | 3.7 / 1.6 / 1.0 | 6.6 | phynt.set_wo_zero (2.525 s) | phynt.set_wo_zero (blocking activity call) |
| 2 | 75.90 | retreat | 121.2 | 3.6 / 0.8 / 0.6 | 3.0 | – | outside the timed calls (F/T tail, recorder, sleep/scheduling) |
| 3 | 79.98 | retreat | 98.3 | 0.9 / 0.9 / 2.0 | 12.3 | maneuver.goto(ack) (0.003 s), window FREE2 end (0.000 s) | window end: live F/T statistics |
| 4 | 65.98 | contact hold | 66.2 | 0.6 / 0.6 / 1.2 | 20.7 | maneuver.goto(ack) (0.001 s), window CONTACT end (0.000 s) | window end: live F/T statistics |
| 5 | 80.68 | land | 59.9 | 1.9 / 1.7 / 16.4 | 37.5 | – | monitoring reads > 20 ms |
| 6 | 84.28 | land | 58.9 | 9.2 / 2.1 / 3.9 | 41.9 | – | monitoring reads > 20 ms |
| 7 | 13.90 | free | 51.8 | 1.0 / 0.9 / 1.1 | 46.0 | – | monitoring reads > 20 ms |
| 8 | 82.94 | land | 51.4 | 4.8 / 4.4 / 9.0 | 30.5 | – | monitoring reads > 20 ms |
| 9 | 61.62 | contact hold | 50.1 | 2.1 / 0.6 / 1.8 | 43.4 | – | monitoring reads > 20 ms |
| 10 | 59.98 | contact hold | 49.8 | 1.4 / 7.1 / 0.7 | 5.2 | verify_chain contact (0.014 s) | verify_chain + snapshot |

**Causes [KESTİRİM from the table] and proposed fixes (not applied):**

- `phynt.set_wo_zero(duration=2)` is an activity called without `ack`: the script blocks until it ends (~2.5 s wall) and the loop writes nothing meanwhile; uavpos holds the last p_r. In t05 this happened in free hover with maneuver idle, so the reference would not have changed anyway. Fix: call it with `ack=True` and keep stepping the loop.
- Monitoring reads: 8 genomix round trips per cycle after the write (median 9.9 ms, p95 21.1 ms); they cause most overruns. Fix: read only uav_input and ext_wrench every cycle and the others (phynt_ref, phynt_des, wrench_meas, uavpos_ref, rotor_meas) at ~10 Hz, or move all monitoring reads to a background thread. The loop I/O itself (pom + maneuver + write) stays the critical path.
- Window ends: the live F/T statistics convert the whole F/T tail to arrays. Fix: drop the live statistics (the analysis computes them offline) or compute them incrementally.
- Outside the timed calls: F/T tail polling/parsing, the recorder, prints and Python garbage collection with growing lists are not timed in this version. Fix: time each part of the cycle and log it; try gc.disable() during the loop with gc.collect() in hover.
- The loop schedules on absolute targets, so after an overrun it catches up without sleeping; no period is skipped, but p_r is updated late during the overrun.

## WO estimate vs F/T

- **Source:** npz ext_wrench (phynt.external_wrench port, 50 Hz reads). phynt.log has 42 rows: phynt stops writing its log once af = 0 (log_info total frozen after phynt.enable(af=0)); the WO itself keeps running (external_wrench port valid and updating).
- **Level (C2 window, last 10 s sim of contact):** WO efx median -0.806 N, F/T median -0.911 N, difference WO − F/T +0.105 N (means: +0.100 N); RMSE of the 0.5 s moving averages 0.285 N (n = 799 WO samples).
- **Delay (edges, wall clock):** 50 % of the steady force after the retreat goto: F/T 0.001 s, WO 0.951 s, **WO later by 0.950 s**. At the onset: F/T 1.278 s, WO 3.801 s after the contact goto (F/T onset dominated by the impact transient, so the release edge is the usable one).
- **Cross-correlation** (0.2 s MAs, ±1 s): best lag 0.80 s with r = 0.41; the curve is flat (r at 0 / 0.2 / 0.5 / 0.8 / 1.0 s: 0.36 / 0.38 / 0.38 / 0.40 / 0.40) and the lag-compensated RMSE (0.401 N) is not smaller than the uncompensated one: this lag is not reliable on the impulsive F/T signal.
- WO efx is an estimate, not a measurement (CLAUDE.md). WO gains K = 1 (06a set_wo_gains), i.e. a first-order observer with ~1 s time constant on the wall clock, consistent with the release delay [KESTİRİM].

## Position in contact (CONTACT window, wall clock)

- pom x: mean 1.3689, std 0.0021, range 1.3621–1.3767 m.
- x_d (maneuver) 1.5500 m; d0 = x_d − x: 0.1811 ± 0.0021 m (pre-registered 0.184).
- Tip surface vs wall face (x = 2.00): mean -0.0004 m, max +0.0041 m (positive = into the wall).

## Notes

- F/T is the physics-engine constraint wrench at ee_joint, not the wall force itself (m_ee (a − g) and friction).
- WO efx and uavpos fx are estimates, not measurements (CLAUDE.md).
- Window edges are mapped wall → sim through the F/T samples (0.1 s lower envelope).
