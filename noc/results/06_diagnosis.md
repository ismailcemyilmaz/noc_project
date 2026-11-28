# 06 diagnosis: C3 rotor peak, d₀(K), F–K_x intercept, WO bias (t06_k_sweep)

Diagnosis only, from the existing logs (no flight, no parameter fit). The t06 result (`noc/results/06_k_sweep.md`, **FAIL** on C3) and `noc/config/t06_k_sweep_criteria.json` are unchanged.

- **Data:** `logs/noc/t06_k_sweep/` and `logs/noc/t05_baseline/`; level windows from `noc/results/06_k_sweep/metrics.json` and `noc/results/05_impedance_baseline/metrics.json` (C2 window).
- **Script:** `noc/analysis/a06b_diagnosis.py` → `noc/results/06_diagnosis/metrics.json`. Reproduce: `.venv/bin/python -m noc.analysis.a06b_diagnosis`. No randomness.
- **Labels:** [ÖLÇÜM: log] read from a log; [HESAP: from] computed from measured values; [DOK] value from a file (SDF, 06a setup); [VARSAYIM] assumption.

## Özet

1. **C3:** t06'da 90 Hz'i aşan 2 aralık, hepsi serbest goto x 0→1.2 sırasında (t = 10.57–10.57, 13.86–13.96 s), K_x = K̄ = 5; tepe 93.37 Hz, rotor 2, t = 13.86 s [ÖLÇÜM]. t05'in maksimumu da aynı goto'nun aynı anında. K taraması sırasında 90 Hz aşılmadı. Aşım K'dan bağımsız bir geçici durum. Wrench ölçeklemesine dair iz yok (gereken hız < 100 Hz, kuvvet oranı 1.000) [HESAP].
2. **d₀(K):** pitch 3.3° → 8.2° [ÖLÇÜM: pom]; uç yüzeyi duvardan -0.2 … -0.5 mm, duvara girmiyor [HESAP]. Gövde x'indeki +15.2 mm'nin +15.4 mm'si pitch'ten, -0.28 mm'si uçtan. Pitch = τ/K_q (K_q = 4 N m/rad ölçülen oran); τ, 0.125·F değil: eğilen kol ve uçtaki aşağı yönlü teğetsel kuvvet (|f_z/f_x| < μ) dahil F/T torkuna eşit.
3. **Doğru:** d₀ değişimi tek başına (F/T'siz K_x·d₀) +0.114 N sabit terim üretiyor; F/T doğrusu +0.186 N. Kalan +0.072 N L1'deki +7.3 %'lik fazladan geliyor → sabit terimin tamamı d₀ değişimiyle gösterilemedi.
4. **WO:** bias x t05 -0.132 N, t06 +0.224 N; hover'da WO x t05 +0.257, t06 -0.260 N [ÖLÇÜM]. Sıfırlama penceresi iki koşuda da kararlı hover'da değildi; WO − F/T'nin işareti bu hover ofsetinin işaretini izliyor.

## 1. C3: rotor speeds above 90 Hz

| run | t nominal [s] | duration [ms] | peak [Hz] | rotor (peak) | rotors > 90 | phase | K_x [N/m] | cmd max [Hz] | maneuver a_x [m/s²] | uavpos f_x [N] | uavpos e_x [m] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| t06 | 10.572–10.572 | 0 | 90.19 | 4 | [4] | yaklaşma: serbest goto x 0→1.2 ve oturma | 5 | 89.10 | +0.70 | +2.76 | -0.041 |
| t06 | 13.863–13.959 | 96 | 93.37 | 2 | [2, 5] | yaklaşma: serbest goto x 0→1.2 ve oturma | 5 | 92.66 | -0.43 | -3.28 | -0.045 |
| t05 | none (max 89.17 Hz) | | | | | | | | | | |

Sources: rotor speeds [ÖLÇÜM: rotorcraft.log meas_v0..5, cmd_v0..5], K_x [ÖLÇÜM: npz loop.K], phase from the goto / window events and the first F/T impulse > 0.5 N after the contact goto [HESAP]. Rotor numbering = log index 0..5.

**Max rotor speed per phase** [ÖLÇÜM: rotorcraft.log meas_v]:

| phase | t06 max [Hz] (t, rotor, K_x) | t05 max [Hz] (t, rotor) |
|---|---|---|
| yerde | 50.34 (1.96 s, r3, K_x 5–5) | 55.11 (1.97 s, r1) |
| kalkış | 81.54 (6.51 s, r0, K_x 5–5) | 84.43 (3.14 s, r3) |
| yaklaşma: serbest goto x 0→1.2 ve oturma | 93.37 (13.86 s, r2, K_x 5–5) | 89.17 (13.76 s, r2) |
| hover (WO sıfırlama, FREE1) | 81.82 (22.50 s, r5, K_x 5–5) | 82.39 (29.86 s, r0) |
| yaklaşma: temas goto | 82.67 (34.43 s, r1, K_x 5–5) | 85.34 (34.50 s, r1) |
| çarpma | 85.34 (35.74 s, r2, K_x 5–5) | 79.90 (37.16 s, r5) |
| temas, K̄ (tarama öncesi) | 82.39 (43.36 s, r5, K_x 5–5) | – |
| rampa → L1 (K_x 5→4) | 81.26 (44.04 s, r5, K_x 4.92693–4) | – |
| seviye tutma L1 (K_x 4) | 82.39 (51.14 s, r2, K_x 4–4) | – |
| rampa → L2 (K_x 4→6) | 77.56 (65.49 s, r0, K_x 4.02308–5.96629) | – |
| seviye tutma L2 (K_x 6) | 83.84 (71.14 s, r2, K_x 6–6) | – |
| rampa → L3 (K_x 6→8) | 80.44 (86.34 s, r0, K_x 6.1077–7.94695) | – |
| seviye tutma L3 (K_x 8) | 85.65 (99.23 s, r5, K_x 8–8) | – |
| rampa → L4 (K_x 8→10) | 84.13 (107.73 s, r5, K_x 8.0157–9.93673) | – |
| seviye tutma L4 (K_x 10) | 86.90 (114.78 s, r5, K_x 10–10.0059) | – |
| rampa → L5 (K_x 10→12) | 84.73 (128.38 s, r5, K_x 10.0936–11.9175) | – |
| seviye tutma L5 (K_x 12) | 88.18 (142.87 s, r5, K_x 11.9974–12) | – |
| rampa → END (K_x 12→5) | 89.51 (151.92 s, r5, K_x 11.977–5.09818) | – |
| temas, K̄ (tarama sonrası) | 85.95 (153.85 s, r5, K_x 5.00668–5) | – |
| geri çekilme ve FREE2 | 87.86 (156.34 s, r2, K_x 5–5) | 86.27 (66.29 s, r2) |
| iniş | 88.84 (170.42 s, r5, K_x 5–5) | 84.13 (80.47 s, r2) |
| temas, K̄ (t05 only) | – | 85.03 (48.29 s, r5) |

- **K_x dependence:** every sample > 90 Hz in t06 is at t ≈ 10.57, 13.86 s, in the free goto x 0 → 1.2 m (t = 10–14 s, decelerating at its end), with K_x = K̄ = 5 N/m (the sweep starts at 44 s). During all ramps and level holds the max is 89.51 Hz (K_x up to 12). t05 has its maximum (89.17 Hz) at the same instant of the same goto (same rotor 2). [ÖLÇÜM] → the peak is a transient of the free goto, independent of K.
- **Why t06 is higher than t05 there:** same goto, same K, RTF over 9–16 s from the F/T stamps t06 0.647 vs t05 0.631 [HESAP: ft.log stamp vs wall] — not slower in t06. At the peak: t06 93.37 Hz at 13.86 s, uavpos f_x -3.28 N, e_x -0.045 m, uavatt torque (t_x, t_y, t_z) +0.06, +0.03, +0.03 N m; t05 89.17 Hz at 13.76 s, f_x -3.03 N, e_x -0.072 m, torque +0.00, -0.09, -0.00 N m [ÖLÇÜM: uavpos.log, uavatt.log]. The maneuver profile is the same (a_x ±0.8 m/s²) [ÖLÇÜM: maneuver.log]; the difference is in the state the goto started from and in the attitude transient; its cause is not determined from these logs.
- **uavatt wrench scaling:** `scale` (get_servo_parameters) is undocumented and not logged, and the uavatt codels are not available as source (only `libuavatt_codels.so`, `uavatt.gen` in the container). Indirect checks:
  - allocation: G·cmd_v|cmd_v| reproduces the uavatt.log wrench, p99 |error| 0.030, 0.039, 0.054, 0.043, 0.030, 0.041 (N, N, N, N m, N m, N m) in t06 [HESAP: params.compute_G, rotorcraft cmd_v, uavatt.log], so the commanded speeds are the plain allocation of the logged wrench;
  - the speed the logged wrench needs, pinv(G)·w, within ±50 ms of the peak: 92.66 Hz (t06) and 88.59 Hz (t05) [HESAP] — below wmax = 100 Hz [DOK: 06a set_wlimit]; commanded max 92.66 Hz; the measured 93.37 Hz is a motor overshoot above the command;
  - |uavatt force| / |uavpos force| over the whole flight: min 0.9893, median 1.0000, max 1.0101 (t06; t05 0.9887–1.0118) [HESAP: uavatt.log, uavpos.log, 1 ms interpolation]. A force scaling would show as a ratio < 1 at the peak.
  - → no sign that the scaling acted [HESAP]; it could not have been triggered by the wmax limit.

## 2. d₀(K): pitch, tip position, contact moment

Tip centre = pom position + R(roll, pitch, yaw)·[0.6, 0, −0.125] [DOK: SDF ee-tip pose]; tip surface = tip centre x + 0.04 m [DOK: SDF radius]; wall face x = 2.00 m [DOK: world]. Windows = C2 windows (last 8 s sim of each hold; t05: last 10 s of contact). Medians over pom.log samples [ÖLÇÜM: pom] / [HESAP].

| level | K_x | F_meas [N] | x body [m] | pitch [°] | tip centre x [m] | tip surface − wall [mm] | Δx body [mm] | Δ tip [mm] | Δ from pitch (offset) [mm] |
|---|---|---|---|---|---|---|---|---|---|
| t05 | 5 | 0.911 | 1.3688 | 3.72 | 1.9596 | -0.39 | – | – | – |
| L1 | 4 | 0.780 | 1.3683 | 3.28 | 1.9598 | -0.21 | +0.0 | +0.00 | -0.0 |
| L2 | 6 | 1.079 | 1.3708 | 4.24 | 1.9597 | -0.26 | +2.5 | -0.05 | +2.5 |
| L3 | 8 | 1.368 | 1.3769 | 6.14 | 1.9597 | -0.31 | +8.6 | -0.09 | +8.7 |
| L4 | 10 | 1.663 | 1.3822 | 7.69 | 1.9601 | +0.07 | +13.9 | +0.29 | +13.6 |
| L5 | 12 | 1.971 | 1.3835 | 8.17 | 1.9595 | -0.49 | +15.2 | -0.28 | +15.4 |

- **Tip vs wall:** the tip surface stays at -0.49 … +0.07 mm from the wall face at all levels [HESAP: pom + SDF] (std within a window ≤ 1.74 mm). It does not move into the wall with K: L1 → L5 tip change -0.28 mm. An ideal 500 N/m wall would give 1.6 → 3.9 mm [HESAP: F/K_WALL, K_WALL VARSAYIM in params.py]; not seen — the contact is much stiffer than 500 N/m at the resolution of pom.
- **Split of the body-x change L1 → L5:** Δx body +15.2 mm = Δ tip -0.28 mm + pitch (shorter x reach of R·[0.6, 0, −0.125]) +15.4 mm → pitch 102 %, tip -2 % [HESAP]. d₀ = x_d − x falls because the body pitches nose-down about a tip that stays at the wall.

**Contact moment and attitude stiffness** (pitch about world y; F/T force and torque are window means of the impulse train, bias = FREE1 mean in the child frame, rotated to the world with pom [ÖLÇÜM: ft.log, HESAP]):

| level | F/T f_x [N] | F/T f_z [N] | \|f_z/f_x\| | τ 0.125·F [N m] | τ normal r_z f_x [N m] | τ tangential −r_x f_z [N m] | sum [N m] | F/T τ_y [N m] | −uavatt t_y [N m] | K_q eff = −t_y/e_ry [N m/rad] | pitch [°] | pitch 0.125F/K_q [°] | pitch τ_FT/K_q [°] |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| t05 | -0.910 | -0.179 | 0.20 | 0.114 | 0.149 | 0.113 | 0.262 | 0.261 | 0.255 | 3.92 | 3.72 | 1.63 | 3.75 |
| L1 | -0.791 | -0.169 | 0.21 | 0.099 | 0.126 | 0.107 | 0.232 | 0.232 | 0.224 | 3.94 | 3.28 | 1.42 | 3.33 |
| L2 | -1.097 | -0.187 | 0.17 | 0.137 | 0.185 | 0.118 | 0.303 | 0.306 | 0.294 | 3.98 | 4.24 | 1.96 | 4.38 |
| L3 | -1.357 | -0.251 | 0.19 | 0.170 | 0.256 | 0.157 | 0.412 | 0.411 | 0.425 | 3.98 | 6.14 | 2.43 | 5.89 |
| L4 | -1.668 | -0.274 | 0.16 | 0.208 | 0.340 | 0.169 | 0.510 | 0.509 | 0.529 | 3.96 | 7.69 | 2.99 | 7.30 |
| L5 | -1.950 | -0.250 | 0.13 | 0.244 | 0.408 | 0.154 | 0.562 | 0.561 | 0.571 | 4.01 | 8.17 | 3.49 | 8.04 |

- **K_q:** 06a sets Kqxy = 4 [DOK]. In steady contact uavatt.log gives t_y / e_ry = 3.94, 3.98, 3.98, 3.96, 4.01 N m/rad [HESAP: uavatt.log] — the attitude loop is a 4 N m/rad spring on the pitch error (no inertia scaling, no integral). The commanded torque balances the torque measured by the F/T sensor at the body origin (columns F/T τ_y and −uavatt t_y).
- **0.125·F is not the contact moment:** at L5 it gives 0.244 N m and a pitch of 3.49°, measured 8.17° with τ = 0.561 N m. Two terms are missing [HESAP]: (a) the vertical offset of the tip grows with the pitch (r_z = −0.6 sin θ − 0.125 cos θ − …), (b) a tangential (vertical, downward) wall force f_z on the tip with the 0.64 m horizontal lever. Their sum (column "sum") matches the F/T torque within 0.003 N m.
- |f_z / f_x| = 0.21, 0.17, 0.19, 0.16, 0.13 < μ = 0.3 [DOK: SDF]: static friction carries the tangential force. Its direction (downward on the tip) is measured; why the tangential force settles at this value (history of the impact / slip) is not determined from these logs.
- The pitch is therefore set by the contact moment through K_q: θ ≈ τ_contact / K_q, and τ_contact grows with F (and with θ itself). This is what makes d₀ depend on K. uavpos/uavatt command zero attitude (uavatt.log roll/pitch/yaw = 0) [ÖLÇÜM].

## 3. F–K_x line with the d₀(K) change taken out

| K_x [N/m] | F_meas [N] | d₀_meas [m] | F/d₀ [N/m] | F/(K_x d₀) |
|---|---|---|---|---|
| 4 | 0.780 | 0.1817 | 4.294 | 1.073 |
| 6 | 1.079 | 0.1792 | 6.019 | 1.003 |
| 8 | 1.368 | 0.1731 | 7.904 | 0.988 |
| 10 | 1.663 | 0.1678 | 9.910 | 0.991 |
| 12 | 1.971 | 0.1665 | 11.835 | 0.986 |

[ÖLÇÜM: F/T F_meas, pom d₀_meas from 06_k_sweep metrics]; lines [HESAP: least squares, check only, not a model]:

| line | slope | intercept |
|---|---|---|
| F vs K_x (06_k_sweep.md) | 0.1483 m | +0.1858 N |
| K_x·d₀_meas vs K_x (no F/T, only the d₀ change) | 0.1573 m | +0.1142 N |
| F − K_x·d₀_meas vs K_x | -0.0090 m | +0.0716 N |
| F/d₀_meas vs K_x | 0.9487 | +0.403 N/m |
| d₀_meas vs K_x | -2.08 mm per N/m | 0.1904 m |

- With d₀ falling by 2.08 mm per N/m, the product K_x·d₀_meas alone — no F/T involved — lies on a line with intercept **+0.114 N** (F/T line +0.186 N). The intercept is mostly the d₀(K) change: 61 % of it [HESAP].
- The rest, +0.072 N, is the intercept of F − K_x·d₀ and comes from L1 (F/(K_x d₀) = 1.073; L2–L5 0.986–1.003). So the intercept is **not entirely** explained by d₀(K): about 39 % remains, carried by the L1 excess (+7.3 %). Its cause is not determined here.
- With d₀ taken out, F/d₀ vs K_x has slope 0.949 (1 expected) and intercept +0.403 N/m [HESAP].

## 4. WO bias after set_wo_zero, WO in hover, sign of WO − F/T

| | t05 | t06 |
|---|---|---|
| set_wo_zero call | phynt.set_wo_zero, blocked 2.525 s | phynt.set_wo_zero(ack), blocked 0.002 s |
| bias after zero, x / y / z [N] [ÖLÇÜM: get_wo_parameters, before_stop] | -0.132 / -0.102 / -0.173 | +0.224 / +0.046 / -0.323 |
| before zero (14-20 s) | WO x -0.036 (std 0.147); uavpos f_x -0.138; e_x +0.040 m; x 1.240 m, v_x -0.008 | WO x +0.056 (std 0.110); uavpos f_x -0.166; e_x +0.029 m; x 1.229 m, v_x +0.004 |
| zero window | no WO record (loop blocked); uavpos f_x +0.064; e_x -0.031 m; x 1.169 m, v_x +0.013 | WO x +0.215 (std 0.049); uavpos f_x -0.228; e_x +0.031 m; x 1.231 m, v_x +0.010 |
| after zero to FREE1 | WO x -0.071 (std 0.086); uavpos f_x +0.209; e_x -0.036 m; x 1.164 m, v_x -0.004 | WO x -0.094 (std 0.176); uavpos f_x -0.108; e_x +0.040 m; x 1.240 m, v_x -0.014 |
| FREE1 | WO x +0.257 (std 0.133); uavpos f_x -0.097; e_x +0.003 m; x 1.203 m, v_x +0.011 | WO x -0.260 (std 0.150); uavpos f_x -0.017; e_x +0.003 m; x 1.203 m, v_x -0.000 |
| FREE2 | WO x +0.266 (std 0.110); uavpos f_x -0.090; e_x +0.007 m; x 1.207 m, v_x +0.007 | WO x -0.177 (std 0.113); uavpos f_x -0.064; e_x +0.003 m; x 1.203 m, v_x +0.007 |
| corr(WO x, uavpos f_x), set_wo_zero end + 0.5 s .. FREE1 end | -0.77 | -0.69 |

Sources: WO = phynt.external_wrench port [ÖLÇÜM: npz ext_wrench, 50 Hz]; uavpos.log, pom.log [ÖLÇÜM].

| contact window | WO − F/T [N] (reported) | FREE1 WO x [N] | WO − F/T − FREE1 WO x [N] [HESAP] |
|---|---|---|---|
| t05 contact | +0.105 | +0.257 | -0.152 |
| t06 L1 | -0.217 | -0.260 | +0.043 |
| t06 L2 | -0.233 | -0.260 | +0.027 |
| t06 L3 | -0.320 | -0.260 | -0.060 |
| t06 L4 | -0.253 | -0.260 | +0.008 |
| t06 L5 | -0.356 | -0.260 | -0.096 |

- set_wo_zero is a 'standstill acquisition' that computes the WO bias [DOK: phynt README]; in t06 the bias x +0.224 N is close to the mean WO x over the window, +0.215 N [ÖLÇÜM]. In neither run was the robot in steady hover then: x was still oscillating around 1.2 m after the free goto (t05: e_x +0.040 → -0.031 m, uavpos f_x +0.064 N in the window; the blocking call also stopped our loop, so no WO record there; t06: e_x +0.031 m, uavpos f_x -0.228 N) [ÖLÇÜM: uavpos.log]. The bias x came out -0.132 N (t05) and +0.224 N (t06): opposite signs [ÖLÇÜM].
- In steady hover afterwards (FREE1) the WO therefore reads +0.257 N (t05) and -0.260 N (t06) with no external force [ÖLÇÜM]: a hover offset with the sign of −bias.
- The WO x output follows the commanded lateral force (corr above, negative in both runs) [HESAP]: the raw WO carries a model error proportional to the uavpos force command, so its zero depends on the state in the zero window.
- **Sign of WO − F/T:** in contact WO − F/T ≈ hover offset + a small contact-specific part (last column: t05 -0.152 N, t06 -0.096 … +0.043 N, the same order as the FREE1 std ~0.1–0.15 N). The sign change from t05 (+0.105 N) to t06 (−0.22 … −0.36 N) follows the sign of the hover offset, i.e. of the bias captured in the zero window [HESAP]. FREE2 offsets drift by up to 0.08 N from FREE1, so the remaining part is within the offset uncertainty.

## Notes

- F/T is the constraint wrench at ee_joint (origin = body origin, child = body frame [DOK: SDF]); its torque is the moment of the ee loads about the body origin. Body CoM at the link origin [DOK: SDF base inertial].
- Means (not medians) of F/T are used for the force/torque vectors because the contact is an impulse train (04b); F_meas in the tables is the C2 value (median of the 0.5 s MA).
- pom is the simulated mocap estimate; sub-millimetre tip values are at its resolution [VARSAYIM].
