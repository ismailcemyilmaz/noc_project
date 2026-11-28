# 06: static K sweep by reference shaping (t06_k_sweep)

Status: **FAIL** (pre-registered criteria)

## Özet: referans şekillendirme bu koşuda tüm ölçütleri sağlamadı

- K_x = 4, 6, 8, 10, 12 N/m; her seviyede F/T [ÖLÇÜM] ile K_x·d₀_ölçülen [HESAP] arasındaki en büyük fark **7.3 %** (sınır ±10 %).
- F–K_x doğrusu [HESAP]: eğim **0.1483 m** (ortalama d₀_ölçülen 0.1737 m, fark -14.6 %), sıfırdan sapma **+0.186 N**, R² 0.9999. Yalnızca kontrol.
- RTF /stats başlangıç 0.622, son 0.715; kalıcı kuvvet statik, RTF'den bağımsız.

- **Data:** `logs/noc/t06_k_sweep/`; flight code at git `df96d85f05d2b86c30dbb137cde5ae8b9d013f18`, run from `host`, mode `impedance`.
- **Criteria:** `noc/config/t06_k_sweep_criteria.json` (sha256 8be684444e4f…, committed 05108c4adc32c4274968afe4022f791d04af12f1 2026-11-28T00:42:04+01:00).
- **Script:** `noc/analysis/a06_k_sweep.py`; outputs `noc/results/06_k_sweep/`.
- **Reproduce:** `.venv/bin/python -m noc.analysis.a06_k_sweep`. No randomness.
- **RTF [ÖLÇÜM/HESAP]:** /stats start 0.622, end 0.715; gyro↔optitrack 0.612; F/T stamps per level: L1 0.629, L2 0.620, L3 0.611, L4 0.607, L5 0.610.

## Criteria

| Criterion | Threshold | Value | |
|---|---|---|---|
| C1 no abort / error / read error | none | abort=False, error=False, read errors 0 | PASS |
| C2 every level \|F_meas − K_x·d₀_meas\| | ≤ 10 %, ≥ 1000 samples, 5 levels | 5 levels, 5 pass | PASS |
| C3 rotor speeds while airborne | 17.78–90.0 Hz | 36.6–93.4 Hz | **FAIL** |
| C4 max r_xy = \|(fx, fy)\| uavpos while airborne | < 5.0 N | 3.50 N (p99 2.39) | PASS |

## Per level (last 8 s sim of each 20 s wall hold)

F/T bias (FREE1, world x) +0.0000 N. F_meas [ÖLÇÜM: F/T]; d₀_meas = median(x_d − x) from pom over the same window [ÖLÇÜM: pom]; K_x·d₀_meas [HESAP].

| level | K_x [N/m] | K_vx [N s/m] | F_meas [N] | d₀_meas [m] | K_x·d₀_meas [N] | diff [N] | diff [%] | n | clipped | K_x recorded | |
|---|---|---|---|---|---|---|---|---|---|---|---|
| L1 | 4 | 4.618 | 0.780 | 0.1817 | 0.727 | +0.053 | +7.3 | 4000 | False | [4.0, 4.0] | PASS |
| L2 | 6 | 5.656 | 1.079 | 0.1792 | 1.075 | +0.003 | +0.3 | 4000 | False | [6.0, 6.0] | PASS |
| L3 | 8 | 6.531 | 1.368 | 0.1731 | 1.385 | -0.017 | -1.2 | 4000 | False | [8.0, 8.0] | PASS |
| L4 | 10 | 7.302 | 1.663 | 0.1678 | 1.678 | -0.015 | -0.9 | 4000 | False | [10.0, 10.0] | PASS |
| L5 | 12 | 7.998 | 1.971 | 0.1665 | 1.998 | -0.027 | -1.4 | 4000 | False | [12.0, 12.0] | PASS |

## F_meas vs K_x (check only, not a model parameter)

![force vs K](06_k_sweep/force_vs_k.png)

- Least squares F = a K_x + b: a = **0.1483 m**, b = **+0.1858 N**, R² 0.99990, max residual 0.0057 N.
- Mean d₀_meas 0.1737 m: slope − d₀ = -0.0254 m (-14.6 %). Through the origin: slope 0.1690 m.
- Context only: K_x·0.184 m (t05 d₀) = 0.736, 1.104, 1.472, 1.840, 2.208 N.

## WO − F/T per level (reported)

| level | WO efx median [N] | F/T median [N] | WO − F/T [N] | n WO |
|---|---|---|---|---|
| L1 | -0.997 | -0.780 | -0.217 | 636 |
| L2 | -1.312 | -1.079 | -0.233 | 645 |
| L3 | -1.688 | -1.368 | -0.320 | 654 |
| L4 | -1.916 | -1.663 | -0.253 | 659 |
| L5 | -2.327 | -1.971 | -0.356 | 656 |

WO source: npz ext_wrench (phynt.external_wrench port, 50 Hz reads). Signed (both negative when the wall pushes in −x). WO is an estimate (CLAUDE.md).

## Ramp tracking (reported): filtered F/T vs −K_x(t)·d₀

| ramp | K_x from → to | wall s | RMSE [N] | max \|err\| [N] | ΔF achieved / expected [N] | d₀ from |
|---|---|---|---|---|---|---|
| L1 | 5 → 4 | 1.20 | 0.137 | 0.294 | +0.314 / +0.182 | L1 |
| L2 | 4 → 6 | 1.00 | 0.097 | 0.177 | -0.205 / -0.358 | L2 |
| L3 | 6 → 8 | 1.00 | 0.230 | 0.399 | -0.589 / -0.346 | L3 |
| L4 | 8 → 10 | 1.00 | 0.267 | 0.558 | -0.711 / -0.336 | L4 |
| L5 | 10 → 12 | 1.00 | 0.254 | 0.462 | -0.686 / -0.333 | L5 |
| END | 12 → 5 | 3.50 | 0.151 | 0.374 | +1.119 / +1.166 | L5 (END ramp ends at Kbar) |

The 0.5 s sim moving average covers most of a ~1 s wall ramp (≈ 0.7 s sim at RTF 0.7), so the achieved change at the ramp end lags; the next hold shows the settled value. Dynamic: interpret with the RTF.

![sweep](06_k_sweep/sweep.png)

## Impedance loop

Period mean 20.00 / p95 21.71 / max 95.0 ms, 40 over 25 ms, 14 over 30 ms (n = 8899); loop errors 0; nominal from a live maneuver sample 11 % of the periods.

## Notes

- F/T is the physics-engine constraint wrench at ee_joint, not the wall force itself.
- The uavpos force law is f = m a_d + K (p_d − p) + K_v (v_d − v) + m g only through the reference shaping (Kbar fixed); in steady contact v = v_d = 0, so F = K_x d₀ is the quasi-static prediction.
- Window edges are mapped wall → sim through the F/T samples (0.1 s lower envelope), as t05.
