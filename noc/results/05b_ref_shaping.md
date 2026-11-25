# 05b: reference shaping (t05b_ref_shaping_probe). Status: **FAIL** (pre-registered criteria)

- **Data:** `logs/noc/t05b_ref_shaping/`. Flown on 2026-11-25 **from the host** (genomixd at `172.17.0.2:8080`),
  code at git `66c1a20`, write path `pub`. No abort, no error, no read errors.
- **Criteria:** `noc/config/t05b_ref_shaping_criteria.json`, committed before the flight and **not changed**
  (sha256 in `noc/results/05b_ref_shaping/metrics.json`).
- **Script:** `noc/analysis/a05b_ref_shaping.py`. It reruns the probe's own `evaluate()` on the raw npz and
  `events.json` with the committed criteria file. The offline result equals `meta.json['evaluation']`
  leaf by leaf (`offline_equals_meta: true`).
- **Reproduce:** `.venv/bin/python -m noc.analysis.a05b_ref_shaping`. No randomness.
- **Why it failed:** `noc/results/05b_diagnosis.md`.
- **RTF:** not recorded by this flight (recording added afterwards). From the logs (gyro vs optitrack): **0.690** (R² 0.94). ω_n and ζ above are wall-clock values (CLAUDE.md).

The previous version of this file recorded the failed pre-flight check of `f4ba4e8` (genomix publisher data
not keyed by the port name). That bug was fixed in `66c1a20`; the record is in git history.

---

## Verdict

| Criterion (pre-registered) | Threshold | Result | |
|---|---|---|---|
| no abort / no error | `meta.abort` and `meta.error` null | null / null | PASS |
| loop period p95 (shaping phase) | < 25 ms | **27.45 ms** | **FAIL** |
| ω_n, mean of the 2 ratios ω_n,fit / √(K_y/m), K_y = 5 | 1 ± 0.20 | **0.677** | **FAIL** |
| ω_n, mean of the 2 ratios, K_y = 10 | 1 ± 0.20 | **0.661** | **FAIL** |
| x shift at the K_y change 5 → 10 (35 s) | \|Δx̄\| < 0.01 m | **−0.0175 m** | **FAIL** |
| x shift at the K_y change 10 → 5 (60 s) | \|Δx̄\| < 0.01 m | −0.0058 m | PASS |
| **all** | | | **FAIL** |

## Reported, not gated

**Step fits** (pre-registered model and fit, window [t_s, t_s + 8 s], pom y at 50 Hz):

| Step | K_y | ω_n fit | √(K_y/m) | ratio | ζ fit (design 0.5) | A (step 0.3) | τ | RMS | overshoot |
|---|---|---|---|---|---|---|---|---|---|
| 0 → 0.3 | 5 | 0.974 | 1.356 | 0.719 | 0.327 | 0.212 | 0.000 | 4.3 mm | 0.32 |
| 0.3 → 0 | 5 | 0.862 | 1.356 | 0.636 | 0.367 | −0.285 | 0.164 | 6.2 mm | 0.29 |
| 0 → 0.3 | 10 | 1.305 | 1.917 | 0.680 | 0.317 | 0.271 | 0.131 | 6.4 mm | 0.38 |
| 0.3 → 0 | 10 | 1.229 | 1.917 | 0.641 | 0.323 | −0.328 | 0.000 | 4.8 mm | 0.34 |

- ω_n(K_y = 10) / ω_n(K_y = 5), means of the fits: 1.38; √2 = 1.41.
- No single step is within ±20 %.
- max \|x − x_d\| in the step windows: 4.55 / 4.31 / 4.36 / 3.39 cm.

**Loop** (shaping phase, 3150 cycles): period mean 20.00 ms, median 19.75 ms, max 43.0 ms; 48 intervals
> 30 ms; 0 missed slots; write round trip mean 1.78 / p95 4.45 / max 18.8 ms; pom read p95 4.90 ms.
The gated interval is taken on `t_mono`, which the probe records at the **end** of each cycle; see
`05b_diagnosis.md` §4.

**Lateral force command:** max \|f_cmd,xy\| 3.06 N (safety limit 3.5 N).

## Consequence

Reference shaping is **not validated** by t05b. Stage 3 must not rely on it until a re-flight passes the
same criteria. The diagnosis (`05b_diagnosis.md`) finds that uavpos produced the intended force law
(c ≈ 0.99) and attributes the constant factor to the simulator time base. That is a finding of the
diagnosis, not a change to this verdict.
