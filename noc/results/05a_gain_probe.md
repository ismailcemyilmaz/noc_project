# 05a: uavpos gain change during hover (t05a_gain_probe)

- **Data:** `logs/noc/t05a_gain_probe/`. Flown on 2026-11-25 **from the host**, with genomixd at
  `172.17.0.2:8080` and code at git `2084d0e`. No abort and no read errors. 202 gain calls in total.
- **Script:** `noc/analysis/a05a_gain_probe.py`.
- **Outputs:** `noc/results/05a_gain_probe/metrics.json` and `gain_probe.png`.
- **Reproduce:** `.venv/bin/python -m noc.analysis.a05a_gain_probe`. The script uses no randomness. The
  input SHA-256 values are in `metrics.json` under `inputs`.
- **Criteria:** `noc/config/t05a_gain_probe_criteria.json`. Committed before the flight and not
  changed (sha256 `50036555…`).
- **Scenario:**
  - hover at (0, 0, 1) with no contact
  - Kpxy 5 → 6 at t = 15 s, and 6 → 5 at t = 25 s
  - 200 write/read pairs with unchanged values from t = 35 to 39 s
  - landing at t = 45 s
  - the 06a chain is unchanged: `uavpos.reference ← phynt/desired`, AF on

**Labels:**

- **[ÖLÇ]** time measured with `perf_counter` on the machine that ran the script (the host).
- **[LOG]** a logged signal: the uavpos.log component log or the 50 Hz npz.
- **[HESAP]** a value derived offline.

**Time base:** port timestamps, uavpos.log `ts` and the host `t_wall` are on the same wall-clock epoch.
Host and container share the kernel clock. Measured `t_wall − pom.ts`: median −0.10 ms, |p95| 3.1 ms.

---

## Summary

1. **Gate 1a latency criterion PASSED.** The p95 of (write + read) is **7.27 ms**, below the 10 ms
   limit [ÖLÇ].
2. **Every read-back matched the command.** 202 of 202 calls, all 6 gains each [LOG].
3. **The running servo uses the new gain.** In the uavpos log, `f = 2.72·a_d − Kpxy·e − 7·e_v` holds to
   about 3e-7 N in every segment. The fitted Kpxy is −5.0000 / **−6.0000** / −5.0000 [HESAP]. The servo did
   not stop: log rows never stopped and the robot landed after all the calls [LOG].
4. **No jump visible at the changes.** Across each change sample, the position step is 0.7–0.8 mm and the
   thrust_xy step is 0.015–0.030 N. Both are within the noise of the window before the change [LOG].
5. **Loop:** mean period 20.00 ms, 6 missed slots, and 17 intervals longer than 30 ms in 2750 cycles.
   Reading all state ports took a p95 of 12.4 ms on the host. That cost lands on the same 20 ms budget as
   the QP (see §5) [ÖLÇ].

---

## 1. Write and read times (Gate 1a)

Hover calls, n = 202 (2 changes and 200 repeats). Round trip measured with `time.perf_counter` around each
genomix call [ÖLÇ]:

| | mean | median | p95 | max |
|---|---|---|---|---|
| `set_servo_gain` (write) | 2.26 ms | 1.65 ms | 5.39 ms | 7.51 ms |
| `get_servo_parameters` (read) | 1.27 ms | 0.73 ms | 4.33 ms | 7.33 ms |
| **write + read (same pair)** | 3.53 ms | 3.00 ms | **7.27 ms** | 10.13 ms |

**Gate 1a: p95 (write + read) = 7.27 ms < 10 ms. PASSED.** The `meta.json` value written during the flight
and the offline recomputation agree (7.27 ms).

Notes:

- 1 of 202 pairs, the maximum, is at 10.13 ms and above 10 ms. The criterion is on the p95, so this does not
  change the result. In a 50 Hz loop, though, about 0.5 % of cycles can lose more than 10 ms to gain I/O.
- The 2 change calls: write 3.54 / 1.47 ms, read 1.13 / 0.73 ms. The repeats: write p95 5.40 ms, read p95
  4.36 ms.
- The measurement was made on the host, over the Docker bridge. A run from inside the container could give
  different numbers. This was not measured.

## 2. Read-back

All 202 calls: the 6 gains read back equal the 6 commanded, with rtol 1e-12 from the criteria file.
`n_error = 0` [LOG].

| Call | Written | Read back |
|---|---|---|
| t = 15 s | Kpxy 6, Kpz 25, Kvxy 7, Kvz 18, Kixy 0, Kiz 1 | identical |
| t = 25 s | Kpxy 5, Kpz 25, Kvxy 7, Kvz 18, Kixy 0, Kiz 1 | identical |

Before the flight, the gains after setup matched `af_on_baseline.json`. The gains are therefore not
transformed on read-back. `emerg.dx` is (impedance_notes §3).

## 3. Position and thrust_xy around the changes

The windows come from the criteria file: [t_c − 2, t_c) and [t_c, t_c + 3]. t_c is the wall time of the set
call. Deviation is measured from the mean pom position over the pre window. Not gated, reported as measured
[LOG, 50 Hz]:

| | Kpxy 5→6 before | Kpxy 5→6 after | Kpxy 6→5 before | Kpxy 6→5 after |
|---|---|---|---|---|
| samples | 99 | 151 | 99 | 151 |
| max \|p − p̄_pre\| | 21.2 mm | 30.9 mm | 38.5 mm | 25.9 mm |
| max \|Δp\| between samples | 1.14 mm | 1.44 mm | 1.59 mm | 1.62 mm |
| thrust_xy mean | 0.161 N | 0.216 N | 0.133 N | 0.155 N |
| thrust_xy range | 0.310 N | 0.534 N | 0.322 N | 0.406 N |
| max thrust_xy step between samples | 0.076 N | 0.114 N | 0.081 N | 0.087 N |

**At the change sample itself:**

| | position step | thrust_xy step |
|---|---|---|
| 5 → 6 | 0.66 mm | 0.014 N |
| 6 → 5 | 0.79 mm | 0.030 N |

Both are smaller than the largest step in the pre window. The largest thrust step in the post window falls
3.0 s after the change (5→6) and 0.8 s after it (6→5), so it does not coincide with the change.

**Resolution [HESAP]:** with |e| at 1–2 cm, a change of ΔKpxy = 1 is expected to shift thrust by about
0.01–0.02 N. That is below the 0.08 N per-sample noise. This test therefore rules out a large jump, such
as a state reset. It cannot resolve the expected small step from the force difference.

**Not at a change:** about 6.6 s after the 5→6 change (nominal t ≈ 21.6 s), y deviated by up to 6 cm and
thrust_xy peaked at 0.89 N. This is outside the change windows. Its cause was not investigated, and one
flight cannot attribute it to Kpxy = 6.

## 4. The servo keeps running after the changes

**a. The log never stopped [LOG].** uavpos.log ran through the whole flight at a median row gap of 1.00 ms
and about 750–765 rows/s. That is fewer than 1000 rows/s, so some log rows are missing. The pattern is the
same in every segment.

| Measure | Value |
|---|---|
| Max row gap within ±0.1 s of the 202 calls | 11.6 ms (median 7.0 ms) |
| Max row gap over the whole flight | 15.4 ms |
| Max row gap in the Kpxy = 5 segment before any change | 11.6 ms |

No gap stands out around the calls. `uav_input.ts` increased monotonically on every cycle during hover.

**b. The new gain is used by the running servo [HESAP, from LOG].** For each segment, least squares on the
uavpos log for x and y fits f = a·e + b·e_v + c·a_d. The 0.5 s after each segment start and the 10 ms
before each segment end are excluded.

| Segment | Kpxy written | a (x / y) | b (x / y) | c (x / y) | residual RMS |
|---|---|---|---|---|---|
| hover, before | 5 | −5.0000 / −5.0000 | −7.0000 / −7.0000 | 2.7200 / 2.7200 | 2.8e-7 N |
| hover | 6 | **−6.0000 / −6.0000** | −7.0000 / −7.0000 | 2.7200 / 2.7200 | 3.1e-7 N |
| hover, after | 5 | −5.0000 / −5.0000 | −7.0000 / −7.0000 | 2.7200 / 2.7200 | 2.7e-7 N |
| repeat block | 5 | −5.0000 / −5.0000 | −7.0000 / −7.0000 | 2.7200 / 2.7200 | 2.6e-7 N |
| hover, after repeats | 5 | −5.0000 / −5.0000 | −7.0000 / −7.0000 | 2.7200 / 2.7200 | 2.8e-7 N |

- c = 2.72 equals the 06a mass. In hover the uavpos force law includes a reference-acceleration
  feedforward m·a_d.
- Without that term, the fit is limited by noise. For example, the Kpxy = 6 segment gives a = −5.84 / −6.03
  with a residual of 0.02–0.03 N.
- 00b Q4 found the same law without c, because a_d = 0 in steady contact. This is the first time the
  feedforward term shows up.
- The y-axis result in §2 of impedance_notes ("for x, N/m on `uav_input`") now holds for y as well:
  `uav_input` force per metre of error equals Kpxy, with no mass factor.

**Switch instant:** for each log row, check which of the old and new Kpxy explains f [HESAP].

| Change | Switch relative to call start | set round trip |
|---|---|---|
| 5→6 | +2.37 ms | 3.54 ms |
| 6→5 | −1.77 ms | 1.47 ms |

On each axis there is exactly one switch, with no back and forth. The negative value is within the
resolution of the host `t_wall` versus log `ts` comparison, which is a few ms (time-base note). The result:
**the gain becomes active in the servo within the set call, to within a few ms. There is no added delay or
waiting time.**

**c. Tracking continues [LOG].** uavpos error and |pom − phynt desired|, per segment:

| Segment | max \|e_x\|, \|e_y\|, \|e_z\| | \|pom − phynt_des\| mean / max |
|---|---|---|
| hover, before (Kpxy 5) | 23.5, 25.8, 39.7 mm | 22.2 / 41.4 mm |
| Kpxy 6 | 49.7, 62.5, 16.6 mm | 29.6 / 77.7 mm |
| hover, after (Kpxy 5) | 20.5, 34.6, 11.7 mm | 16.5 / 36.0 mm |
| repeat block | 13.6, 29.7, 17.3 mm | 21.8 / 30.8 mm |
| after repeats | 26.9, 16.9, 13.4 mm | 18.8 / 31.7 mm |

The maxima in the Kpxy = 6 segment come from the excursion described in §3, 6.6 s after the change.

The landing goto was sent after all the calls. pom z went from 1.004 m to 0.239 m, which is the ground
height: the first takeoff row in maneuver.log has z = 0.240. uavpos.log continued for 10.1 s after the
landing goto.

`maneuver.desired.pos` is None during hover because maneuver is idle (CLAUDE.md). For that reason, tracking
is measured against phynt desired.

## 5. Recorder loop period

50 Hz nominal, i.e. 20 ms. 2750 cycles. Absolute schedule: a late cycle is caught up [ÖLÇ, t_mono]:

| Measure | Value |
|---|---|
| period mean / median | 20.00 / 20.40 ms |
| period p95 / max / min | 26.48 / 39.57 / 4.12 ms |
| intervals > 1.5 × period (30 ms) | 17 |
| **missed slots** (cycle started more than one period late, `late_s > 20 ms`) | **6** |
| late_s p95 / max / last | 3.19 / 33.36 / 0.08 ms |
| `read_all` time (8 sources) mean / p95 / max | 6.80 / 12.38 / 31.01 ms |

"Missed period" is not defined in the criteria file. Two definitions are given here: intervals longer than
30 ms, and slots that started more than one period late. The schedule caught up by the end of the flight
(last late_s 0.08 ms).

**For the closed loop [HESAP]:** the 10 ms budget in Gate 1a covers only gain I/O. In this test, reading
all 8 state sources over genomix took a p95 of 12.4 ms on its own. A real 50 Hz loop needs gain I/O (p95
7.3 ms), reading the state it needs, and the QP all to fit in 20 ms. Only the ports actually needed should
be read. That read time has not been measured yet.

---

## Assumptions and limits

- One flight, one operating point: hover, Kpxy 5 ↔ 6. Behaviour with large ΔKpxy, in contact or at high
  call rates (several per cycle) was not tested.
- The latency comes from the host-over-bridge path. It is not a container measurement.
- Kixy = 0, so integrator reset (impedance_notes §1) cannot be observed in this test. It is still an open
  question.
- `fx`, `fy` are the uavpos command (`uav_input`). They are not a contact-force measurement.
