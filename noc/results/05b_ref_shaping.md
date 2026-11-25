# 05b: reference shaping. Status: NO FLIGHT (the pre-flight check failed)

- **Data:** `logs/noc/t05b_check/check.json` (sha256 `7cc18bb1…`) and the component logs next to it.
  `logs/noc/t05b_ref_shaping/` **does not exist.**
- **When:** 2026-11-25 12:46, run from the host, code at git `f4ba4e8`, write path `pub`.
- **Criteria:** `noc/config/t05b_ref_shaping_criteria.json`. Not changed, and **not evaluated**, because
  there is no flight data.

This file records the reason the flight did not happen. The flight analysis will replace it after the
next run.

---

## 1. What happened

The command was `--check && <flight>`. `--check` exited with code 1, so the flight never started.

| Step | Result |
|---|---|
| `setup_06a.setup`, rotor_measure live check | OK |
| Fixed uavpos gains | Read back `Kpxy 5, Kpz 25, Kvxy 7, Kvz 18, Kixy 0, Kiz 0` (before: `Kiz 1`) |
| `start()` and preflight (pom, uav_input, rotor_meas) | all OK, all fields valid |
| `uavpos.genom_state()` before writing | task `main` with activity `servo` (id 11) running; `version uavpos-1.3` |
| `PubWriter.open` → first write to the port | **ERROR** `TypeError: missing value for reference.ts.sec` |
| `stop()`, component logs copied out | OK |

The error came from the genomix client while it encoded the data. It happened **before** anything was sent
to uavpos. `uavpos.reference` was never reconnected, so the 06a chain was never changed.

## 2. Cause (code bug, not a property of the stack)

**a. Port data format.**

- The genomix `Publisher` expects data keyed by the port name: `{'reference': {...}}`.
- t05b sent the state dict without that key.
- The fake publisher used in the dry runs accepted the flat dict, so the dry runs missed the bug.

The real port metadata confirms this, checked by encoding locally with `pmt.arg2json` and sending nothing:

- the flat dict fails with this same error
- the wrapped dict encodes

**b. A second bug, which did not cause this failure.**

- genomix empties the caller's nested dicts while it encodes them.
- `fixed_gains` passed its `cmd` dict directly, so after the call `cmd` was empty. `check.json` shows
  `gains.commanded = {}`.
- The read-back comparison then ran over an empty set and passed **without checking anything**.
- The gains were still applied correctly: the read-back shows `Kiz = 0`.
- t05a is not affected, because it passes a copy.

## 3. Fix

| Change | Purpose |
|---|---|
| `PubWriter.write` sends `{'reference': data}` | fixes the port data format |
| `fixed_gains` passes a copy | the commanded gains are no longer emptied |
| The read-back check also requires that all 6 gain fields are present | an empty set can no longer pass |
| `fake_genomix`: the publisher rejects data not keyed by `reference` (the same TypeError) | the dry runs now behave like real genomix here |
| `fake_genomix`: `set_servo_gain` empties the caller's dict | same reason |
| New test: `gains.commanded` has 6 fields and equals the read-back | guards against bug b |

**Verification.** The old t05b code, run against the new fake, gives exactly the field error, in both
`--check` and the flight. With the fixed code, every dry run passes again. Full test suite: OK.

## 4. Open points

What `--check` was meant to test on the ground with the `pub` path is still untested:

- whether `connect_port` works while `servo` runs
- whether the written state reaches `get_reference`
- whether `uav_input` keeps updating

The `set_state` path has not been run either.
