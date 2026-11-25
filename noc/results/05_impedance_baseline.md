# 05: fixed-gain impedance baseline (t05_impedance_baseline)

**Status: pre-flight error. This is not a trial against the criteria.** The flight loop never ran (0 samples): no takeoff, no contact, nothing evaluated. The criteria file was not changed.

- **Data:** `logs/noc/t05_baseline/`; code at git `9740418225232e186dd759531b8c617c986f8ae6`, run from `host`, mode `impedance`.
- **Criteria:** `noc/config/t05_impedance_baseline_criteria.json` (sha256 156742fdffcc…), not evaluated.
- **Error:** `noc.common.setup_06a.ModeError: maneuver.desired still has no position after 3.0 s; uavpos not reconnected`
- **F/T logger:** 3157 messages, 0 bad lines; stream check: not run (aborted before it).
- **RTF /stats:** start 0.8071642927570646, end 0.720602812167625.
- **Reproduce:** `.venv/bin/python -m noc.analysis.a05_impedance_baseline` (detects 0 samples).
- **Ground check (`logs/noc/t05_baseline_check/`):** error `noc.common.setup_06a.ModeError: maneuver.desired still has no position after 3.0 s; uavpos not reconnected`; F/T stream check: not run (aborted before it); 3048 F/T messages recorded.

Diagnosis and next step: `noc/results/05_preflight_diagnosis.md`.
