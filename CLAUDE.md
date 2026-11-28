# CLAUDE.md — NOC project (TiltHex variable impedance control)

## Project
- Goal: variable impedance control for the fully-actuated TiltHex in contact with a wall.
- Optimization objective is NOT fixed yet. Current phase: measurement + infrastructure.
- Base: telekyb3 lab repo, reduced to physical interaction: `src/06a-physical-interaction/`,
  `gazebo/models/mrsim-tilthex`, `gazebo/worlds/hexa-fa-wall-world.world`. Lab assignment 06a is the baseline.
  Labs 01–05b were removed from the tree; read them with `git show b39a541:<path>`.

## Group decisions (2026-11-25)
- Only impedance mode is used. The admittance path stays in the repo but is not used for comparisons.
- Stage 3 implements two separate formulations:
  - A: linear MPC with a horizon; state K, input ΔK.
  - B: multi-axis single-step QP; k = (K_x, K_y, K_z).
- All optimization is done with acados.
- K_x, K_y, K_z are chosen separately. uavpos has only one Kpxy (`noc/docs/impedance_notes.md` §2), so
  per-axis stiffness is applied by **reference shaping**:
  - The uavpos gains stay fixed at (K̄_p, K̄_v).
  - Every control period, with the measured p and v:
    - `p_r = p + K̄_p⁻¹ K (p_d − p)`
    - `v_r = v + K̄_v⁻¹ K_v (v_d − v)`
    - `a_r = a_d`
  - The uavpos law `f_d = m a_r + K̄_p(p_r − p) + K̄_v(v_r − v) + m g z_W` then becomes
    `f_d = m a_d + K(p_d − p) + K_v(v_d − v) + m g z_W`.
  - Implementation: `noc/common/ref_shaping.py`.
  - How to write the reference: `impedance_notes.md` §8.
- Plan and gate dates: `noc/docs/roadmap_link.md`.
- acados runs on the host and reaches genomixd in the container over the Docker bridge
  (`noc/docs/acados_setup.md`). Check the env with `noc/common/acados_env.py` before building a solver.

## Paths
- Host: `~/noc-ws`  ↔  container: `/shared-workspace` (same directory, bind-mounted).
- New code goes under `noc/` (`noc/common/params.py` = single source of physical parameters).
- Logs: `logs/` (gitignored). Results/plots: `noc/results/<experiment>/`.

## Rules
- Simulation runs inside Docker. Do NOT start the simulation yourself: give the user exact
  container commands (T1/T2), then analyse the logs afterwards.
- Never touch `~/tk3lab-ws`. Never `git push`. Make one meaningful commit per finished task.
- Every experiment must be reproducible from: config file + raw logs + seed.
- Never report a computed value as a measurement. State assumptions separately.
- Do not modify `src/06a-physical-interaction/`. Flight experiments load it through
  `noc/common/setup_06a.py` and use these defaults from `noc/common/flight.py`:
  - `setup_06a.setup(m)`: 06a setup() plus `uavatt.rotor_measure <- rotorcraft/rotor_measure`.
  - `flight.goto(m, args)`: `ack=True`, non-blocking.
  - `flight.Safety`.
  Redirect `LOG_DIR` to `logs/noc/<exp>/`; 06a `stop()` otherwise overwrites `logs/06a-*`.
- Controller mode: `setup_06a.setup(m, mode)` with `'admittance'` (default, 06a chain) or `'impedance'`
  (phynt WO only, AF off, 06a gains, Kixy = 0 checked). Impedance chain (static, QP, NMPC share it;
  only the K policy differs): maneuver -> `ManeuverHold` -> K policy (`noc/control/k_policy.py`) ->
  reference shaping -> noc publisher -> uavpos.reference (`noc/control/impedance_loop.py`). Connect with
  `setup_06a.after_start(m, 'impedance', reference_port=...)` right after 06a `start()` (start re-enables
  the AF). Never connect uavpos to maneuver/desired directly. No clamping / safety layer on the contact.
  Template: `noc/tests/t05_impedance_baseline.py` (ConstantK; F/T logger in the container via
  `docker exec`; aborts only on software errors; approach = t04 approach; impedance_notes.md §9).
- WO zero in the shared runner (`noc/common/impedance_flight.py` `WoZeroGate`): `set_wo_zero` once
  |pom vel| < 0.02 m/s and |p − p_d| < 0.01 m for ≥ 2 s, at most 10 s after the planned time; the scenario clock pauses while
  waiting (meta.json `wo_zero`, `scenario` = shifted, `scenario_planned`; npz `t_scenario`; K policy on scenario time).
- New flight criteria files (after t06) define the rotor-speed criterion per phase, free flight and contact
  separately (`noc/common/criteria_rules.py`, template `noc/config/criteria_template_rotor_by_phase.json`,
  analysis `noc/analysis/rotor_phase.py`). Existing t03–t06 criteria files stay as they are.
- Reference controller/AF config: `noc/config/af_on_baseline.json` (AF-on, run t01).
- genomix from Python: read only output ports and attribute services. Input ports such as
  `phynt.reference` need a path argument; use `noc/common/telekyb_io.py`.

## Simulation time base (RTF)
- Controllers (genom, 1 kHz) and pom run on the wall clock. Gazebo runs on its own sim clock and in
  our flights ran slower than real time: RTF ≈ 0.69 in t05b (`noc/results/05b_diagnosis.md` §3.5).
  RTF from the logs of other runs: t02 0.82, t03 0.74, t04 0.66 (F/T sim stamps: 0.645). Idle sim ≈ 0.97.
- Static force results (contact force, steady errors) are not affected.
- Dynamic results (ω_n, ζ, settling time, rates per second) are interpreted together with the run's RTF:
  wall-clock ω_n ≈ RTF·√(K/m), ζ ≈ RTF·ζ_design, settling time ∝ 1/RTF.
- Every flight script records `meta.rtf.start` / `meta.rtf.end` from Gazebo `/stats`
  (`noc/common/rtf.read_rtf`, where = host|container). No threshold: record only.
- Every analysis reporting a dynamic quantity adds `noc/analysis/rtf_logs.run_rtf(log_dir, ...)`
  (recorded /stats + gyro↔optitrack estimate) next to it.
- Manual check: `noc/experiments/rtf_check.sh [N]`. /stats comes every physics step (2 ms sim), so N = 20 ≈ 40 ms.
- Do not use a host `gz` (ROS gz_tools_vendor): it is not on the container's gz-transport network and blocks.

## Known inconsistencies
- Mass: 05b (`git show b39a541:src/05b-motion-control/model_hexa_fa.py`) uses 2.3 kg (base only); 06a uses 2.72 kg (base + 6 × 0.07 kg rotors).
- Tip radius: SDF 0.04 m; plot_06a.py used 0.05 m (now fixed to 0.04).
- plot_06a.py does NOT measure contact force: it computes K_WALL × penetration (idealised spring).
- Tip centre in SDF is at body `[0.6, 0, -0.125]`; plot_06a.py EE kinematics ignore the z offset.
- Rotor tilt: SDF rotor poses ≈ 20°; uavatt/compute_G use rx=-21.2°, ry=-18.7° (unverified mapping).
- Inertia is base-link only (rotor inertia ignored).
- 06a setup() never connects uavatt `rotor_measure`. Without the fix, `wrench_measure.force` is None,
  the WO and AF are inactive and phynt.log stays empty (`noc/results/00b_diagnosis.md`).
- 06a `maneuver.goto` without `ack` blocks for the whole motion (2–5 s).
- When idle, `maneuver.desired` has all fields None, and the phynt reference has pos None with vel 0.
- `maneuver.desired` has a position only while a motion runs: None before the first goto and again after
  every goto ends (t04: valid 26 % of the flight). A goto to the current pose produces nothing.
  Never connect a controller directly to it without a hold (`05_preflight_diagnosis.md`).
- phynt with af = 0: `desired` is a pure pass-through of maneuver.desired (no lag, no hold: empty when maneuver
  is idle) and phynt.log is NOT written (log_info frozen); the WO still publishes `external_wrench`
  (impedance_notes.md §9). Record the WO from that port.
- Neither the WO `external_wrench` nor uavpos `fx` is a contact-force measurement; both are estimates.

## Tests
- `.venv/bin/python -m unittest discover -s noc/tests -t .` (host, no Docker needed).
