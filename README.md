# Optimization-Based Variable Impedance Control of a TiltHex in Wall Contact

Course project for *Numerical Optimization for Control* at Politecnico di Milano: optimization-based
variable impedance control for a fully actuated tilted hexarotor (TiltHex) whose end-effector presses on a wall
in Gazebo (telekyb3 / GenoM3, `tk3lab` Docker image). The stiffness `K` of the impedance is the decision variable.

**Status (2026-11-28):**

- **Stage 1 (static impedance controller): done.** The t05 flight passed.
- **Stage 2 (K sweep and force model validation): static part done.** In t06, `F = K_x d0` holds within 10 % at all 5 levels. Dynamic validation is open because of the Gazebo real-time factor.
- **Stage 3 (QP): Formulation A exists offline only.** It is paused until the group decides how to continue. Formulation B is not started.
- **Stages 4–5 (NMPC, regularization / Pareto):** not started.

The detailed reports in [`noc/results/`](noc/results/) are in Turkish. This README summarizes them in English.
Verified inputs for the optimization, with sources and commits: [`README_summary.md`](noc/results/README_summary.md).

## Controller

uavpos (06a gains `Kpxy` 5, `Kpz` 25, `Kvxy` 7, `Kvz` 18, `Kixy` 0) computes

```
f_d = m a_d + K̄_p (p_d − p) + K̄_v (v_d − v) + m g z_W
```

With tracking error `e = p − p_d`, the closed loop is `m ë + K̄_v ė + K̄_p e = f_ext`. This is an impedance with
desired inertia equal to the real mass, so the external force does not have to be measured. In steady contact,
`F = K_x d0` with `d0 = x_d − x`. `Kixy` must be 0, and `setup_06a` checks that it is.

**Per-axis stiffness by reference shaping (group decision 2026-11-25).** uavpos has a single `Kpxy`, so its gains
stay fixed at `(K̄_p, K̄_v)`. Every 20 ms the loop sends it a shaped reference built from the measured `p, v`:

```
p_r = p + K̄_p⁻¹ K (p_d − p),   v_r = v + K̄_v⁻¹ K_v (v_d − v),   a_r = a_d
⇒  f_d = m a_d + K (p_d − p) + K_v (v_d − v) + m g z_W
```

`K = diag(K_x, K_y, K_z)` and `K_v` are free. The shaping is algebraic and memoryless; it is not an admittance
filter. In t06 and Formulation A, the damping follows the stiffness: `K_v = 2·0.7·sqrt(m K)`.

**Chain.** Static, QP and NMPC impedance share this chain. Only the K policy changes.

```
maneuver.desired → ManeuverHold → K policy → reference shaping → noc publisher ('noc_ref') → uavpos.reference
(nominal)          (holds last pos   (ConstantK /    (noc/common/      (genomix publisher)          → uavatt → rotorcraft
                    when idle)        ScheduledK /    ref_shaping.py)
                                      QP / NMPC)
pom (p, v) ───────────────────────────────┘          phynt: wrench observer only (enable wo=1, af=0)
```

`maneuver.desired` carries a position only while a motion runs, so uavpos is never connected to it directly.
There is no clamping and no safety layer on the contact. Flights abort only on software errors.

## Repository layout

```
noc-ws/                          (container: /shared-workspace)
├── src/06a-physical-interaction/   original lab 6a, NOT modified (loaded as a module)
├── gazebo/models/               mrsim-tilthex (lab), noc-tilthex (adds the ee_joint F/T sensor on /noc/ee_ft)
├── gazebo/worlds/               hexa-fa-wall-world (lab), noc-wall-world (loads noc-tilthex)
├── noc/common/                  params, genomix I/O, 06a setup (+ fixes), shared impedance flight runner,
│                                reference shaping, RTF, F/T parser, acados env check
├── noc/control/                 impedance loop (ManeuverHold, publisher), K policies, acados smoke test
├── noc/opt/                     Formulation A (acados OCP + numpy condensed form), offline runner 07a
├── noc/tests/                   flight scripts t00–t06, fake genomix / F/T, unit tests test_*.py
├── noc/analysis/                log readers and per-experiment analyses
├── noc/experiments/             sim_noc.sh, log_ft.sh, rtf_check.sh, host probe, paced dry run
├── noc/config/                  AF-on baseline, pre-registered criteria, 07a config
├── noc/docs/                    impedance_notes.md, acados_setup.md, roadmap_link.md
├── noc/results/                 reports (Turkish), metrics.json, plots
└── logs/                        raw logs, gitignored
```

| File | Role |
|---|---|
| [`noc/common/ref_shaping.py`](noc/common/ref_shaping.py) | `shaped_reference`: the formula above, a pure function |
| [`noc/control/impedance_loop.py`](noc/control/impedance_loop.py) | `ReferencePublisher`, `ManeuverHold`, `ImpedanceLoop.step` (one 20 ms period) |
| [`noc/control/k_policy.py`](noc/control/k_policy.py) | `ConstantK` (t05), `ScheduledK` (t06); QP / NMPC policies go here |
| [`noc/common/impedance_flight.py`](noc/common/impedance_flight.py) | `run_flight(FlightSpec)`: shared runner, reads/records, `WoZeroGate`, abort and landing paths |
| [`noc/common/setup_06a.py`](noc/common/setup_06a.py) | loads 06a, `setup(m, 'impedance')`, `after_start` (WO only, uavpos ← publisher) |
| [`noc/common/params.py`](noc/common/params.py) | single source of physical parameters (mass 2.72 kg, rotor limits 16–100 Hz, wall, tip) |
| [`noc/opt/form_a.py`](noc/opt/form_a.py) | Formulation A OCP in acados |

![Software architecture](assets/software_architecture.png)

Original lab architecture; NOC additions are under `noc/`.

## Requirements and setup

- Docker image `art/tk3lab:ionic-0.2` and the lecturers' release `r-1.3` scripts in `~/tk3lab/releases/r-1.3/scripts`.
- Host: Python 3 with [`requirements.txt`](requirements.txt) in `.venv/`. casadi 3.7.2 is pinned only because acados `dc6668f` generates code with it.

Create a launcher that mounts `~/noc-ws` as `/shared-workspace` (`~/tk3lab-ws` is not used):

```bash
cd ~/tk3lab/releases/r-1.3/scripts
sh tk3lab-load ~/tk3lab/docker-images/dimg-0.2/tk3lab-ionic-0.2.tar.gz   # once, if the image is not loaded
cp tk3lab-run tk3lab-run-noc
sed -i 's#TK3WS_DIR="${HOME}/tk3lab-ws"#TK3WS_DIR="${HOME}/noc-ws"#' tk3lab-run-noc
sh tk3lab-run-noc -g ionic -v 0.2
```

Open the noVNC desktop at <http://127.0.0.1:6080>.

Host environment, genomix client and unit tests (no Docker needed for the tests):

```bash
cd ~/noc-ws
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
docker cp tk3lab:/opt/openrobots/lib/python3.12/site-packages/genomix .venv/lib/python3.12/site-packages/
sudo ln -s ~/noc-ws /shared-workspace     # once: 06a uses container paths; load_06a checks it on host runs
.venv/bin/python -m unittest discover -s noc/tests -t .
```

**acados (host).** It is built from source at commit `dc6668f8538e49831f03a36ddf755de6e92d38ea`.
`acados_template` is an editable install (not from PyPI).

```bash
git clone https://github.com/acados/acados.git ~/acados && cd ~/acados
git checkout dc6668f8538e49831f03a36ddf755de6e92d38ea && git submodule update --recursive --init
mkdir -p build && cd build && cmake -DACADOS_WITH_QPOASES=ON .. && make -j4 install
~/noc-ws/.venv/bin/pip install -e ~/acados/interfaces/acados_template
export ACADOS_SOURCE_DIR=$HOME/acados
export LD_LIBRARY_PATH=$HOME/acados/lib:$LD_LIBRARY_PATH
cd ~/noc-ws && .venv/bin/python -m noc.common.acados_env      # lists what is missing
```

Details: [`noc/docs/acados_setup.md`](noc/docs/acados_setup.md).

## Running a flight

**Terminal 1, in the container** (noVNC desktop terminal; prompt `telekyb3`). Then press **Play** in Gazebo.

```bash
cd /shared-workspace && sh noc/experiments/sim_noc.sh                     # t04, t05, t06 (F/T sensor)
cd /shared-workspace/src/06a-physical-interaction && sh simulation.sh     # t01–t03, t05a, t05b
```

**Terminal 2, on the host.** Start only after Gazebo is up and Play is pressed. `--check` runs setup, start and
preflight without takeoff. The F/T logger is started in the container through `docker exec`; component logs are
copied out with `docker cp`. Add `--container` to run the same script inside the container instead.

```bash
cd ~/noc-ws
export GENOMIX_HOST=$(docker inspect tk3lab --format '{{.NetworkSettings.Networks.bridge.IPAddress}}'):8080
.venv/bin/python -m noc.tests.t06_k_sweep --check && .venv/bin/python -m noc.tests.t06_k_sweep
.venv/bin/python -m noc.analysis.a06_k_sweep          # writes noc/results/06_k_sweep.md and 06_k_sweep/
```

`GENOMIX_HOST` must be set in every session, because the bridge IP can change. Do not use a host `gz`.
To check the Gazebo real-time factor, run `noc/experiments/rtf_check.sh [N]`.

| Test | What it does | Sim | Analysis | Report |
|---|---|---|---|---|
| [t01](noc/tests/t01_af_on.py) | 6a contact scenario, WO and AF active | `simulation.sh` | `a01_af_on` | `01_af_on.md` |
| [t02](noc/tests/t02_live_k.py) | AF `K_x` steps in contact | `simulation.sh` | `a02_live_k` | `02_live_k.md` |
| [t03](noc/tests/t03_k_ramp.py) | AF `K_x` ramps at 10 N/m/s | `simulation.sh` | `a03_k_ramp` | `03_k_ramp.md` |
| [t04](noc/tests/t04_ft_check.py) | F/T sensor vs WO vs uavpos `fx` | `sim_noc.sh` | `a04_ft_check` | `04_ft_check.md` |
| [t05a](noc/tests/t05a_gain_probe.py) | uavpos `set_servo_gain` in flight, latency | `simulation.sh` | `a05a_gain_probe` | `05a_gain_probe.md` |
| [t05b](noc/tests/t05b_ref_shaping_probe.py) | reference shaping, `K_y` steps in hover | `simulation.sh` | `a05b_ref_shaping` | `05b_ref_shaping.md` |
| [t05](noc/tests/t05_impedance_baseline.py) | static impedance (`K = K̄`) in wall contact | `sim_noc.sh` | `a05_impedance_baseline` | `05_impedance_baseline.md` |
| [t06](noc/tests/t06_k_sweep.py) | static `K_x` sweep 4–12 N/m by reference shaping | `sim_noc.sh` | `a06_k_sweep` | `06_k_sweep.md` |
| [07a](noc/opt/run_07a.py) | Formulation A offline (acados, no Gazebo) | – | `python -m noc.opt.run_07a` | `07a_form_a_offline.md` |

Criteria are written in `noc/config/<test>_criteria.json` and committed **before** each flight. They are never
edited afterwards; changes made before the flight go into the file's `change_log`.

## Key results

Type tags: *measured (F/T)* = Gazebo force/torque sensor; *measured (log)* = logged or read-back value;
*estimate* = force from the control chain (uavpos `fx` or WO `efx`); *computed* = derived offline; *gate* = result
against pre-registered criteria.

| Result | Value | Type | Report |
|---|---|---|---|
| t05 static impedance, steady contact force | **0.911 N** vs 0.920 N predicted (−1.0 %); C1–C3 **PASS** | measured (F/T), gate | [`05_impedance_baseline.md`](noc/results/05_impedance_baseline.md) |
| t06 force at K_x = 4, 6, 8, 10, 12 N/m | 0.780, 1.079, 1.368, 1.663, 1.971 N; within 10 % of `K_x·d0_meas` at **5/5** levels (C2 PASS) | measured (F/T), gate | [`06_k_sweep.md`](noc/results/06_k_sweep.md) |
| t06 C3 rotor margin | **FAIL**: 93.4 Hz > 90 Hz in the free goto at `K = K̄`, 30 s before the sweep; ≤ 89.5 Hz during the sweep (independent of K) | measured (log), gate | [`06_diagnosis.md`](noc/results/06_diagnosis.md) |
| Pitch in contact | 3.3° (K_x = 4) → 8.2° (K_x = 12); explains why `d0` falls with K (tip does not penetrate) | measured (log) | [`06_diagnosis.md`](noc/results/06_diagnosis.md) |
| WO vs F/T in contact | WO reads 0.22–0.36 N more; zero was taken while moving → fixed by `WoZeroGate` (not yet flown) | estimate | [`06_diagnosis.md`](noc/results/06_diagnosis.md) |
| t05b reference shaping in hover | **FAIL**: ω_n ratio 0.68 / 0.66; the factor equals RTF 0.69 (plant on sim clock, controller on wall clock). Force law on the command side correct (slope 0.99, R² ≥ 0.996) | computed, gate | [`05b_diagnosis.md`](noc/results/05b_diagnosis.md) |
| t05a uavpos gain change in flight | write + read p95 7.27 ms; Gate 1a **PASS** | measured (log) | [`05a_gain_probe.md`](noc/results/05a_gain_probe.md) |
| t04 F/T check (AF, K_x = 10) | 0.616 N vs 0.613 N series model; Gate B1 **PASS** | measured (F/T) | [`04_ft_check.md`](noc/results/04_ft_check.md) |
| Contact physics | DART, rigid contact; raw F/T is ~29 Hz pulses; first impact ≈ 350 N | measured (F/T) | [`04b_impulse_origin.md`](noc/results/04b_impulse_origin.md) |
| t02 / t03 live AF K changes | steps: force jump 0.064–0.143 N (Gate A FAIL); ramps 10 N/m/s: median 0.005 N/call (Gate A2 PASS) | measured (log) | [`02_live_k.md`](noc/results/02_live_k.md), [`03_k_ramp.md`](noc/results/03_k_ramp.md) |
| Formulation A offline | acados = condensed QP to 7e-15; preview RMSE 0.158 vs 0.285 N; HPIPM 0.33 ms, qpOASES 0.15 ms per solve | computed | [`07a_form_a_offline.md`](noc/results/07a_form_a_offline.md) |

## Measurement rules

- **Contact force:** F/T normal force (world x minus the free-flight bias), aligned to simulation time, 0.5 s moving average. Raw F/T is for diagnosis only. The F/T sensor is used for validation, never in the controller.
- **Estimates:** the WO `external_wrench` and uavpos `fx` are estimates, not measurements. With `af = 0`, phynt does not write `phynt.log`, so the WO is recorded from its port.
- **RTF:** Gazebo runs at RTF 0.6–0.8, while controllers run on the wall clock. Static forces are unaffected. Dynamic results (ω_n, ζ, settling) scale with RTF, so every flight records RTF at start and end.
- **Rotor criterion:** new criteria files define the rotor-speed criterion per phase, free flight and contact separately ([`criteria_rules.py`](noc/common/criteria_rules.py)).

## Known issues and open points

- Stage 2 dynamic validation is blocked by RTF < 1. Options: headless Gazebo, or evaluation in sim time.
- The `WoZeroGate` fix has not been flown yet.
- Formulation A assumes `ξ` is constant over the horizon; the error is ≤ 3.5 % between neighbouring t06 levels. The tank's initial energy `T0` = 0.2 J is an assumption. Offset-free has not been tested with the real WO.
- The lateral command bound is `r_xy` = 5 N (uavpos `set_xyradius`), and rotor limits are 16–100 Hz. These are the physical constraints for the QP.
- Model inconsistencies (mass 2.72 vs 2.73 kg in the SDF, rotor tilt mapping, rigid DART contact) are listed in [`CLAUDE.md`](CLAUDE.md).

**Decisions for the group before Stage 3 continues:**

- force target and scenario
- Formulation B scenario (multi-axis / sliding)
- allowed K range
- K_v coupling (fixed ζ rule or decision variable)
- source of the offset-free term
- why K is chosen instead of `x_d`
- task split

## Credits and license

Course: Numerical Optimization for Control, Prof. Lorenzo Fagiano, Politecnico di Milano, 2026–27.

Team: `<TODO>`

Origin: [ismailcemyilmaz/noc_project](https://github.com/ismailcemyilmaz/noc_project). Upstream:
[gizemdogafiliz/Aerial-Robotics-FromHoverToContact](https://github.com/gizemdogafiliz/Aerial-Robotics-FromHoverToContact),
the lab work of **Gizem Doğa Filiz** on which this project is built. Labs 1–5b are in the git history
(`git show b39a541:src/<lab>/...`).

Intellectual credit for the lab design, course material, `tk3lab` Docker image and `telekyb3` belongs to:

- Dr. **Marco Tognon** and Dr. **Gianluca Corsini**, RAINBOW Team, Inria / IRISA / Université de Rennes, lecturers of *Aerial Robotics - Advanced Topics in Automation and Control Engineering* (Politecnico di Milano, 2025–26).
- The authors of [`telekyb3`](https://git.openrobots.org/projects/telekyb3) and its [GenoM3](https://www.openrobots.org/wiki/genom3) components (LAAS-CNRS, IRISA-Inria, University of Twente, University College London), in particular **Anthony Mallet** (LAAS-CNRS). No component was implemented here.
- The container launcher `tk3lab-run`, from which `tk3lab-run-noc` is derived, is by Gianluca Corsini, © 2026 IRISA (CNRS/INRIA), BSD-style license.

The wrench observer and admittance filter design follows:

> T. Tomić, C. Ott, and S. Haddadin, "External Wrench Estimation, Collision Detection, and Reflex Reaction for Flying Robots", *IEEE Trans. on Robotics*, vol. 33, no. 6, pp. 1467–1482, Dec. 2017. [DOI](https://doi.org/10.1109/TRO.2017.2750703)

> A. De Luca, A. Albu-Schäffer, S. Haddadin, and G. Hirzinger, "Collision Detection and Safe Reaction with the DLR-III Lightweight Manipulator Arm", IROS 2006. [DOI](https://doi.org/10.1109/IROS.2006.282053)

Released under the MIT License. Original lab code © 2026 Gizem Doğa Filiz; NOC project additions (`noc/`, `gazebo/models/noc-tilthex`, `gazebo/worlds/noc-wall-world.world`) © 2026 the project team. See [`LICENSE`](LICENSE).
