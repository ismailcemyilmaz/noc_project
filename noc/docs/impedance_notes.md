# Impedance notes: uavpos, phynt and uavatt services

Date: 2026-11-25.

**Sources.** The generated GenoM3 docs in this repo. The copies under `<comp>/<comp>-genom3/` are byte-identical
to these files.

| Doc | Path | Version line |
|---|---|---|
| uavpos | [`noc/docs/genom/uavpos/README.adoc`](genom/uavpos/README.adoc) | 1.3 |
| phynt | [`noc/docs/genom/phynt/README.adoc`](genom/phynt/README.adoc) | 1.2.1 |
| uavatt | [`noc/docs/genom/uavatt/README.adoc`](genom/uavatt/README.adoc) | 1.2.1 |
| maneuver | [`noc/docs/genom/maneuver/README.adoc`](genom/maneuver/README.adoc) | 2.1.1, for the `desired` port type |

A reference such as "uavpos §set_servo_gain" points to that service's section in the doc.

**Rule.** These docs are generated from the `.gen` files, so they give signatures and context: task,
ports, `Interrupts`. They contain almost no behavioural text. **"Not in the doc"** means the doc does not
answer the question. In that case the answer is not inferred from the code or guessed. A **live
observation** is marked as such; those come from host reads on 2026-11-25, with no service writes.

Values set by 06a `setup()` come from `src/06a-physical-interaction/model_hexa_fa.py` (line numbers given).

---

## 1. Gain service in uavpos

| Question | Answer | Source |
|---|---|---|
| Name and signature | `set_servo_gain(struct ::uavpos::ids::servo_s::gain_s gain)`. The struct has 6 doubles: `Kpxy`, `Kpz`, `Kvxy`, `Kvz`, `Kixy`, `Kiz`. | uavpos §set_servo_gain |
| Attribute or function? | **Attribute.** | uavpos §set_servo_gain, "(attribute)" |
| Can it be called while the servo runs? | The doc lists no context and no `Interrupts` entry. It says nothing explicit about calling it during `servo`. | uavpos §set_servo_gain |
| Does it stop the servo activity ("Interrupts")? | **No `Interrupts` entry is listed.** Compare `set_current_position`, `set_position`, `set_state` and `stop`, which all list `Interrupts servo`. Those do stop the servo, like nhfc `set_current_position` in the lab note. | uavpos §set_servo_gain vs. §set_current_position, §set_position, §set_state, §stop |
| Does it reset the integrator or other state? | **Not in the doc.** | n/a |
| When does a new gain take effect inside the running servo? | **Not in the doc.** | n/a |
| Units of the gains, and world or body frame | **Not in the doc.** The struct only has field names. For x, the logs show N/m on `uav_input` (section 2). | uavpos §set_servo_gain; 00b Q4 |
| Calling convention, observed live | `uavpos.set_servo_gain({'gain': {...6 fields...}})`, as in 06a (`model_hexa_fa.py:112`). The whole struct is passed. | 06a source |

06a `setup()` sets `Kpxy=5, Kpz=25, Kvxy=7, Kvz=18, Kixy=0, Kiz=1` (`model_hexa_fa.py:112-116`).

The other gain-related uavpos attributes are `set_saturation(sat{x, v, ix})`, `set_mass(mass)`, `set_xyradius(rxy)` and
`set_emerg(...)`. None of them lists `Interrupts`.

`t05a_gain_probe` (section 7) measures the open points by flight: whether the call works during hover,
whether the value reads back, and whether the position jumps.

**Measured in t05a** ([`05a_gain_probe.md`](../results/05a_gain_probe.md)). These are measurements, not
documented behaviour:

- `set_servo_gain` works while the servo runs. The servo did not stop.
- Every read-back equalled the command.
- The new gain is active in the servo within the set call, to within a few ms.
- In hover, uavpos applies `f = m·a_d − Kpxy·e − Kvxy·e_v` for both x and y, with residual about 3e-7 N.
- No position jump was resolved at the change.
- Integrator reset is still open: Kixy = 0 in the test.

## 2. Kpxy: one gain for x and y. Effect on Formulation B

**The doc has one gain `Kpxy` for both lateral axes, plus `Kpz`. It has no `Kpx` or `Kpy`.** The same holds for
`Kvxy` and `Kixy`. Sources: uavpos §set_servo_gain and §get_servo_parameters.

For Stage 3 Formulation B, `k = (K_x, K_y, K_z)` therefore **cannot be applied through uavpos as three
independent stiffnesses.** Through `set_servo_gain` the controller exposes two position stiffnesses,
`(K_xy, K_z)`. Writing `K_x ≠ K_y` is not possible with this interface.

The group decision must choose one of these:

- **(a)** Reduce B to `k = (K_xy, K_z)`, with 2 variables.
- **(b)** Keep 3 variables and add the equality constraint `K_x = K_y` in the QP. This is equivalent to (a).
- **(c)** Find another actuation path for an independent `K_y`.

phynt `set_af_parameters` has a per-axis `K[6]` (phynt §set_af_parameters). That is the admittance path,
which the group decision excludes from comparisons.

**Units.** The doc does not say whether `Kpxy` is in N/m or in (m/s²)/m. The logs answer it for the
x axis: in steady contact, uavpos `uav_input.thrust.x = −Kpxy·e_x − Kvxy·e_vx` with a 2e-6 N residual and no
mass factor (`noc/results/00b_diagnosis.md` Q4; `noc/config/af_on_baseline.json`). So on `uav_input` the
gain acts as N/m for x. This is a measurement, not documented behaviour. It has not been checked for y or z.

## 3. Reading the gains back

`get_servo_parameters` is an **attribute** service. It returns `servo{ sat{x,v,ix}, gain{Kpxy,Kpz,Kvxy,Kvz,Kixy,Kiz},
emerg{descent,dx,dv} }`. Source: uavpos §get_servo_parameters.

Live observation, from a read-only host call:

- The reply has the form `{'servo': {'sat': ..., 'gain': {...}, 'emerg': ...}}`.
- With 06a setup not yet run, the gains were the component defaults: `Kpxy=14, Kpz=20, Kvxy=7, Kvz=10, Kixy=0, Kiz=0`.
- **`emerg.dx` read back as 2.78e-4, not 0.05.** 2.78e-4 equals (0.05/3)², so the getter can return a
  transformed internal value.
- Whether gains read back unchanged is not in the doc. `t05a` checks it by comparing the read-back with the
  value it commanded.

## 4. Connecting uavpos.reference to maneuver/desired, and phynt as wrench observer only

| Question | Answer | Source |
|---|---|---|
| Are the port types compatible? | **Yes, by type.** `uavpos.reference (in)` and `maneuver.desired (out)` are both `struct ::or_rigid_body::state`. | uavpos §reference, maneuver §desired |
| Can the connection change while uavpos `servo` runs? | **Not in the doc.** | n/a |
| Which reference fields does uavpos use? | **Not in the doc.** | n/a |
| Current 06a wiring | `uavpos.reference ← phynt/desired` (`model_hexa_fa.py:121`) and `phynt.reference ← maneuver/desired` (`:173-175`). Admittance is in the loop. | 06a source |
| Can phynt run only the wrench observer? | `enable(enable_s{wo, af})` turns the wrench observer and the admittance filter on separately, so `af=0, wo=1` can be commanded. What phynt then publishes on `desired` is **not in the doc.** | phynt §enable |
| Does the observer need the phynt `servo` activity? | **Not in the doc.** The doc does say that task `main` (1 kHz) reads `state` and `wrench_measure` and updates `external_wrench`, while `servo` only reads `reference`. That fits an observer running outside `servo`, but the doc does not state it. | phynt §Tasks/main, §servo |
| Inputs the observer needs | `phynt.state ← pom/frame/robot` and `phynt.wrench_measure ← uavatt/wrench_measure`. The 06a `setup()` makes both connections (`:169-172`). The second one also needs the uavatt `rotor_measure` fix (CLAUDE.md, 00b). | phynt §Tasks/main, 06a source |

To be tested by flight, not part of t05a: connect `uavpos.reference ← maneuver/desired`, set
`phynt.enable(wo=1, af=0)`, and check that `phynt.external_wrench` stays valid.

## 5. set_xyradius: lateral force limit r_xy. This bounds the contact force

| Question | Answer | Source |
|---|---|---|
| Definition | `set_xyradius(double rxy)`, attribute, documented as "Maximum lateral thrust (N)". It can be read back through `get_body_parameters → body{mass, rxy}`. | uavpos §set_xyradius, §get_body_parameters |
| Value in setup_06a | **`rxy = 5.0` N.** `setup_06a.setup()` calls 06a `setup()` unchanged (`model_hexa_fa.py:110`). | 06a source, `noc/common/setup_06a.py` |
| Body frame or world frame? | **Not in the doc.** The doc says only "lateral". | n/a |
| Above r_xy: is the force clipped, or does the robot tilt? | **Not in the doc.** | n/a |
| Component default | Live observation, before setup: `rxy = 0`, `mass = 1`. | live read |

**Consequence for the contact-force bound.** If `rxy` clips the lateral thrust, the normal force uavpos
can command against the wall (world x) is bounded by `rxy`, which is 5 N in 06a. That bound depends on two
points the doc does not settle:

1. **Clip or tilt.** If uavpos tilts instead of clipping, the bound does not hold as stated.
2. **Frame.** If the limit is in the body frame, it equals the world-x bound only when roll and pitch are near 0.

This 5 N is therefore a **candidate** upper bound, not a confirmed one. The existing computed bound is
0.92 N at `Kpxy = 5`, `d0 = 0.184` m (README). That is far below 5 N, so the limit is not reached at
today's operating point.

`uav_input` carries both `thrust` (a 3-D force) and `att` (uavpos §uav_input). Whether `att` changes
when the lateral demand saturates is not in the doc.

## 6. uavatt: rotor velocity limits and saturation

| Question | Answer | Source |
|---|---|---|
| Service | `set_wlimit(double wmin, double wmax)`, attribute: "Minimum/Maximum propeller velocity". Read back through `get_geom_parameters → body{…, wmin, wmax, thrust_min[3], thrust_max[3], …}`. | uavatt §set_wlimit, §get_geom_parameters |
| Unit (Hz?) | **Not in the doc.** The doc gives no unit. `noc/common/params.py` calls them "Hz-like units". The `rotor_input.control` enum has `velocity` and `throttle` (uavatt §rotor_input) and does not fix the unit either. | n/a |
| Value in setup_06a | **`wmin = 16`, `wmax = 100`** (`model_hexa_fa.py:129`). | 06a source |
| How the wrench is scaled at the limit | **Not in the doc.** `get_servo_parameters` returns fields `ramp` and `scale` (uavatt §get_servo_parameters) with no description. `thrust_min[3]` and `thrust_max[3]` in `get_geom_parameters` are also undescribed. | n/a |

For flights, `flight.SAFETY` trips at a rotor velocity above 98 or below 18 while flying.

## 7. Flight test t05a_gain_probe

[`noc/tests/t05a_gain_probe.py`](../tests/t05a_gain_probe.py) tests the open points of sections 1 and 3 during hover, with
no contact. Its pre-registered criterion is in
[`noc/config/t05a_gain_probe_criteria.json`](../config/t05a_gain_probe_criteria.json):

- **p95 of a write plus its read-back is below 10 ms.** That leaves at least 10 ms for the QP in a 50 Hz (20 ms) cycle.

The test also records whether each read-back matches the command, and the position and `uav_input`
thrust around each change.

The 06a chain is unchanged in t05a: `uavpos.reference ← phynt/desired`, with the AF on. The test measures the
uavpos service, not the impedance-only wiring of section 4.

## 8. Writing the desired state to uavpos every control period (reference shaping)

Context: reference shaping (CLAUDE.md, group decision 2026-11-25) needs a new `(p_r, v_r, a_r)` in uavpos
every control period, for example at 50 Hz.

### A. `uavpos.set_state` (service)

| Question | Answer | Source |
|---|---|---|
| Signature | `set_state(pos, att, vel, avel, acc, aacc, jerk, snap)`, a **function**. All 8 are plain structs, **not optional**: `pos{x,y,z}`, `att{qw,qx,qy,qz}`, `vel{vx,vy,vz}`, `avel{wx,wy,wz}`, `acc{ax,ay,az}`, `aacc{awx,awy,awz}`, `jerk{jx,jy,jz}`, `snap{sx,sy,sz}`. Position, velocity and acceleration are all there, but every field must be sent. | uavpos §set_state; live `uavpos.set_state(args=True)` (2026-11-25; this returns metadata locally and sends no request) |
| Does it stop the servo? | **Yes. `Interrupts servo`.** | uavpos §set_state |
| After that, does uavpos track the written state? | **Not in the doc.** The doc says only "Set the desired state". Whether task `main` (1 kHz, updates `uav_input`) keeps controlling towards that state once `servo` has stopped is not documented. | uavpos §set_state, §Tasks/main |
| Read back | `get_reference` (**function**) returns `reference` (`or_rigid_body::state`). Whether it returns the state written by `set_state` or the port is not in the doc. | uavpos §get_reference |
| Timing | It is a request with a round trip, like `set_servo_gain`. genomix also has `send=True` and `oneway=True`, which return without waiting for completion. | genomix 1.2.1 `component.py` `__request` |

### B. Publishing the `uavpos.reference` input port from Python (genomix publisher)

| Question | Answer | Source |
|---|---|---|
| Mechanism | `pub = uavpos.reference('<name>')` opens a new port of the same type in genomixd (`server.pub(..., 'open', ...)`) and returns a `Publisher`. `pub(dict)` writes to the port; `pub.name` is the full port name. `uavpos.connect_port({'local': 'reference', 'remote': pub.name})` then makes uavpos read this port. | genomix 1.2.1 `component.py` `__partial_pub`/`__pub`, `server.py` `pub` (client source, **not the GenoM doc**) |
| Does `servo` keep running? | The only thing documented about `servo` is that it "Reads port `reference`" and "Track[s] a desired position". Publishing involves no service call that interrupts it. | uavpos §servo |
| Fields | `or_rigid_body::state`: `ts`, `intrinsic`, and the optional `pos`, `att`, `vel`, `avel`, `acc`, `aacc`, `jerk`, `snap`. In genomix, `None` encodes an unset optional. | uavpos §reference; genomix `pmt.py` |
| Can the connection change while `servo` runs? Does `servo` check how old the reference is (`e_input`)? | **Not in the doc.** `servo` declares `throws e_input` but does not say when. Today `phynt` publishes the reference at 1 kHz; this path would publish at 50 Hz. | uavpos §servo |
| Note on CLAUDE.md | "Input ports need a path argument" is genomix's **publisher** API. Calling `phynt.reference(path)` opens a port; it does not read one. | genomix `component.py` |

### C. Through maneuver (not suitable)

- `maneuver.waypoint(x, y, z, yaw, vx, vy, vz, wz, ax, ay, az, duration)` and `velocity(...)` both
  go through the planner.
- The planner runs in task `plan`. `exec` runs at 200 Hz and updates `desired`. The planner is bounded by
  the velocity, acceleration, jerk and snap limits.
- So the published `desired` is a **planned** trajectory, not the `p_r` that was written.
- In 06a, phynt also sits between maneuver and uavpos (AF).

Sources: maneuver §waypoint, §velocity, §Tasks.

### D. `phynt.set_state` (not suitable)

It interrupts phynt `servo`, and the AF stays between phynt and uavpos. That is the admittance path, which
the group decision excludes. Source: phynt §set_state.

### Choice for t05b

- **B is the default** (`--path pub`). The uavpos `servo` is not interrupted, and the phynt AF leaves the
  chain. This is the impedance-only wiring of §4.
- **A is selectable** (`--path set_state`).
- Neither path's open points are in the doc. Both are tested in `t05b --check` **on the ground** before
  any flight:
  - whether the written state reaches `get_reference`
  - whether `uav_input` keeps updating
  - the `genom_state` of uavpos

## 9. Impedance chain for t05 (static K), and phynt with af = 0

Group decision 2026-11-25 (option B). Static, QP and NMPC impedance use one chain. Only the K policy
differs.

```
maneuver (trajectory generator) -> ManeuverHold -> K policy -> reference shaping -> noc publisher -> uavpos.reference
phynt: enable(wo=1, af=0); WO only, not in the reference chain
```

- Code:
  - `noc/control/impedance_loop.py`: `ImpedanceLoop`, `ManeuverHold`, `ReferencePublisher`
  - `noc/control/k_policy.py`: `ConstantK`; QP and NMPC go here later
  - `setup_06a.after_start(m, 'impedance', reference_port=...)`
- No clamping and no safety layer. The contact behaviour comes only from the uavpos law with the K the
  policy returns.

**Why §4 does not work as written.** maneuver publishes `desired.pos` only while a motion runs. Before
the first goto, and after every goto ends, `desired` has no position. In t04 it had one for only 26 % of
the flight. A goto to the current pose executes nothing. Details: `noc/results/05_preflight_diagnosis.md`.
`ManeuverHold` therefore holds the last position, with v_d = a_d = 0, while maneuver is idle.

**Profile shape.** The maneuver doc gives a goto's inputs (target, duration) and the v/a/j/s limits
(06a: 1 / 0.8 / 5 / 25). It does not give the profile. The t04 profiles in `maneuver.log` match no
fixed rest-to-rest polynomial [HESAP]:

| goto | distance, duration | v_max / (d/T) measured | quintic | 7th order |
|---|---|---|---|---|
| takeoff z | 0.78 m, 5 s | 1.14 | 1.875 | 2.19 |
| x 0 → 1.2 | 1.2 m, 4 s | 1.26 | 1.875 | 2.19 |
| x 1.2 → 1.55 (contact) | 0.35 m, 2 s | 1.54 | 1.875 | 2.19 |
| x 1.55 → 1.2 | 0.35 m, 3 s | 1.23 | 1.875 | 2.19 |

The planner is limit-dependent, and its algorithm is not documented. So the loop does not re-implement
it: maneuver stays the generator, and the nominal reference equals the t04 one by construction.

**phynt with af = 0: what does it write to `desired`?** Measured on the ground by
`t05_impedance_baseline --check`, result in `check.json['phynt_af0_probe']`. The method:

- The loop holds the ground pose (nominal frozen), so uavpos does not follow.
- maneuver runs a 0.3 m, 2 s goto.
- Every 20 ms the probe records `maneuver.desired`, `phynt.desired` and `phynt.get_reference`, during
  the motion and for 2.5 s after it.
- Summary:
  - max |phynt.desired − maneuver.desired| at shifts of 0–10 periods (best shift = lag)
  - fraction of idle samples where phynt has a position
  - distance from the last maneuver position, and drift while idle

**Result.** Source: `logs/noc/t05_baseline_check/check.json` → `phynt_af0_probe`, 2026-11-25, code `3355308`,
host. RTF /stats 0.61–0.72. Probe: 0.3 m goto in 2 s; 225 reads at the loop period (≈ 20 ms), 101 of them during
the motion [ÖLÇÜM].

| Question | Answer |
|---|---|
| Pure pass-through while maneuver moves? | **Yes.** Best shift between `phynt.desired` and `maneuver.desired` is 0 periods. Max position difference is 2.2 mm at shift 0, against 7.8 mm at shift 1 and 48 mm at shift 10 [HESAP]. The 2.2 mm comes from reading the two ports a few ms apart: `phynt.desired.ts` equals `maneuver.desired.ts` or is 3–5 ms later, with the corresponding position. No filter dynamics are visible. |
| Delay | None beyond read timing: under one 20 ms period [HESAP]. |
| What does phynt hold when maneuver is idle? | **Nothing.** After the motion, `phynt.desired` has no position in 100 % of the idle reads (0 / 124 valid). Its `ts` freezes at the same instant as maneuver's (…769.644) [ÖLÇÜM]. `phynt.get_reference` behaves the same way. With af = 0 phynt passes the empty idle reference through. |
| phynt.log with af = 0 | Not written: `phynt.log_info` total stays 44 from `enable(af=0)` to `stop()` in the t05 flight; t04, AF on: 39 021 entries by the contact snapshot [ÖLÇÜM]. The WO keeps running: `external_wrench` valid and updating in 4400 / 4400 loop reads. |

Consequences:

- Option A (uavpos ← phynt/desired, af = 0) would have given uavpos the same empty reference while maneuver is
  idle as a direct connection to maneuver. Holding the reference has to happen in our loop (`ManeuverHold`), as
  now implemented.
- With the AF on, phynt does hold the reference (06a flights). That is why the emergency path
  `restore_06a_chain` turns the AF back on.
- For the WO the flight script records the `external_wrench` port every loop period. The analysis uses it when
  `phynt.log` is empty (`a05_impedance_baseline.wo_series`).
