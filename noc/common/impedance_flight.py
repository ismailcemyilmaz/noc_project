"""
Shared flight runner for impedance experiments (t05 static K, t06 K sweep, later QP / NMPC).

Chain (setup_06a mode 'impedance', noc/control/impedance_loop.py):
    maneuver -> ManeuverHold -> K policy -> reference shaping -> noc publisher -> uavpos.reference
    phynt: WO only (af = 0). uavpos gains fixed (Kbar). No clamping, no safety layer on the contact.
An experiment gives a FlightSpec: scenario (gotos, wo_zero, windows, stop), the K policy, output
names. Everything else is here.

Per 20 ms period (timing fix after t05, 05_impedance_baseline.md "Impedance loop"):
  1. scheduled actions (gotos with ack -> never blocking, window / verify events), on scenario time
  2. loop step: pom read, maneuver read, K policy (scenario time), shaping, publisher write
     2b. WO zero (WoZeroGate, after 06_diagnosis.md section 4): from the planned time, set_wo_zero (ack) is
         called once |pom vel| < 0.02 m/s and |p - p_d| < 0.01 m have held for 2 s, at most 10 s late ('timeout'). While it waits the
         scenario clock pauses, so everything after the zero moves by the wait (meta.wo_zero.shift_s; meta.scenario
         is the shifted one, meta.scenario_planned the given one; npz t_nominal = loop time, t_scenario).
  3. fast reads, every period: phynt.external_wrench (WO; the QP will use it)
  4. slow reads, round robin, each source at SLOW_HZ: uav_input, rotor_meas, phynt_ref, phynt_des,
     wrench_meas, uavpos_ref (held between reads, '<src>.fresh' marks the period it was read)
  5. F/T tail poll at SLOW_HZ (monitoring only; the analysis reads ft.log)
  6. checks (pending sources, software trips, Safety signals recorded only), record, print, sleep
Every part is timed and recorded as timing.* / loop.*_s. No live window statistics.

Aborts ONLY on software errors: loop pom / maneuver read or publisher write error, a read error of a
non-pending source, uav_input stale > STALE_S, a pending source not ready. Then:
 - publisher still writable: retreat + land through the loop;
 - publisher / pom broken or an exception: 06a chain restored (AF on, uavpos <- phynt/desired),
   blocking maneuver retreat + land, then 06a stop().
"""

import dataclasses
import json
import math
import os
import subprocess
import time
import traceback
from typing import Callable, Optional

import numpy as np

from noc.common import flight
from noc.common import ft_log
from noc.common import rtf as rtf_mod
from noc.common import setup_06a
from noc.common import telekyb_io as io
from noc.common.flight import SAFETY, Safety, components, jdump, git_rev, snapshot, make_ev
from noc.control.impedance_loop import ImpedanceLoop, ManeuverHold, ReferencePublisher
from noc.control.k_policy import ConstantK
from noc.tests.t02_live_k import check_contact_x
from noc.tests.t03_k_ramp import Pending, classify_preflight, PENDING_SOURCES
from noc.tests.t04_ft_check import FtLogger

REPO = setup_06a.REPO
LOG_FT_SH = 'noc/experiments/log_ft.sh'
FT_NAME = 'ft.log'
MODE = 'impedance'
DT = 0.02
STALE_S = 0.5               # uav_input.ts not advancing for this long -> connection lost (software abort)
SLOW_HZ = 10.0
FAST_SOURCES = ('ext_wrench',)
SLOW_SOURCES = ('uav_input', 'rotor_meas', 'phynt_ref', 'phynt_des', 'wrench_meas', 'uavpos_ref')
TIMING_KEYS = ('sched_s', 'fast_read_s', 'slow_read_s', 'ft_poll_s', 'checks_s', 'record_prev_s', 'print_s',
               'work_s', 'sleep_s')


# ---------------------------------------------------------------- F/T logger in the container
class DockerFtLogger(FtLogger):
    """log_ft.sh inside the container, started from the host. `setsid -w` puts it in its own
    session (pgid written to <ft.log>.pid) and keeps the docker client attached; stop() sends
    TERM, then after 1 s KILL, to that process group inside the container (log_ft.sh's own
    'trap kill 0' left its shell alive in a live test), then reaps the client.
    Read-only for the simulation."""

    def __init__(self, path, container='tk3lab', run=subprocess.run, ws=setup_06a.CONTAINER_WS):
        rel = os.path.relpath(path, REPO)
        if rel.startswith('..'):
            raise ValueError(f'{path} is not under {REPO} (bind mount {ws})')
        cpath = f'{ws}/{rel}'
        self.pidfile = cpath + '.pid'
        self.container, self.run = container, run
        cmd = ['docker', 'exec', container, 'setsid', '-w', 'sh', '-c',
               f'echo $$ > {self.pidfile}; exec sh {ws}/{LOG_FT_SH} {cpath}']
        super().__init__(path, cmd)
        self.info['container_path'] = cpath

    def stop(self):
        if self.proc is None:
            return
        alive = self.proc.poll() is None
        try:
            r = self.run(['docker', 'exec', self.container, 'sh', '-c',
                          f'pg=$(cat {self.pidfile}); kill -TERM -$pg 2>/dev/null; sleep 1; '
                          f'kill -KILL -$pg 2>/dev/null; rm -f {self.pidfile}'],
                         capture_output=True, text=True, timeout=15)
            self.info['remote_kill_rc'] = r.returncode
        except (OSError, subprocess.SubprocessError) as e:
            self.info['remote_kill_rc'] = f'{type(e).__name__}: {e}'
        super().stop()
        self.info['alive_at_stop'] = alive


def make_ft_logger(path, where):
    return DockerFtLogger(path) if where == 'host' else FtLogger(path, ['sh', os.path.join(REPO, LOG_FT_SH), path])


# ---------------------------------------------------------------- chain helpers
def sources_for(phynt):
    """Monitoring sources (pom and maneuver.desired are read by the loop itself)."""
    s = flight.all_sources(phynt)
    for k in ('pom', 'man_des'):
        s.pop(k, None)
    s['uavpos_ref'] = ('uavpos', setup_06a.read_uavpos_get_reference, io.RB_FIELDS)
    return s


def kbar(gains):
    return (np.array([gains['Kpxy'], gains['Kpxy'], gains['Kpz']], float),
            np.array([gains['Kvxy'], gains['Kvxy'], gains['Kvz']], float))


def build_loop(m, gains, policy=None):
    """Impedance loop on our publisher; nominal = maneuver held at the current pose.
    policy None -> ConstantK (K = Kbar)."""
    p0 = np.asarray(io.read_pom(m.pom)[0]['pos'], float)
    Kbar_p, Kbar_v = kbar(gains)
    writer = ReferencePublisher(m.uavpos)
    writer.open()
    nominal = ManeuverHold(m.maneuver, p0)
    policy = ConstantK.from_uavpos_gains(gains) if policy is None else policy
    loop = ImpedanceLoop(m.pom, nominal, policy, Kbar_p, Kbar_v, writer)
    return loop, writer, nominal


def connect_chain(m, loop, writer):
    """First write (valid data on the port), then uavpos.reference <- publisher, read back."""
    first = loop.step(0.0)
    if first['error']:
        raise setup_06a.ModeError(f'first loop step: {first["error"]}', {'first_step': first['error']})
    return setup_06a.after_start(m, MODE, reference_port=writer.port, expected_pos=first['p_r'])


def restore_06a_chain(m):
    """Emergency path: back to the 06a chain that flew t01-t04 (AF on, uavpos <- phynt/desired)."""
    rep = {}
    for name, fn in (('phynt.enable af+wo', lambda: m.phynt.enable(enable={'wo': True, 'af': True})),
                     ('uavpos.reference <- phynt/desired',
                      lambda: m.uavpos.connect_port({'local': 'reference', 'remote': setup_06a.REF_ADMITTANCE}))):
        try:
            rep[name] = repr(fn())[:200]
        except Exception as e:      # recorded; the landing is still attempted
            rep[name] = f'ERROR {type(e).__name__}: {e}'
    return rep


def retreat_args(p):
    xr = float(p[0] - SAFETY['retreat_dx']) if p[0] > 1.0 else float(p[0])
    return (xr, float(p[1]), float(p[2]), 0, SAFETY['retreat_s']), (xr, float(p[1]), 0.0, 0, SAFETY['land_s'])


def safe_land(m, ev, meta):
    """After an exception: if airborne, restore the 06a chain and land with maneuver (blocking)
    before 06a stop() cuts the rotors. Failures are recorded, never raised."""
    try:
        z = io.read_pom(m.pom)[0]['pos'][2]
        meta['safe_land'] = dict(z=float(z))
        if np.isfinite(z) and z > SAFETY['z_fly']:
            meta['safe_land']['restore'] = restore_06a_chain(m)
            flight.retreat(m, ev, -1.0)
            meta['safe_land']['done'] = True
    except Exception as e:
        meta['safe_land'] = {'error': f'{type(e).__name__}: {e}'}


def parse_scenario(sc):
    return dict(gotos=[(float(g['t']), tuple(float(x) for x in g['args'][:3]) + (0, float(g['args'][4])))
                       for g in sc['gotos']],
                wo_zero=(float(sc['wo_zero'][0]), float(sc['wo_zero'][1])),
                windows={k: (float(a), float(b)) for k, (a, b) in sc['windows'].items()},
                tf=float(sc['stop']))


WO_ZERO_V_MAX = 0.02        # m/s: |pom vel| below this counts as still
WO_ZERO_E_MAX = 0.01        # m: |p - p_d| below this counts as settled (p = pom, p_d = held nominal)
WO_ZERO_STILL_S = 2.0       # s: required continuous stillness before set_wo_zero
WO_ZERO_MAX_WAIT_S = 10.0   # s: after the planned time, call anyway (condition 'timeout')


class WoZeroGate:
    """Decides when set_wo_zero is called: at the first loop time t >= t_planned at which
    BOTH |pom vel| < v_max AND |p - p_d| < e_max have held continuously for still_s (the still
    interval may start before t_planned); if that does not happen by t_planned + max_wait_s, it is
    called anyway ('timeout'). p = pom position, p_d = nominal position held by the loop (ManeuverHold).
    Times are loop nominal times (ts); a stalled period makes the wall span longer, never shorter.
    An invalid / non-finite velocity or position error breaks the still interval.
    e_max added after the review of 06_diagnosis.md section 4: the zero windows of t05 / t06 had a mean
    v_x of 0.013 / 0.010 m/s (below v_max) while e_x was still +-0.03 m."""

    def __init__(self, t_planned, duration=2.0, v_max=WO_ZERO_V_MAX, still_s=WO_ZERO_STILL_S,
                 max_wait_s=WO_ZERO_MAX_WAIT_S, e_max=WO_ZERO_E_MAX):
        self.t_planned, self.v_max, self.still_s, self.max_wait_s = float(t_planned), v_max, still_s, max_wait_s
        self.e_max = e_max
        self.duration = float(duration)
        self.still_since = None
        self.during = dict(speed_max=None, err_max=None, n=0)   # over the zero acquisition [t_call, t_call + duration]
        self.v_max_wait = 0.0           # max |v| seen from t_planned until the decision
        self.e_max_wait = 0.0           # max |p - p_d| seen from t_planned until the decision
        self.n_wait = 0
        self.decision = None

    @staticmethod
    def _norm(x):
        a = np.asarray(x, float)
        return float(np.linalg.norm(a)) if a.shape == (3,) and np.all(np.isfinite(a)) else math.nan

    def update(self, t, vel, pos_err):
        """Feed one period (vel = pom velocity, pos_err = p - p_d); returns the decision dict once
        (when the call must be made), else None."""
        speed, err = self._norm(vel), self._norm(pos_err)
        fin = lambda x: x if math.isfinite(x) else math.inf
        if self.decision is not None:
            if t <= self.decision['t_call'] + self.duration + 1e-9:
                d = self.during
                d['speed_max'] = fin(speed) if d['speed_max'] is None else max(d['speed_max'], fin(speed))
                d['err_max'] = fin(err) if d['err_max'] is None else max(d['err_max'], fin(err))
                d['n'] += 1
            return None
        if math.isfinite(speed) and speed < self.v_max and math.isfinite(err) and err < self.e_max:
            if self.still_since is None:
                self.still_since = t
        else:
            self.still_since = None
        if t < self.t_planned - 1e-9:
            return None
        self.n_wait += 1
        self.v_max_wait = max(self.v_max_wait, fin(speed))
        self.e_max_wait = max(self.e_max_wait, fin(err))
        still_for = 0.0 if self.still_since is None else t - self.still_since
        if self.still_since is not None and still_for >= self.still_s - 1e-9:
            cond = 'still'
        elif t >= self.t_planned + self.max_wait_s - 1e-9:
            cond = 'timeout'
        else:
            return None
        self.decision = dict(condition=cond, t_planned=self.t_planned, t_call=float(t),
                             waited_s=float(t - self.t_planned), still_for_s=float(still_for),
                             still_since=None if self.still_since is None else float(self.still_since),
                             speed_at_call=None if not math.isfinite(speed) else speed,
                             speed_max_while_waiting=None if not math.isfinite(self.v_max_wait) else self.v_max_wait,
                             err_at_call=None if not math.isfinite(err) else err,
                             err_max_while_waiting=None if not math.isfinite(self.e_max_wait) else self.e_max_wait,
                             n_periods_waiting=self.n_wait)
        return self.decision

    def describe(self):
        fin = lambda x: None if x is None or not math.isfinite(x) else x
        return dict(rule=f'|pom vel| < {self.v_max} m/s AND |p - p_d| < {self.e_max} m continuously for >= '
                         f'{self.still_s} s (interval may start before the planned time); else call at planned + '
                         f'{self.max_wait_s} s',
                    v_max_m_s=self.v_max, e_max_m=self.e_max, still_s=self.still_s, max_wait_s=self.max_wait_s,
                    pos_err='p - p_d, p = pom robot pos, p_d = loop.p_d (nominal held by ManeuverHold)',
                    clock='loop nominal time t_nominal', decision=self.decision,
                    during_zero=dict(window=f'[t_call, t_call + {self.duration}] s',
                                     speed_max_m_s=fin(self.during['speed_max']),
                                     err_max_m=fin(self.during['err_max']),
                                     n_periods=self.during['n']))


def shift_scenario(scenario, t_from, shift):
    """Scenario with every time > t_from moved by +shift (gotos, windows, stop). The runner pauses
    its scenario clock while it waits for stillness, so in loop time everything after the planned
    set_wo_zero happens `shift` later."""
    sc = json.loads(json.dumps(scenario))
    mv = (lambda t: float(t) + shift if float(t) > t_from + 1e-9 else float(t))
    for g in sc['gotos']:
        g['t'] = mv(g['t'])
    sc['windows'] = {k: [mv(a), mv(b)] for k, (a, b) in sc['windows'].items()}
    sc['wo_zero'] = [float(sc['wo_zero'][0]) + shift, float(sc['wo_zero'][1])]
    sc['stop'] = mv(sc['stop'])
    return sc


def slow_slot(j, n_slots):
    """Cycle slot (i % n_slots) at which slow source j is read."""
    return j % n_slots


# ---------------------------------------------------------------- flight
@dataclasses.dataclass
class FlightSpec:
    name: str
    out_dir: str
    npz_name: str
    criteria_file: str
    criteria_raw: dict
    scenario: dict
    make_policy: Callable = None          # gains -> KPolicy; None -> ConstantK
    verify_at: dict = dataclasses.field(default_factory=dict)
    extra_meta: dict = dataclasses.field(default_factory=dict)
    pace: bool = True
    ft_wait_s: float = 5.0
    ft_min_msgs: int = 50
    dt: float = DT
    stale_s: float = STALE_S
    slow_hz: float = SLOW_HZ
    finalize: Callable = None             # (meta, events) -> None, called before meta.json is written
    wo_zero_v_max: float = WO_ZERO_V_MAX
    wo_zero_still_s: float = WO_ZERO_STILL_S
    wo_zero_max_wait_s: float = WO_ZERO_MAX_WAIT_S
    wo_zero_e_max: float = WO_ZERO_E_MAX


def run_flight(spec: FlightSpec, load=setup_06a.load_06a, where='container', host=None,
               make_logger=make_ft_logger, fetch_logs=flight.fetch_container_logs, read_rtf=rtf_mod.read_rtf,
               clock=time.time, mono=time.monotonic, perf=time.perf_counter, sleep=time.sleep):
    out_dir, DT_ = spec.out_dir, spec.dt
    os.makedirs(out_dir, exist_ok=True)
    sc = parse_scenario(spec.scenario)
    n_slots = max(1, int(round(1.0 / (spec.slow_hz * DT_))))
    meta = dict(experiment=spec.name, git_rev=git_rev(), where=where, genomix_host=host, mode=MODE,
                criteria_file=spec.criteria_file, criteria=spec.criteria_raw, scenario=spec.scenario,
                dt=DT_, stale_s=spec.stale_s,
                chain='maneuver -> ManeuverHold -> K policy -> ref shaping -> noc publisher -> uavpos.reference; '
                      'phynt WO only (af=0)',
                read_schedule=dict(every_period=['pom (loop)', 'maneuver.desired (loop)', *FAST_SOURCES],
                                   slow=list(SLOW_SOURCES), slow_hz=spec.slow_hz, slow_slots=n_slots,
                                   ft_tail_poll_hz=spec.slow_hz),
                abort_policy='software errors only (loop read/write error, read error of a non-pending source, '
                             'uav_input stale > stale_s, pending source not ready); Safety signals recorded, '
                             'never trip',
                wo_record='phynt.external_wrench port read every loop period (npz ext_wrench.*); phynt.log is not '
                          'written with af=0 (impedance_notes.md section 9)',
                model_06a=setup_06a.MODEL_06A, model=ft_log.model_info(),
                safety_signals_cfg=SAFETY, safety_version=flight.SAFETY_VERSION,
                goto_mode='ack=True (flight.goto); set_wo_zero ack=True, called by WoZeroGate (meta.wo_zero)',
                scenario_planned=spec.scenario,
                scenario_clock_note='scenario = planned scenario with every time after the planned set_wo_zero moved by '
                              'wo_zero.shift_s (loop time t_nominal); the scenario clock (t_scenario, also the K '
                              'policy time) pauses while the runner waits for stillness',
                pending_sources=list(PENDING_SOURCES), ft_wait_s=spec.ft_wait_s, ft_min_msgs=spec.ft_min_msgs,
                seed=None, seed_note='no RNG in this script; simulator has no recorded seed',
                started_unix=clock(), abort=None, verify={},
                rtf=dict(note='Gazebo /stats at start and end (noc/common/rtf.py); recorded only. Controllers run '
                              'on the wall clock: dynamic results scale with RTF, static forces do not.',
                         start=read_rtf(where)),
                **spec.extra_meta)
    lg = make_logger(os.path.join(out_dir, FT_NAME), where)
    lg.start()
    m = load(out_dir, host) if host else load(out_dir)
    comps, sources = components(m), sources_for(m.phynt)
    fast = {k: sources[k] for k in FAST_SOURCES}
    slow = [(k, sources[k]) for k in SLOW_SOURCES]
    meta['sources'] = io.describe_sources(sources)
    rec = io.Recorder()
    events, snaps = [], {}
    ev = make_ev(events)
    safety = Safety(SAFETY)
    pend = Pending()
    error = None
    err_counts, pend_counts, all_counts = {}, {}, {}
    landed = False
    gate, shift_n = None, 0
    try:
        check_contact_x(m)
        w0 = clock(); meta['setup_06a'] = setup_06a.setup(m, MODE); ev('setup', -1.0, w0, clock())
        w0 = clock(); m.start(); ev('start', -1.0, w0, clock())
        meta['ft_stream'] = lg.wait_stream(spec.ft_min_msgs, spec.ft_wait_s)
        print(f'[ft] stream check: {meta["ft_stream"]}', flush=True)
        if not meta['ft_stream']['ok']:
            raise RuntimeError(f'F/T stream: {meta["ft_stream"]["n"]} msgs < {spec.ft_min_msgs} within '
                               f'{spec.ft_wait_s} s (logger exit {meta["ft_stream"]["logger_exit"]}); no takeoff')
        gains = meta['setup_06a']['gains_after_setup']['read_back']
        policy = None if spec.make_policy is None else spec.make_policy(gains)
        loop, writer, nominal = build_loop(m, gains, policy)
        meta['policy'] = loop.policy.describe()
        w0 = clock()
        try:
            meta['after_start'] = connect_chain(m, loop, writer)
        except setup_06a.ModeError as e:
            meta['after_start'] = dict(e.report, refused=str(e))
            raise RuntimeError(f'impedance chain not established, no takeoff: {e}') from e
        finally:
            ev('after_start (publisher connected)', -1.0, w0, clock())
        meta['preflight'] = io.preflight(comps, sources)
        bad = classify_preflight(meta['preflight'])
        jdump(meta['preflight'], 'preflight.json', out_dir)
        if bad:
            raise RuntimeError(f'preflight failed for non-pending sources {bad}; no takeoff')
        pend.seed(meta['preflight'])
        snaps['after_start'] = snapshot(m, 'after_start', 0.0)

        # held samples of every monitoring source (slow ones are refreshed round robin)
        held = {k: io.invalid_sample(f) for k, (_, _, f) in sources.items()}
        for k, e in meta['preflight'].items():
            if e.get('ok') and k in held:
                try:
                    held[k] = sources[k][1](comps[sources[k][0]])
                except Exception:
                    pass
        p0 = io.read_pom(m.pom)[0]['pos']
        seg = (np.asarray(p0, float), np.asarray(p0, float))
        gotos, windows = list(sc['gotos']), sc['windows']
        N = int(round(sc['tf'] / DT_))
        gate = WoZeroGate(sc['wo_zero'][0], sc['wo_zero'][1], spec.wo_zero_v_max, spec.wo_zero_still_s,
                          spec.wo_zero_max_wait_s, spec.wo_zero_e_max)
        N_max = N + int(math.ceil(spec.wo_zero_max_wait_s / DT_)) + 2
        shift_n = 0                               # periods the scenario clock paused for the WO zero
        wo_done, gi = False, 0
        win_state = {k: 0 for k in windows}       # 0 not started, 1 started, 2 ended
        verify_pending = dict(spec.verify_at)
        last_ui_ts, last_ui_change = math.nan, clock()
        abort_land = None
        record_prev_s, last_ft = 0.0, (math.nan,) * len(ft_log.COLS)
        t0 = clock()
        for i in range(N_max):
            if i - shift_n >= N:
                break
            ts = i * DT_                          # loop time (t_nominal)
            t_sc = (i - shift_n) * DT_            # scenario time (paused while waiting for the WO zero)
            c0 = perf()
            # 1. scheduled actions (all non-blocking); set_wo_zero is called after the loop step (WoZeroGate)
            if abort_land is None:
                if gi < len(gotos) and t_sc >= gotos[gi][0]:
                    args = gotos[gi][1]
                    w0 = clock(); r = flight.goto(m, args)
                    ev('maneuver.goto(ack)', ts, w0, clock(), {'args': list(args), 'reply': repr(r)[:200],
                                                                't_scenario': t_sc})
                    if pend.goto_wall is None:
                        pend.goto_wall = w0
                    seg = (seg[1], np.array(args[:3], float))
                    gi += 1
            else:
                if not abort_land['land_sent'] and ts >= abort_land['t'] + SAFETY['retreat_s']:
                    w0 = clock(); flight.goto(m, abort_land['land_args'])
                    ev('ABORT land goto', ts, w0, clock(), {'args': list(abort_land['land_args'])})
                    abort_land['land_sent'] = True
                if ts >= abort_land['end']:
                    landed = True
                    break
            for name, (a, b) in windows.items():
                if win_state[name] == 0 and t_sc >= a:
                    w1 = clock(); ev(f'window {name} start', ts, w1, w1); win_state[name] = 1
                elif win_state[name] == 1 and t_sc >= b:
                    w1 = clock(); ev(f'window {name} end', ts, w1, w1); win_state[name] = 2
            for lbl, t_v in list(verify_pending.items()):
                if t_sc >= t_v:
                    w0 = clock()
                    try:
                        meta['verify'][lbl] = setup_06a.verify_chain(m, None, writer.last[0])
                    except Exception as e:   # recorded; the flight goes on
                        meta['verify'][lbl] = {'error': f'{type(e).__name__}: {e}'}
                    ev(f'verify_chain {lbl}', ts, w0, clock())
                    del verify_pending[lbl]
            sched_s = perf() - c0
            # 2. impedance loop (the K policy runs on scenario time)
            lo = loop.step(t_sc)
            t_wall = clock()
            # 2b. WO zero on stillness (pom velocity of this period)
            pos_err = np.asarray(lo['pom'][0]['pos'], float) - np.asarray(lo['p_d'], float)
            dec = gate.update(ts, lo['pom'][0]['vel'], pos_err) if (abort_land is None or wo_done) else None
            if abort_land is None and not wo_done:
                pz = perf()
                if dec is not None:
                    w0 = clock(); r = m.phynt.set_wo_zero(duration=sc['wo_zero'][1], ack=True)
                    ev('phynt.set_wo_zero(ack)', ts, w0, clock(), {'reply': repr(r)[:200], 't_scenario': t_sc,
                                                                    'condition': dec['condition'],
                                                                    'waited_s': dec['waited_s']})
                    print(f"[wo_zero] {dec['condition']}: waited {dec['waited_s']:.2f} s, still for "
                          f"{dec['still_for_s']:.2f} s, |v| at call {dec['speed_at_call']}", flush=True)
                    wo_done = True
                elif ts >= sc['wo_zero'][0] - 1e-9:
                    shift_n += 1                  # scenario clock pauses for the next period
                sched_s += perf() - pz
            # 3. fast reads
            p1 = perf()
            errors = {k: '' for k in sources}
            fresh = {k: False for k in sources}
            for k, (comp, reader, fields) in fast.items():
                held[k], errors[k], fresh[k] = _read(k, comps[comp], reader, fields, all_counts)
            fast_s = perf() - p1
            # 4. slow reads, round robin
            p2 = perf()
            for j, (k, (comp, reader, fields)) in enumerate(slow):
                if i % n_slots == slow_slot(j, n_slots):
                    held[k], errors[k], fresh[k] = _read(k, comps[comp], reader, fields, all_counts)
            slow_s = perf() - p2
            # 5. F/T tail (monitoring)
            p3 = perf()
            if i % n_slots == 0:
                lg.tail.poll()
                if lg.tail.n:
                    last_ft = lg.tail.rows[-1]
            ft_s = perf() - p3
            # 6. checks
            p4 = perf()
            row = dict(held)
            row['pom'] = lo['pom']
            row['man_des'] = nominal.last_sample or io.invalid_sample(io.RB_FIELDS)
            for s_, e in errors.items():
                if e:
                    tgt = pend_counts if pend.is_pending(s_) else err_counts
                    tgt[s_] = tgt.get(s_, 0) + 1
            pend_flags = {s_: pend.is_pending(s_) for s_ in PENDING_SOURCES}
            pend_trip = pend.update(row, errors, clock())
            _, sig = safety.check(row, wo_done, seg)      # recorded only
            trips = [f'read error {s_}: {e}' for s_, e in errors.items() if e and not pend.is_pending(s_)]
            if lo['error']:
                err_counts['loop'] = err_counts.get('loop', 0) + 1
                trips.append(f'loop: {lo["error"]}')
            ui_ts = row['uav_input'][0]['ts']
            if np.isfinite(ui_ts) and ui_ts != last_ui_ts:
                last_ui_ts, last_ui_change = ui_ts, clock()
            if clock() - last_ui_change > spec.stale_s:
                trips.append(f'uav_input.ts stale for {clock() - last_ui_change:.2f} s (connection lost)')
            if pend_trip is not None:
                trips.append(pend_trip)
            checks_s = perf() - p4
            # 7. record
            p5 = perf()
            rec.add_scalar('i', i)
            rec.add_scalar('t_nominal', ts)
            rec.add_scalar('t_scenario', t_sc)
            rec.add_scalar('t_wall', t_wall)
            rec.add_scalar('t_mono', mono())
            rec.add_scalar('late_s', (t_wall - t0) - ts)
            rec.add_scalar('loop.t_start_mono', lo['t_start_mono'])
            rec.add_scalar('loop.period_s', math.nan if lo['period_s'] is None else lo['period_s'])
            for k in ('read_pom_s', 'nominal_s', 'policy_s', 'shaping_s', 'write_s'):
                rec.add_scalar(f'loop.{k}', lo.get(k, math.nan))
            rec.add_scalar('loop.error', lo['error'] or '')
            rec.add_scalar('loop.nominal_live', bool(lo['nominal_live']))
            for k in ('p_d', 'v_d', 'a_d', 'K', 'K_v', 'p_r', 'v_r', 'a_r'):
                rec.add_scalar(f'loop.{k}', np.asarray(lo[k], float))
            rec.add_scalar('read_s', fast_s + slow_s)
            rec.add_scalar('goto_idx', gi)
            rec.add_scalar('ft.n', lg.tail.n)
            for c, v in zip(ft_log.COLS, last_ft):
                rec.add_scalar(f'ft.last.{c}', v)
            for s_, v in pend_flags.items():
                rec.add_scalar(f'pending.{s_}', v)
            for k, v in sig.items():
                rec.add_scalar(f'safety.{k}', v)
            for src, sample in row.items():
                rec.add(src, sample)
                rec.add_scalar(f'{src}.error', errors.get(src, ''))
                rec.add_scalar(f'{src}.fresh', bool(fresh.get(src, src in ('pom', 'man_des'))))
            for k, v in (('sched_s', sched_s), ('fast_read_s', fast_s), ('slow_read_s', slow_s), ('ft_poll_s', ft_s),
                         ('checks_s', checks_s), ('record_prev_s', record_prev_s)):
                rec.add_scalar(f'timing.{k}', v)
            record_prev_s = perf() - p5
            # 8. print
            p6 = perf()
            if i % 50 == 0:
                p = row['pom'][0]['pos']; f = row['ext_wrench'][0]['force']
                print(f"t {ts:5.1f} pos [{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}] x_d {lo['p_d'][0]:.3f} "
                      f"live {int(lo['nominal_live'])} d {lo['p_d'][0] - p[0]:+.3f} K {np.round(lo['K'], 3).tolist()} "
                      f"f_ext [{f[0]:.2f} {f[1]:.2f} {f[2]:.2f}] ft_fx {last_ft[2]:+.3f} "
                      f"w [{sig['w_min']:.1f},{sig['w_max']:.1f}] late {(t_wall - t0) - ts:.3f}", flush=True)
            print_s = perf() - p6
            rec.add_scalar('timing.print_s', print_s)
            work_s = perf() - c0
            rec.add_scalar('timing.work_s', work_s)

            if trips and meta['abort'] is None:
                meta['abort'] = dict(t_nominal=ts, t_wall=t_wall, reasons=trips,
                                     signals={k: (None if isinstance(v, float) and math.isnan(v) else v)
                                              for k, v in sig.items()})
                rec.add_scalar('timing.sleep_s', 0.0)
                if lo['error'] or not lo['written']:
                    print(f'[ABORT software error] t={ts:.2f}: {trips} -> 06a chain, retreat, land, stop()', flush=True)
                    meta['restore'] = restore_06a_chain(m)
                    flight.retreat(m, ev, ts)
                    landed = True
                    break
                print(f'[ABORT software error] t={ts:.2f}: {trips} -> retreat + land through the loop', flush=True)
                r_args, l_args = retreat_args(lo['pom'][0]['pos'])
                w0 = clock(); flight.goto(m, r_args)
                ev('ABORT retreat goto', ts, w0, clock(), {'args': list(r_args)})
                abort_land = dict(t=ts, land_args=l_args, land_sent=False,
                                  end=ts + SAFETY['retreat_s'] + SAFETY['land_s'] + 1.0)
                continue

            p7 = perf()
            if spec.pace:
                target = (i + 1) * DT_
                elapsed = clock() - t0
                if target > elapsed:
                    sleep(target - elapsed)
            rec.add_scalar('timing.sleep_s', perf() - p7)
        landed = True
        try:
            meta['verify']['before_stop'] = setup_06a.verify_chain(m, None, writer.last[0])
        except Exception as e:
            meta['verify']['before_stop'] = {'error': f'{type(e).__name__}: {e}'}
        snaps['before_stop'] = snapshot(m, 'before_stop', sc['tf'] + shift_n * DT_)
    except BaseException as e:
        error = ''.join(traceback.format_exception(type(e), e, e.__traceback__))
        raise
    finally:
        try:
            if not landed:
                safe_land(m, ev, meta)
        finally:
            try:
                w0 = clock(); m.stop(); ev('stop', -1.0, w0, clock())
            finally:
                lg.stop()
                if where == 'host':
                    meta['container_logs'] = fetch_logs(out_dir)
                meta['rtf']['end'] = read_rtf(where)
                meta['ft_logger'] = lg.info
                meta['finished_unix'] = clock()
                meta['error'] = error
                meta['read_error_counts'] = err_counts
                meta['read_error_counts_pending'] = pend_counts
                meta['read_error_counts_all'] = all_counts
                meta['pending'] = pend.summary()
                if gate is not None:
                    shift = shift_n * DT_ if wo_done else None
                    meta['wo_zero'] = dict(gate.describe(), called=wo_done, shift_s=shift,
                                           condition=gate.decision['condition'] if wo_done else None)
                    if not wo_done:
                        meta['wo_zero']['not_called'] = ('abort or end of flight before the gate decided; scenario '
                                                         f'clock paused {shift_n * DT_:.2f} s')
                    if shift is not None:
                        meta['scenario'] = shift_scenario(spec.scenario, sc['wo_zero'][0], shift)
                else:
                    meta['wo_zero'] = dict(called=False, condition=None, note='flight ended before the loop')
                arrays = rec.to_arrays() if rec.cols else {}
                meta['timing_summary'] = timing_summary(arrays)
                if spec.finalize is not None:
                    try:
                        spec.finalize(meta, events)
                    except Exception as e:      # recorded; the logs are still written
                        meta['finalize_error'] = f'{type(e).__name__}: {e}'
                jdump(meta, 'meta.json', out_dir)
                jdump(events, 'events.json', out_dir)
                jdump(snaps, 'snapshots.json', out_dir)
                np.savez(os.path.join(out_dir, spec.npz_name), **arrays, meta_json=json.dumps(meta, default=str),
                         events_json=json.dumps(events, default=str), snapshots_json=json.dumps(snaps, default=str))
                ps = (meta['timing_summary'] or {}).get('period_ms') or {}
                print(f'saved {len(arrays.get("i", []))} samples, F/T {lg.info.get("n_messages")} msgs '
                      f'({lg.info.get("n_bad")} bad) to {out_dir}; abort={meta["abort"]}; period p95 '
                      f'{ps.get("p95")} ms max {ps.get("max")} ms; '
                      f'RTF start {meta["rtf"]["start"].get("window")} end {meta["rtf"]["end"].get("window")}',
                      flush=True)
    return 1 if meta['abort'] else 0


def _read(name, comp, reader, fields, counts):
    try:
        return reader(comp), '', True
    except Exception as e:      # recorded, counted; the caller decides about the abort
        counts[name] = counts.get(name, 0) + 1
        if counts[name] <= 5:
            print(f'[read error] {name}: {type(e).__name__}: {e}', flush=True)
        return io.invalid_sample(fields), f'{type(e).__name__}: {e}', True


def timing_summary(a):
    """Loop period (from the loop start times, element 0 excluded: gap since the pre-flight write)
    and the median / p95 / max of every timed part, ms."""
    if not a or 'loop.t_start_mono' not in a or a['loop.t_start_mono'].size < 3:
        return None
    per = np.diff(a['loop.t_start_mono']) * 1e3

    def st(x):
        x = np.asarray(x, float) * 1e3
        x = x[np.isfinite(x)]
        return None if not x.size else dict(median=float(np.median(x)), p95=float(np.percentile(x, 95)),
                                             max=float(np.max(x)))
    out = dict(period_ms=dict(mean=float(per.mean()), p95=float(np.percentile(per, 95)), max=float(per.max()),
                              n_over_25=int((per > 25).sum()), n_over_30=int((per > 30).sum()), n=int(per.size)))
    for k in ('read_pom_s', 'nominal_s', 'policy_s', 'shaping_s', 'write_s'):
        out[f'loop.{k[:-2]}_ms'] = st(a.get(f'loop.{k}', []))
    for k in TIMING_KEYS:
        if f'timing.{k}' in a:
            out[f'{k[:-2]}_ms'] = st(a[f'timing.{k}'])
    return out
