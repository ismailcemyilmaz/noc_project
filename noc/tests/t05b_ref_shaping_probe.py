"""
t05b_ref_shaping_probe — per-axis stiffness by reference shaping (hover, no contact).

uavpos gains are fixed (Kpxy 5, Kpz 25, Kvxy 7, Kvz 18, Kixy = Kiz = 0). Every 50 Hz cycle
the measured pom p, v give the shaped reference (noc/common/ref_shaping.py)
    p_r = p + Kbar_p^-1 K (p_d - p),  v_r = v + Kbar_v^-1 K_v (v_d - v),  a_r = a_d
which is written to uavpos. K_x = 5, K_z = 25 (= Kbar, unshaped); K_y = 5 -> 10 -> 5 with
K_vy = 2 zeta_y sqrt(K_y m). Four 0.3 m y steps (two per K_y) measure omega_n against
sqrt(K_y/m); gate: per K_y, the mean of the two per-step ratios within +-20 %.
omega_n is estimated by fitting the full second-order step model to the whole response
(fit_step), not from omega_d / sqrt(1 - zeta^2). Pre-registered criteria and timeline: noc/config/t05b_ref_shaping_criteria.json
(this script reads them from there).

Write path (noc/docs/impedance_notes.md §8), recorded in meta.write_path:
  pub        (default) genomix publisher on uavpos.reference; uavpos.reference is
             reconnected from phynt/desired to it at the switch; uavpos servo keeps running.
  set_state  uavpos.set_state every cycle (interrupts uavpos servo on the first call).
Takeoff uses the 06a chain (flight.goto). From the switch on, the whole flight, including
the landing (min-jerk z, K = Kbar), is driven by the shaped reference.

Abort: a safety trip after the switch lands with the writer (hold x, y; min-jerk z to 0,
K = Kbar). A failing write restores the 06a chain (maneuver goto at the current pose,
uavpos.reference <- phynt/desired, uavpos.servo) and lands with maneuver. Before the
switch: flight.retreat.

HOST, after simulation.sh is up and Gazebo Play pressed:
  export GENOMIX_HOST=$(docker inspect tk3lab --format '{{.NetworkSettings.Networks.bridge.IPAddress}}'):8080
  .venv/bin/python -m noc.tests.t05b_ref_shaping_probe --check && .venv/bin/python -m noc.tests.t05b_ref_shaping_probe
CONTAINER (T2): add --container (genomixd at localhost:8080).
--check (on the ground, rotors armed by 06a start): writes p_r = current pose for 1 s with the
chosen path and verifies get_reference == written, uav_input keeps updating, genom_state.
Output: logs/noc/t05b_ref_shaping/ (flight) or logs/noc/t05b_check/ (check).
Exit code: 0 = completed and all criteria met, 1 = otherwise, 2 = environment error.
"""

import argparse
import json
import math
import os
import sys
import time
import traceback

import numpy as np

from noc.common import acados_env
from noc.common import flight
from noc.common import rtf as rtf_mod
from noc.common import setup_06a
from noc.common import telekyb_io as io
from noc.common.flight import SAFETY, Safety, components, jdump, git_rev, make_ev, retreat
from noc.common.params import MASS
from noc.common.ref_shaping import shaped_reference

REPO = setup_06a.REPO
OUT_DIR = os.path.join(REPO, 'logs', 'noc', 't05b_ref_shaping')
CHECK_DIR = os.path.join(REPO, 'logs', 'noc', 't05b_check')
CRITERIA = os.path.join(REPO, 'noc', 'config', 't05b_ref_shaping_criteria.json')
NPZ_NAME = 't05b_ref_shaping.npz'
PUB_NAME = 'noc_ref'

DT = 0.02
PACE = True                 # False in host dry runs: no sleeping
HOVER = np.array([0.0, 0.0, 1.0])
LAND_DUR = 6.0
ABORT_LAND_DUR = 5.0
FIT_WIN = 8.0
X_WIN = 5.0
STALE_S = 0.2               # uav_input.ts not advancing for this long after the switch -> trip
CHECK_S = 1.0
SETTLE_S = 1.0             # after 06a start() in --check

SOURCES = {
    'uav_input': ('uavpos', io.read_uavpos_uav_input, ('thrust',)),
    'rotor_meas': ('rotorcraft', io.read_rotor_measure, ('velocity', 'n_rotors')),
}


# ---------------------------------------------------------------- configuration
def load_criteria(path=None):
    with open(CRITERIA if path is None else path) as f:
        c = json.load(f)
    e, s, tl = c['experiment'], c['shaping'], c['timeline_nominal_s']
    g = e['uavpos_gains_fixed']
    cfg = dict(
        raw=c, mass=float(e['mass_kg']), gains={k: float(v) for k, v in g.items()},
        Kbar_p=np.array([g['Kpxy'], g['Kpxy'], g['Kpz']], float),
        Kbar_v=np.array([g['Kvxy'], g['Kvxy'], g['Kvz']], float),
        K_x=float(s['K_x']), K_z=float(s['K_z']), K_vx=float(s['K_vx']), K_vz=float(s['K_vz']),
        K_y0=float(s['K_y_sequence'][0]), zeta_y=float(s['zeta_y']),
        t_takeoff=float(tl['takeoff_goto'][0]), t_switch=float(tl['switch_to_shaping']),
        y_steps=[(float(t), float(y), float(k)) for t, y, k in tl['y_steps']],
        k_changes=[(float(t), float(k)) for t, k in tl['K_y_changes']],
        t_land=float(tl['landing'][0]), tf=float(tl['stop']),
        p95_ms=float(c['criteria']['loop_period']['p95_ms_max']),
        wn_tol=float(c['criteria']['natural_frequency']['rel_tol']),
        x_max=float(c['criteria']['x_unaffected_by_K_y']['max_m']))
    if abs(cfg['mass'] - MASS) > 1e-9:
        raise ValueError(f'criteria mass {cfg["mass"]} != params.MASS {MASS}')
    return cfg


def resolve_target(force_container=False, environ=None):
    env = os.environ if environ is None else environ
    if force_container or not env.get('GENOMIX_HOST'):
        return 'container', None
    return 'host', acados_env.genomix_host(env)


def K_vy(K_y, cfg):
    return 2.0 * cfg['zeta_y'] * math.sqrt(K_y * cfg['mass'])


def min_jerk(z0, z1, s_t, dur):
    s = min(max(s_t / dur, 0.0), 1.0)
    d = z1 - z0
    pos = z0 + d * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5)
    vel = d * (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4) / dur if 0.0 < s < 1.0 else 0.0
    acc = d * (60 * s - 180 * s ** 2 + 120 * s ** 3) / dur ** 2 if 0.0 < s < 1.0 else 0.0
    return pos, vel, acc


def schedule(ts, cfg, abort=None):
    """Desired state and gains at nominal time ts (after the switch).
    abort: None or dict(t=..., p=3-vector) -> land from there with K = Kbar."""
    p_d, v_d, a_d = HOVER.copy(), np.zeros(3), np.zeros(3)
    K_y = cfg['K_y0']
    for t, k in cfg['k_changes']:
        if ts >= t:
            K_y = k
    for t, y, _ in cfg['y_steps']:
        if ts >= t:
            p_d[1] = y
    shaped = True
    if abort is not None:
        p_d = np.array(abort['p'], float)
        p_d[2], v_d[2], a_d[2] = min_jerk(abort['p'][2], 0.0, ts - abort['t'], ABORT_LAND_DUR)
        shaped = False
    elif ts >= cfg['t_land']:
        p_d[2], v_d[2], a_d[2] = min_jerk(HOVER[2], 0.0, ts - cfg['t_land'], LAND_DUR)
        shaped = False
    if shaped:
        K = np.array([cfg['K_x'], K_y, cfg['K_z']])
        K_v = np.array([cfg['K_vx'], K_vy(K_y, cfg), cfg['K_vz']])
    else:   # K = Kbar: the reference is the desired state itself
        K, K_v = cfg['Kbar_p'].copy(), cfg['Kbar_v'].copy()
        K_y = cfg['Kbar_p'][1]
    return dict(p_d=p_d, v_d=v_d, a_d=a_d, K=K, K_v=K_v, K_y=K_y)


# ---------------------------------------------------------------- writers
def _xyz(v, keys):
    return dict(zip(keys, (float(x) for x in v)))


def state_fields(p_r, v_r, a_r):
    z3 = (0.0, 0.0, 0.0)
    return dict(pos=_xyz(p_r, 'xyz'), att={'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0},
                vel=_xyz(v_r, ('vx', 'vy', 'vz')), avel=_xyz(z3, ('wx', 'wy', 'wz')),
                acc=_xyz(a_r, ('ax', 'ay', 'az')), aacc=_xyz(z3, ('awx', 'awy', 'awz')),
                jerk=_xyz(z3, ('jx', 'jy', 'jz')), snap=_xyz(z3, ('sx', 'sy', 'sz')))


class PubWriter:
    """genomix publisher on uavpos.reference; uavpos.reference reconnected to it."""
    name = 'pub'

    def __init__(self, m, clock=time.time):
        self.m, self.clock, self.pub, self.connect_reply = m, clock, None, None

    def open(self, p_r, v_r, a_r):
        self.pub = self.m.uavpos.reference(PUB_NAME)
        self.write(p_r, v_r, a_r)                    # valid data before uavpos reads it
        self.connect_reply = self.m.uavpos.connect_port({'local': 'reference', 'remote': self.pub.name})
        return dict(port=self.pub.name, connect_reply=repr(self.connect_reply)[:200])

    def write(self, p_r, v_r, a_r):
        t = self.clock()
        data = dict(ts={'sec': int(t), 'nsec': int((t % 1.0) * 1e9)}, intrinsic=False,
                    **state_fields(p_r, v_r, a_r))
        self.pub({'reference': data})   # genomix port data is keyed by the port name


class SetStateWriter:
    """uavpos.set_state every cycle (interrupts uavpos servo on the first call)."""
    name = 'set_state'

    def __init__(self, m, clock=time.time):
        self.m = m

    def open(self, p_r, v_r, a_r):
        self.write(p_r, v_r, a_r)
        return dict(note='first set_state interrupts uavpos servo (uavpos README)')

    def write(self, p_r, v_r, a_r):
        self.m.uavpos.set_state(**state_fields(p_r, v_r, a_r))


WRITERS = {'pub': PubWriter, 'set_state': SetStateWriter}


def restore_06a_chain(m, writer_name, ev, ts):
    """Best effort after a write failure: hand uavpos back to maneuver -> phynt and land."""
    rep = {}
    p = io.read_pom(m.pom)[0]['pos']
    for name, fn in (
            ('maneuver.goto hold', lambda: flight.goto(m, (float(p[0]), float(p[1]), float(p[2]), 0, 1.0))),
            ('uavpos.reference <- phynt/desired',
             lambda: m.uavpos.connect_port({'local': 'reference', 'remote': 'phynt/desired'})),
            ('uavpos.servo', (lambda: m.uavpos.servo(ack=True)) if writer_name == 'set_state' else (lambda: 'skipped')),
            ('maneuver.goto land', lambda: flight.goto(m, (float(p[0]), float(p[1]), 0.0, 0, 5.0), ack=False))):
        w0 = time.time()
        try:
            rep[name] = repr(fn())[:200]
        except Exception as e:   # recorded; continue with the next step
            rep[name] = f'ERROR {type(e).__name__}: {e}'
        ev(f'RESTORE {name}', ts, w0, time.time())
    return rep


# ---------------------------------------------------------------- gains
def fixed_gains(m, cfg):
    """Set the fixed uavpos gains (Kixy = Kiz = 0) and verify the read-back."""
    cmd = dict(cfg['gains'])
    before = io.read_uavpos_servo_gain(m.uavpos)
    m.uavpos.set_servo_gain({'gain': dict(cmd)})   # genomix empties the dicts it encodes: pass a copy
    back = io.read_uavpos_servo_gain(m.uavpos)
    ok = set(cmd) == set(io.SERVO_GAIN_FIELDS) and \
        all(math.isclose(back[k], cmd[k], rel_tol=1e-12, abs_tol=1e-15) for k in cmd)
    if not ok:
        raise RuntimeError(f'uavpos gains read back {back} != commanded {cmd}')
    return dict(before=before, commanded=cmd, read_back=back)


# ---------------------------------------------------------------- analysis helpers
def step_response(t, wn, zeta):
    t = np.maximum(np.asarray(t, float), 0.0)
    if abs(zeta - 1.0) < 1e-6:
        return 1.0 - np.exp(-wn * t) * (1.0 + wn * t)
    if zeta < 1.0:
        wd = wn * math.sqrt(1.0 - zeta ** 2)
        return 1.0 - np.exp(-zeta * wn * t) * (np.cos(wd * t) + zeta / math.sqrt(1 - zeta ** 2) * np.sin(wd * t))
    r = math.sqrt(zeta ** 2 - 1.0)
    r1, r2 = -wn * (zeta - r), -wn * (zeta + r)
    return 1.0 + (r2 * np.exp(r1 * t) - r1 * np.exp(r2 * t)) / (r1 - r2)


def fit_step(t, y, t_s, y_before, dy, K_y, mass, zeta0, win=FIT_WIN):
    """Least-squares fit of the pre-registered model (criteria file natural_frequency)."""
    from scipy.optimize import least_squares
    t, y = np.asarray(t, float), np.asarray(y, float)
    m = (t >= t_s) & (t <= t_s + win) & np.isfinite(y)
    tt, yy = t[m] - t_s, y[m]
    wn_exp = math.sqrt(K_y / mass)

    def model(q, tq):
        y0, A, wn, z, tau = q
        return y0 + A * np.where(tq >= tau, step_response(tq - tau, wn, z), 0.0)

    q0 = [y_before, dy, wn_exp, zeta0, 0.04]
    lo = [-np.inf, -np.inf, 1e-3, 0.05, 0.0]
    hi = [np.inf, np.inf, 50.0, 3.0, 0.2]
    r = least_squares(lambda q: model(q, tt) - yy, q0, bounds=(lo, hi))
    y0, A, wn, z, tau = r.x
    res = model(r.x, tt) - yy
    over = (np.max((yy - y0) / A) - 1.0) if A != 0 else math.nan
    return dict(n=int(m.sum()), omega_n=float(wn), omega_n_expected=wn_exp, ratio=float(wn / wn_exp),
                zeta=float(z), A=float(A), y0=float(y0), tau=float(tau), rms_m=float(np.sqrt(np.mean(res ** 2))),
                overshoot=float(over), success=bool(r.success))


def to_pom_clock(t_event, k, d):
    """Event wall time on the pom.ts clock. On the real stack both share the epoch
    (|median(t_wall - pom.ts)| < 1 s) and the wall time is used as is (criteria
    definition); otherwise (fake clocks) it is mapped with the offset of cycle k."""
    off = d['t_wall'] - d['pom.ts']
    if abs(np.nanmedian(off)) < 1.0:
        return float(t_event)
    return float(t_event - off[k])


def evaluate(d, events, cfg, meta):
    """All pre-registered criteria from the recorded arrays."""
    import warnings
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)   # empty windows after an abort -> NaN, reported
        return _evaluate(d, events, cfg, meta)


def _evaluate(d, events, cfg, meta):
    t_pom, pos = d['pom.ts'], d['pom.pos']
    sh = d['phase'] == 1
    dt = np.diff(d['t_mono'][sh]) * 1e3
    loop = dict(n=int(sh.sum()),
                period_ms=dict(mean=float(dt.mean()), median=float(np.median(dt)),
                               p95=float(np.percentile(dt, 95)), max=float(dt.max())) if dt.size else None,
                n_intervals_over_30ms=int(np.sum(dt > 30.0)),
                n_missed_slots=int(np.sum(d['late_s'][sh] > DT)),
                write_ms=dict(mean=float(np.nanmean(d['write_s'][sh]) * 1e3),
                              p95=float(np.nanpercentile(d['write_s'][sh], 95) * 1e3),
                              max=float(np.nanmax(d['write_s'][sh]) * 1e3)) if sh.any() else None,
                read_pom_ms_p95=float(np.nanpercentile(d['read_pom_s'][sh], 95) * 1e3) if sh.any() else None)
    loop['pass'] = bool(loop['period_ms'] is not None and loop['period_ms']['p95'] < cfg['p95_ms'])

    steps = []
    for e in [e for e in events if e['name'].startswith('y_step')]:
        k = e['cycle']
        ts_ = to_pom_clock(e['t_write_wall'], k, d)
        f = fit_step(t_pom, pos[:, 1], ts_, e['y_before'], e['y_new'] - e['y_before'], e['K_y'],
                     cfg['mass'], cfg['zeta_y'])
        mx = (t_pom >= ts_) & (t_pom <= ts_ + FIT_WIN)
        f.update(t_nominal=e['t_nominal'], K_y=e['K_y'], y_new=e['y_new'],
                 max_abs_x_minus_xd_m=float(np.nanmax(np.abs(pos[mx, 0] - d['p_d'][mx, 0]))) if mx.any() else None,
                 within_tol_single_not_gated=bool(f['success'] and abs(f['ratio'] - 1.0) <= cfg['wn_tol']))
        steps.append(f)
    per_K = []
    for K in sorted({s['K_y'] for s in steps}):
        r = [s['ratio'] for s in steps if s['K_y'] == K]
        ok = [s['success'] for s in steps if s['K_y'] == K]
        mean_r = float(np.mean(r))
        per_K.append(dict(K_y=K, n_steps=len(r), ratios=r, mean_ratio=mean_r,
                          pass_=bool(len(r) == 2 and all(ok) and abs(mean_r - 1.0) <= cfg['wn_tol'])))
    n_K = len({k for _, _, k in cfg['y_steps']})
    wn_pass = bool(len(steps) == len(cfg['y_steps']) and len(per_K) == n_K and all(k['pass_'] for k in per_K))

    xs = []
    for e in [e for e in events if e['name'].startswith('K_y change')]:
        tc = to_pom_clock(e['t_write_wall'], e['cycle'], d)
        a = (t_pom >= tc - X_WIN) & (t_pom < tc)
        b = (t_pom >= tc) & (t_pom < tc + X_WIN)
        shift = float(np.nanmean(pos[b, 0]) - np.nanmean(pos[a, 0])) if a.any() and b.any() else math.nan
        xs.append(dict(t_nominal=e['t_nominal'], K_y_new=e['K_y'], n_pre=int(a.sum()), n_post=int(b.sum()),
                       x_mean_shift_m=shift, pass_=bool(np.isfinite(shift) and abs(shift) < cfg['x_max'])))
    x_pass = bool(len(xs) == len(cfg['k_changes']) and all(x['pass_'] for x in xs))
    no_abort = meta.get('abort') is None and meta.get('error') is None
    fxy = d['safety.f_cmd_xy'][sh]
    lateral = dict(max_f_cmd_xy_N=float(np.nanmax(fxy)) if sh.any() else None, f_max_N=SAFETY['f_max'])
    return dict(no_abort=no_abort, loop=loop, steps=steps, natural_frequency_per_K=per_K,
                natural_frequency_pass=wn_pass, lateral_force=lateral,
                x_unaffected=xs, x_pass=x_pass,
                all_pass=bool(no_abort and loop['pass'] and wn_pass and x_pass))


# ---------------------------------------------------------------- check mode
def run_check(load=setup_06a.load_06a, where='container', host=None, path='pub',
              fetch_logs=flight.fetch_container_logs):
    os.makedirs(CHECK_DIR, exist_ok=True)
    cfg = load_criteria()
    m = load(CHECK_DIR, host) if host else load(CHECK_DIR)
    res = dict(where=where, genomix_host=host, write_path=path)
    ok = False
    try:
        res['setup_06a'] = setup_06a.setup(m)
        res['gains'] = fixed_gains(m, cfg)
        m.start()
        time.sleep(SETTLE_S)
        res['preflight'] = io.preflight(components(m), {'pom': ('pom', io.read_pom, io.STATE_FIELDS), **SOURCES})
        res['genom_state_before'] = repr(m.uavpos.genom_state())[:2000]
        st, _ = io.read_pom(m.pom)
        p0 = np.asarray(st['pos'], float)
        ts0 = io.read_uavpos_uav_input(m.uavpos)[0]['ts']
        w = WRITERS[path](m)
        p_r, v_r, a_r = shaped_reference(p0, np.zeros(3), p0, np.zeros(3), np.zeros(3),
                                         cfg['Kbar_p'], cfg['Kbar_v'], cfg['Kbar_p'], cfg['Kbar_v'])
        res['open'] = w.open(p_r, v_r, a_r)
        wt = []
        for _ in range(int(CHECK_S / DT)):
            t0 = time.perf_counter(); w.write(p_r, v_r, a_r); wt.append(time.perf_counter() - t0)
            if PACE:
                time.sleep(DT)
        res['write_ms'] = dict(mean=1e3 * float(np.mean(wt)), max=1e3 * float(np.max(wt)))
        ref = io.unwrap(m.uavpos.get_reference(), 'reference')
        got = np.array([ref['pos'][c] for c in 'xyz'], float) if ref.get('pos') else np.full(3, np.nan)
        res['get_reference_pos'] = got.tolist()
        res['written_pos'] = p_r.tolist()
        res['get_reference_matches'] = bool(np.allclose(got, p_r, atol=1e-9))
        ui, _ = io.read_uavpos_uav_input(m.uavpos)
        res['uav_input_ts_advanced_s'] = float(ui['ts'] - ts0)
        res['uav_input_thrust'] = np.asarray(ui['thrust']).tolist()
        res['genom_state_after'] = repr(m.uavpos.genom_state())[:2000]
        ok = res['get_reference_matches'] and res['uav_input_ts_advanced_s'] > 0.5 * CHECK_S
    except Exception as e:
        res['error'] = ''.join(traceback.format_exception(type(e), e, e.__traceback__))
        print(f'[check] ERROR {type(e).__name__}: {e}', flush=True)
    finally:
        try:
            m.stop()
        finally:
            if where == 'host':
                res['container_logs'] = fetch_logs(CHECK_DIR)
            jdump(res, 'check.json', CHECK_DIR)
    print(f"[check] where={where} path={path} get_reference==written: {res.get('get_reference_matches')} "
          f"uav_input advanced {res.get('uav_input_ts_advanced_s')} s; write {res.get('write_ms')}; "
          f"genom_state after: {res.get('genom_state_after')}", flush=True)
    return 0 if ok else 1


# ---------------------------------------------------------------- flight
def run_flight(load=setup_06a.load_06a, where='container', host=None, path='pub',
               fetch_logs=flight.fetch_container_logs, read_rtf=rtf_mod.read_rtf):
    os.makedirs(OUT_DIR, exist_ok=True)
    cfg = load_criteria()
    m = load(OUT_DIR, host) if host else load(OUT_DIR)
    comps = components(m)
    rec = io.Recorder()
    events = []
    ev = make_ev(events)
    safety = Safety(SAFETY)
    meta = dict(git_rev=git_rev(), where=where, genomix_host=host, write_path=path, criteria_file=CRITERIA,
                criteria=cfg['raw'], dt=DT, model_06a=setup_06a.MODEL_06A, safety=SAFETY,
                safety_version=flight.SAFETY_VERSION, goto_mode='ack=True (takeoff only)', seed=None,
                seed_note='no RNG in this script; simulator has no recorded seed',
                started_unix=time.time(), abort=None, restore=None,
                rtf=dict(note='Gazebo /stats at flight start and end (noc/common/rtf.py); recorded only, '
                              'no threshold. Controllers run on the wall clock: dynamic results scale with RTF.',
                         start=read_rtf(where)))
    error = None
    err_counts = {}
    writer = None
    try:
        w0 = time.time(); meta['setup_06a'] = setup_06a.setup(m); ev('setup', -1.0, w0, time.time())
        meta['gains'] = fixed_gains(m, cfg)
        w0 = time.time(); m.start(); ev('start', -1.0, w0, time.time())
        meta['preflight'] = io.preflight(comps, {'pom': ('pom', io.read_pom, io.STATE_FIELDS), **SOURCES})

        p_start = io.read_pom(m.pom)[0]['pos']
        seg = (np.asarray(p_start, float), np.asarray(p_start, float))
        took_off = False
        abort = None
        prev = dict(y=HOVER[1], K_y=cfg['K_y0'])
        last_ui_ts, last_ui_change = math.nan, None
        landed_cycles = 0
        t0 = time.time()
        N = int(round(cfg['tf'] / DT))
        for i in range(N):
            ts = i * DT
            if not took_off and ts >= cfg['t_takeoff']:
                args = (*HOVER.tolist(), 0, 5.0)
                w0 = time.time(); r = flight.goto(m, args)
                ev('maneuver.goto(ack) takeoff', ts, w0, time.time(), {'args': list(args), 'reply': repr(r)[:200]})
                seg = (seg[1], HOVER.copy())
                took_off = True

            # 1. state
            t_read = time.time()
            p0 = time.perf_counter()
            try:
                st, st_valid = io.read_pom(m.pom)
                err_pom = ''
            except Exception as e:
                st, st_valid = io.invalid_sample(io.STATE_FIELDS)
                err_pom = f'{type(e).__name__}: {e}'
                err_counts['pom'] = err_counts.get('pom', 0) + 1
            read_pom_s = time.perf_counter() - p0
            p, v = np.asarray(st['pos'], float), np.asarray(st['vel'], float)

            # 2. shaped reference
            phase, write_s, t_write = 0, math.nan, math.nan
            ref = dict(p_d=np.full(3, np.nan), K=np.full(3, np.nan), K_v=np.full(3, np.nan))
            p_r = v_r = a_r = np.full(3, np.nan)
            write_fail = None
            if ts >= cfg['t_switch'] and meta['restore'] is None:
                phase = 1
                ref = schedule(ts, cfg, abort)
                if not (np.all(np.isfinite(p)) and np.all(np.isfinite(v))):
                    write_fail = f'pom invalid: {err_pom or st_valid}'
                else:
                    p_r, v_r, a_r = shaped_reference(p, v, ref['p_d'], ref['v_d'], ref['a_d'], ref['K'], ref['K_v'],
                                                     cfg['Kbar_p'], cfg['Kbar_v'])
                    try:
                        t_write = time.time()
                        p1 = time.perf_counter()
                        if writer is None:
                            writer = WRITERS[path](m)
                            meta['writer_open'] = writer.open(p_r, v_r, a_r)
                            ev(f'switch to shaping ({path})', ts, t_write, time.time(), meta['writer_open'])
                        else:
                            writer.write(p_r, v_r, a_r)
                        write_s = time.perf_counter() - p1
                    except Exception as e:
                        write_fail = f'{type(e).__name__}: {e}'
                if abort is None and write_fail is None:
                    if ref['p_d'][1] != prev['y']:
                        events.append(dict(name=f'y_step {prev["y"]:g}->{ref["p_d"][1]:g} K_y={ref["K_y"]:g}',
                                           t_nominal=ts, cycle=i, t_write_wall=t_write, y_before=prev['y'],
                                           y_new=float(ref['p_d'][1]), K_y=float(ref['K_y'])))
                        seg = (np.array([0.0, prev['y'], HOVER[2]]), ref['p_d'].copy())
                        prev['y'] = float(ref['p_d'][1])
                    if ts < cfg['t_land'] and ref['K_y'] != prev['K_y']:
                        events.append(dict(name=f'K_y change {prev["K_y"]:g}->{ref["K_y"]:g}', t_nominal=ts,
                                           cycle=i, t_write_wall=t_write, K_y=float(ref['K_y'])))
                        prev['K_y'] = float(ref['K_y'])
                if ts >= cfg['t_land'] or abort is not None:
                    seg = (np.array([ref['p_d'][0], ref['p_d'][1], HOVER[2]]), np.array([ref['p_d'][0], ref['p_d'][1], 0.0]))

            # 3. monitoring reads
            row = {'pom': (st, st_valid), 'ext_wrench': io.invalid_sample(io.WRENCH_FIELDS)}
            errors = {'pom': err_pom}
            for src, (comp, reader, fields) in SOURCES.items():
                try:
                    row[src] = reader(comps[comp]); errors[src] = ''
                except Exception as e:
                    row[src] = io.invalid_sample(fields); errors[src] = f'{type(e).__name__}: {e}'
                    err_counts[src] = err_counts.get(src, 0) + 1
            trips, sig = safety.check(row, False, seg)
            ui_ts = row['uav_input'][0]['ts']
            if ui_ts != last_ui_ts:
                last_ui_ts, last_ui_change = ui_ts, time.time()
            if phase == 1 and last_ui_change is not None and time.time() - last_ui_change > STALE_S:
                trips.append(f'uav_input.ts stale for {time.time() - last_ui_change:.2f} s')
            if write_fail is not None:
                trips.append(f'write: {write_fail}')

            t_wall = time.time()
            rec.add_scalar('i', i)
            rec.add_scalar('t_nominal', ts)
            rec.add_scalar('t_wall', t_wall)
            rec.add_scalar('t_read_wall', t_read)
            rec.add_scalar('t_write_wall', t_write)
            rec.add_scalar('t_mono', time.monotonic())
            rec.add_scalar('late_s', (t_read - t0) - ts)
            rec.add_scalar('phase', phase)
            rec.add_scalar('read_pom_s', read_pom_s)
            rec.add_scalar('write_s', write_s)
            rec.add_scalar('p_d', ref['p_d'])
            rec.add_scalar('K', ref['K'])
            rec.add_scalar('K_v', ref['K_v'])
            rec.add_scalar('p_r', p_r)
            rec.add_scalar('v_r', v_r)
            rec.add_scalar('a_r', a_r)
            for k, val in sig.items():
                rec.add_scalar(f'safety.{k}', val)
            for src, sample in row.items():
                rec.add(src, sample)
                rec.add_scalar(f'{src}.error', errors.get(src, ''))

            if i % 50 == 0:
                print(f"t {ts:5.1f} ph {phase} pos [{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}] y_d {ref['p_d'][1]:.2f} "
                      f"K_y {ref['K'][1]:g} write {1e3 * write_s:.2f} ms f_cmd_xy {sig['f_cmd_xy']:.2f} "
                      f"late {(t_read - t0) - ts:.3f}", flush=True)

            if trips:
                if meta['abort'] is None:
                    meta['abort'] = dict(t_nominal=ts, t_wall=t_wall, reasons=trips)
                    print(f'[SAFETY] TRIP at t={ts:.2f}: {trips}', flush=True)
                    if phase == 0:
                        retreat(m, ev, ts)
                        break
                    if write_fail is not None or (last_ui_change is not None and time.time() - last_ui_change > STALE_S):
                        meta['restore'] = restore_06a_chain(m, path, ev, ts)
                        break
                    abort = dict(t=ts, p=np.array(p, float))
                    ev('ABORT: land with shaped writer (K = Kbar)', ts, t_wall, t_wall)
                elif write_fail is not None:
                    meta['restore'] = restore_06a_chain(m, path, ev, ts)
                    break
            if abort is not None and ts - abort['t'] > ABORT_LAND_DUR + 1.0:
                break

            if PACE:
                target = (i + 1) * DT
                elapsed = time.time() - t0
                if target > elapsed:
                    time.sleep(target - elapsed)
    except BaseException as e:
        error = ''.join(traceback.format_exception(type(e), e, e.__traceback__))
        raise
    finally:
        try:
            w0 = time.time(); m.stop(); ev('stop', -1.0, w0, time.time())
        finally:
            if where == 'host':
                meta['container_logs'] = fetch_logs(OUT_DIR)
            meta['rtf']['end'] = read_rtf(where)
            meta['finished_unix'] = time.time()
            meta['error'] = error
            meta['read_error_counts'] = err_counts
            arrays = rec.to_arrays() if rec.cols else {}
            if arrays and np.any(arrays['phase'] == 1):
                try:
                    meta['evaluation'] = evaluate(arrays, events, cfg, meta)
                except Exception as e:   # recorded; raw data is saved regardless
                    meta['evaluation'] = {'error': f'{type(e).__name__}: {e}'}
            jdump(meta, 'meta.json', OUT_DIR)
            jdump(events, 'events.json', OUT_DIR)
            np.savez(os.path.join(OUT_DIR, NPZ_NAME), **arrays, meta_json=json.dumps(meta, default=str),
                     events_json=json.dumps(events, default=str))
            print(f"saved {len(arrays.get('i', []))} samples to {OUT_DIR}; abort={meta['abort']}", flush=True)
            print(json.dumps(meta.get('evaluation'), indent=1, default=str), flush=True)
    return 0 if meta.get('evaluation', {}).get('all_pass') else 1


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='ground check of the write path, no flight')
    ap.add_argument('--container', action='store_true', help='genomixd at localhost:8080 (inside the container)')
    ap.add_argument('--path', choices=sorted(WRITERS), default='pub', help='reference write path')
    a = ap.parse_args(argv)
    try:
        where, host = resolve_target(a.container)
    except acados_env.AcadosEnvError as e:
        print(e, file=sys.stderr)
        return 2
    print(f'[t05b] where={where} genomix_host={host or "localhost:8080"} path={a.path}', flush=True)
    return (run_check if a.check else run_flight)(where=where, host=host, path=a.path)


if __name__ == '__main__':
    sys.exit(main())
