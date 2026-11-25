"""
t05_impedance_baseline — static (constant-K) impedance in steady wall contact.

Chain (setup_06a mode 'impedance', noc/control/impedance_loop.py):
    maneuver (trajectory generator) -> ManeuverHold -> ConstantK -> reference shaping
    -> noc publisher -> uavpos.reference;   phynt: WO only (af = 0), not in the reference chain.
uavpos applies f = m a_d + K (p_d - p) + K_v (v_d - v) + m g with K = Kbar (06a gains: Kpxy 5,
Kvxy 7, Kpz 25, Kvz 18, Kixy 0, Kiz 1), so the shaping is the identity (p_r = p_d). QP / NMPC
will replace ConstantK only. No clamping, no safety layer on the contact.
Prediction in steady contact: F = Kpxy * d0 = 5 * 0.184 = 0.92 N.

Nominal reference: maneuver gotos with the t04 targets and durations; the loop holds the last
maneuver position while maneuver is idle (maneuver.desired has a position only during a motion,
05_preflight_diagnosis.md), so uavpos never reads an idle reference.

Pre-registered criteria: noc/config/t05_impedance_baseline_criteria.json (change_log).
Analysis: noc/analysis/a05_impedance_baseline.py.

Scenario (SCENARIO, recorded in meta.json['scenario']; nominal wall s):
   2  goto (0, 0, 1) 5 s        takeoff
  10  goto (1.2, 0, 1) 4 s      free hover
  20  phynt.set_wo_zero(2 s)    WO calibration
  26-34 FREE1                   F/T bias
  34  goto (1.55, 0, 1) 2 s     contact approach (as t04)
  36-66                         30 s contact hold (CONTACT window 44-66)
  66  goto (1.2, 0, 1) 3 s      retreat
  72-80 FREE2
  80  goto (0, 0, 0) 5 s        land
  88  stop()

Aborts ONLY on software errors: loop pom read / maneuver read / publisher write error, a read error
of a non-pending monitoring source, uav_input stale > STALE_S, a pending source not ready. Then:
 - publisher still writable: retreat + land through the loop (maneuver gotos, loop keeps running);
 - publisher/pom broken or an exception: 06a chain restored (uavpos <- phynt/desired, AF on),
   blocking maneuver retreat + land, then 06a stop().
Force, lateral force, segment error and rotor speeds are recorded, never trip.

--check (on the ground, no takeoff): impedance chain + publisher + 1 s ground loop (p_r == p_d with
ConstantK), F/T stream, and the phynt af=0 probe: with the loop holding the ground pose, maneuver
runs a 0.3 m goto; maneuver.desired, phynt.desired and phynt.get_reference are recorded during the
motion and 2.5 s after it (does phynt pass the reference through, with what lag, what does it hold
when maneuver is idle). Result: check.json['phynt_af0_probe'], impedance_notes.md section 9.

HOST (sim_noc.sh up, Gazebo Play pressed):
  export GENOMIX_HOST=$(docker inspect tk3lab --format '{{.NetworkSettings.Networks.bridge.IPAddress}}'):8080
  .venv/bin/python -m noc.tests.t05_impedance_baseline --check && .venv/bin/python -m noc.tests.t05_impedance_baseline
CONTAINER (T2): add --container.
Output: logs/noc/t05_baseline/ (flight), logs/noc/t05_baseline_check/ (check).
Exit code: 0 = completed without abort, 1 = check failed / aborted, 2 = environment error.
"""

import argparse
import json
import math
import os
import subprocess
import sys
import time
import traceback

import numpy as np

from noc.common import acados_env
from noc.common import flight
from noc.common import ft_log
from noc.common import rtf as rtf_mod
from noc.common import setup_06a
from noc.common import telekyb_io as io
from noc.common.flight import (SAFETY, Safety, components, read_all, jdump, git_rev, snapshot, make_ev)
# SAFETY / Safety: signals only (recorded in the npz as safety.*); t05 never trips on them.
from noc.control.impedance_loop import ImpedanceLoop, ManeuverHold, ReferencePublisher
from noc.control.k_policy import ConstantK
from noc.tests.t02_live_k import check_contact_x
from noc.tests.t03_k_ramp import Pending, classify_preflight, PENDING_SOURCES
from noc.tests.t04_ft_check import FtLogger, ft_window, ft_summary

REPO = setup_06a.REPO
OUT_DIR = os.path.join(REPO, 'logs', 'noc', 't05_baseline')
CHECK_DIR = os.path.join(REPO, 'logs', 'noc', 't05_baseline_check')
CRITERIA = os.path.join(REPO, 'noc', 'config', 't05_impedance_baseline_criteria.json')
LOG_FT_SH = 'noc/experiments/log_ft.sh'
NPZ_NAME = 't05_impedance_baseline.npz'
FT_NAME = 'ft.log'
MODE = 'impedance'

DT = 0.02
PACE = True                 # False in host dry runs
FT_WAIT_S = 5.0
FT_MIN_MSGS = 50
CHECK_GROUND_S = 1.0       # ground loop run in --check
PROBE_DX, PROBE_DUR, PROBE_IDLE_S = 0.3, 2.0, 2.5   # phynt af=0 probe: maneuver goto on the ground
VERIFY_AT = {'contact': 60.0}     # nominal s: chain read-back during steady contact
STALE_S = 0.5               # uav_input.ts not advancing for this long -> connection lost (software abort)

SCENARIO = dict(
    note='approach identical to t04 (noc/tests/t04_ft_check.py WAYPOINTS): x 1.2 -> 1.55 in one 2 s goto',
    gotos=[
        dict(t=2.0, args=[0.0, 0.0, 1.0, 0, 5.0], role='takeoff'),
        dict(t=10.0, args=[1.2, 0.0, 1.0, 0, 4.0], role='free'),
        dict(t=34.0, args=[1.55, 0.0, 1.0, 0, 2.0], role='contact'),
        dict(t=66.0, args=[1.2, 0.0, 1.0, 0, 3.0], role='retreat'),
        dict(t=80.0, args=[0.0, 0.0, 0.0, 0, 5.0], role='land'),
    ],
    approach=dict(from_x=1.2, to_x=1.55, duration_s=2.0, t_nominal=34.0, same_as='t04 contact goto'),
    contact_hold_s=30.0,
    wo_zero=[20.0, 2.0],
    windows=dict(FREE1=[26.0, 34.0], CONTACT=[44.0, 66.0], FREE2=[72.0, 80.0]),
    stop=88.0)


# ---------------------------------------------------------------- configuration
def load_criteria(path=None, scenario=None):
    """Criteria (gains, contact point) from the file; timeline from SCENARIO (criteria change_log:
    timeline_nominal_s is no longer read)."""
    with open(CRITERIA if path is None else path) as f:
        c = json.load(f)
    e, sc = c['experiment'], SCENARIO if scenario is None else scenario
    return dict(raw=c, scenario=sc,
                gotos=[(float(g['t']), tuple(float(x) for x in g['args'][:3]) + (0, float(g['args'][4])))
                       for g in sc['gotos']],
                wo_zero=(float(sc['wo_zero'][0]), float(sc['wo_zero'][1])),
                windows={k: (float(a), float(b)) for k, (a, b) in sc['windows'].items()},
                tf=float(sc['stop']), gains=e['uavpos_gains_expected'], x_contact=float(e['x_contact_m']))


def resolve_target(force_container=False, environ=None):
    env = os.environ if environ is None else environ
    if force_container or not env.get('GENOMIX_HOST'):
        return 'container', None
    return 'host', acados_env.genomix_host(env)


def sources_for(phynt):
    """Monitoring reads after the loop step. pom and maneuver.desired are read by the loop itself."""
    s = flight.all_sources(phynt)
    for k in ('pom', 'man_des'):
        s.pop(k, None)
    s['uavpos_ref'] = ('uavpos', setup_06a.read_uavpos_get_reference, io.RB_FIELDS)
    return s


def build_loop(m, gains):
    """ConstantK impedance loop on our publisher; nominal = maneuver held at the current pose."""
    p0 = np.asarray(io.read_pom(m.pom)[0]['pos'], float)
    Kbar_p = np.array([gains['Kpxy'], gains['Kpxy'], gains['Kpz']], float)
    Kbar_v = np.array([gains['Kvxy'], gains['Kvxy'], gains['Kvz']], float)
    writer = ReferencePublisher(m.uavpos)
    writer.open()
    nominal = ManeuverHold(m.maneuver, p0)
    loop = ImpedanceLoop(m.pom, nominal, ConstantK.from_uavpos_gains(gains), Kbar_p, Kbar_v, writer)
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


def _rb(out_valid):
    out, valid = out_valid
    return dict(ts=float(out['ts']), pos=[float(x) for x in out['pos']], valid=bool(valid['pos']))


def phynt_probe(m, loop, nominal, sleep=time.sleep, pace=True):
    """Ground only: loop holds the ground pose (nominal frozen); maneuver runs a PROBE_DX goto;
    records maneuver.desired, phynt.desired, phynt.get_reference every loop period."""
    p0 = np.asarray(io.read_pom(m.pom)[0]['pos'], float)
    if not p0[2] < SAFETY['z_fly']:
        raise RuntimeError(f'phynt probe refused: z = {p0[2]:.3f} m (ground only)')
    nominal.freeze(True)
    args = (float(p0[0] + PROBE_DX), float(p0[1]), float(p0[2]), 0, PROBE_DUR)
    rep = dict(goto=list(args), samples=[])
    try:
        rep['goto_reply'] = repr(m.maneuver.goto(*args, ack=True))[:200]
        n = int(round((PROBE_DUR + PROBE_IDLE_S) / DT))
        t0 = time.time()
        for k in range(n):
            out = loop.step(k * DT)
            if out['error']:
                raise RuntimeError(f'loop during the probe: {out["error"]}')
            man = nominal.last_sample
            rep['samples'].append(dict(t=time.time() - t0, man=_rb(man), phy=_rb(io.read_phynt_desired(m.phynt)),
                                       phy_ref=_rb(io.read_phynt_get_reference(m.phynt)),
                                       p_r=[float(x) for x in out['p_r']]))
            if pace:
                sleep(max(0.0, (k + 1) * DT - (time.time() - t0)))
    finally:
        nominal.freeze(False)
    rep['summary'] = probe_summary(rep['samples'])
    print(f"[probe] phynt af=0: {rep['summary']}", flush=True)
    return rep


def probe_summary(S):
    """Pass-through check: during the motion compare phynt.desired with maneuver.desired at the same
    read and at shifts of 1..10 periods; after the motion, what phynt holds."""
    man = np.array([x['man']['pos'] for x in S], float)
    phy = np.array([x['phy']['pos'] for x in S], float)
    mv = np.array([x['man']['valid'] for x in S])
    pv = np.array([x['phy']['valid'] for x in S])
    out = dict(n=len(S), n_motion=int(mv.sum()), phynt_valid_frac=float(pv.mean()) if len(S) else None)
    if mv.sum() > 2:
        best = None
        for sh in range(0, 11):
            a = man[:len(S) - sh][mv[:len(S) - sh]] if sh else man[mv]
            b = phy[sh:][mv[:len(S) - sh]] if sh else phy[mv]
            ok = np.all(np.isfinite(b), 1)
            if ok.sum() < 3:
                continue
            err = float(np.max(np.linalg.norm(a[ok] - b[ok], axis=1)))
            out[f'max_err_shift{sh}_m'] = err
            if best is None or err < best[1]:
                best = (sh, err)
        if best:
            out['best_shift_periods'], out['best_shift_max_err_m'] = best[0], best[1]
        last_valid = man[np.flatnonzero(mv)[-1]]
        idle = ~mv & (np.arange(len(S)) > np.flatnonzero(mv)[-1])
        if idle.any():
            ph_idle = phy[idle]
            okk = np.all(np.isfinite(ph_idle), 1)
            out['idle_phynt_valid_frac'] = float(okk.mean())
            if okk.any():
                out['idle_max_dist_from_last_maneuver_m'] = float(np.max(np.linalg.norm(ph_idle[okk] - last_valid, axis=1)))
                out['idle_phynt_drift_m'] = float(np.linalg.norm(ph_idle[okk][-1] - ph_idle[okk][0]))
    return out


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


def _load(load, out_dir, host):
    return load(out_dir, host) if host else load(out_dir)


# ---------------------------------------------------------------- check mode
def run_check(load=setup_06a.load_06a, where='container', host=None, make_logger=make_ft_logger,
              fetch_logs=flight.fetch_container_logs, read_rtf=rtf_mod.read_rtf):
    os.makedirs(CHECK_DIR, exist_ok=True)
    cfg = load_criteria()
    res = dict(where=where, genomix_host=host, mode=MODE, rtf={'start': read_rtf(where)}, model=ft_log.model_info())
    lg = make_logger(os.path.join(CHECK_DIR, FT_NAME), where)
    lg.start()
    m = _load(load, CHECK_DIR, host)
    comps, sources = components(m), sources_for(m.phynt)
    bad, ft_ok, chain_ok, loop_ok, probe_ok = ['preflight not run'], None, False, False, False
    try:
        check_contact_x(m)
        res['setup_06a'] = setup_06a.setup(m, MODE)
        m.start()
        res['ft_stream'] = lg.wait_stream(FT_MIN_MSGS, FT_WAIT_S)      # independent of the chain: first
        ft_ok = res['ft_stream']['ok']
        loop, writer, nominal = build_loop(m, res['setup_06a']['gains_after_setup']['read_back'])
        try:
            res['after_start'] = connect_chain(m, loop, writer)
            chain_ok = True
        except setup_06a.ModeError as e:
            res['after_start'] = dict(e.report, refused=str(e))
            raise
        # ground loop: ConstantK -> p_r == p_d, v_r == v_d every period
        n = int(round(CHECK_GROUND_S / DT))
        errs, dp, dv, per, wr = [], [], [], [], []
        t0 = time.time()
        for k in range(n):
            o = loop.step(k * DT)
            errs.append(o['error'])
            dp.append(float(np.max(np.abs(o['p_r'] - o['p_d']))))
            dv.append(float(np.max(np.abs(o['v_r'] - o['v_d']))))
            per.append(o['period_s']); wr.append(o['write_s'])
            if PACE:
                time.sleep(max(0.0, (k + 1) * DT - (time.time() - t0)))
        per = [x for x in per if x is not None]
        res['ground_loop'] = dict(n=n, errors=[e for e in errs if e][:5], max_abs_p_r_minus_p_d=max(dp),
                                  max_abs_v_r_minus_v_d=max(dv), policy=loop.policy.describe(),
                                  period_ms_mean=1e3 * float(np.mean(per)) if per else None,
                                  write_ms_max=1e3 * float(np.nanmax(wr)))
        loop_ok = not any(errs) and max(dp) < 1e-9 and max(dv) < 1e-9
        res['verify_after_loop'] = setup_06a.verify_chain(m, None, writer.last[0])
        res['phynt_af0_probe'] = phynt_probe(m, loop, nominal, pace=PACE)
        probe_ok = True
        res['preflight'] = io.preflight(comps, sources)
        bad = classify_preflight(res['preflight'])
        w1 = time.time(); time.sleep(0.5 if PACE else 0.05)
        g = ft_window(lg, w1, time.time())
        res['ft_ground'] = g
        if g.get('n', 0) > 1:
            ft_summary(g, 'ground')
        res['snapshot'] = snapshot(m, 'check', 0.0)
    except Exception as e:
        res['error'] = ''.join(traceback.format_exception(type(e), e, e.__traceback__))
        print(f'[check] ERROR {type(e).__name__}: {e}', flush=True)
    finally:
        try:
            m.stop()
        finally:
            lg.stop()
            res['ft_logger'] = lg.info
            if where == 'host':
                res['container_logs'] = fetch_logs(CHECK_DIR)
            res['rtf']['end'] = read_rtf(where)
            jdump(res, 'check.json', CHECK_DIR)
    ok = not bad and ft_ok is True and chain_ok and loop_ok and probe_ok and 'error' not in res
    fs = res.get('ft_stream') or {}
    ft_txt = ('not checked' if ft_ok is None else
              f'{"OK" if ft_ok else "FAILED"} ({fs.get("n")} msgs within {fs.get("waited_s", 0):.2f} s, need {fs.get("n_min")})')
    gl = res.get('ground_loop') or {}
    pr = (res.get('phynt_af0_probe') or {}).get('summary')
    print(f'[check] where={where} mode={MODE}: non-pending reads {"OK" if not bad else "FAILED " + str(bad)}; '
          f'F/T stream {ft_txt}; chain {"OK" if chain_ok else "FAILED"}; ground loop '
          f'{"OK" if loop_ok else "FAILED"} (max|p_r-p_d| {gl.get("max_abs_p_r_minus_p_d")}, errors {gl.get("errors")}); '
          f'phynt af=0 probe {"done" if probe_ok else "FAILED"} {pr}; '
          f'RTF start {res["rtf"]["start"].get("window")} end {res["rtf"]["end"].get("window")}; '
          f'=> {"PASS" if ok else "FAIL"}', flush=True)
    return 0 if ok else 1


# ---------------------------------------------------------------- flight
def run_flight(load=setup_06a.load_06a, where='container', host=None, make_logger=make_ft_logger,
               fetch_logs=flight.fetch_container_logs, read_rtf=rtf_mod.read_rtf):
    os.makedirs(OUT_DIR, exist_ok=True)
    cfg = load_criteria()
    meta = dict(git_rev=git_rev(), where=where, genomix_host=host, mode=MODE, criteria_file=CRITERIA,
                criteria=cfg['raw'], scenario=cfg['scenario'], dt=DT, stale_s=STALE_S,
                chain='maneuver -> ManeuverHold -> ConstantK -> ref shaping -> noc publisher -> uavpos.reference; '
                      'phynt WO only (af=0)',
                wo_record='phynt.external_wrench port read every loop period (npz ext_wrench.*); phynt.log is not '
                          'written with af=0 (05_impedance_baseline.md, WO section)',
                abort_policy='software errors only (loop read/write error, monitoring read error of a non-pending '
                             'source, uav_input stale > stale_s, pending source not ready); Safety signals recorded, '
                             'never trip',
                dt_nominal=DT, model_06a=setup_06a.MODEL_06A, model=ft_log.model_info(),
                safety_signals_cfg=SAFETY, safety_version=flight.SAFETY_VERSION, goto_mode='ack=True (flight.goto)',
                pending_sources=list(PENDING_SOURCES), ft_wait_s=FT_WAIT_S, ft_min_msgs=FT_MIN_MSGS,
                seed=None, seed_note='no RNG in this script; simulator has no recorded seed',
                started_unix=time.time(), abort=None, ft_live={}, verify={},
                rtf=dict(note='Gazebo /stats at start and end (noc/common/rtf.py); recorded only. Controllers run '
                              'on the wall clock: dynamic results scale with RTF, static forces do not.',
                         start=read_rtf(where)))
    lg = make_logger(os.path.join(OUT_DIR, FT_NAME), where)
    lg.start()
    m = _load(load, OUT_DIR, host)
    comps, sources = components(m), sources_for(m.phynt)
    meta['sources'] = io.describe_sources(sources)
    rec = io.Recorder()
    events, snaps = [], {}
    ev = make_ev(events)
    safety = Safety(SAFETY)
    pend = Pending()
    error = None
    err_counts, pend_counts, all_counts = {}, {}, {}
    landed = False
    try:
        check_contact_x(m)
        w0 = time.time(); meta['setup_06a'] = setup_06a.setup(m, MODE); ev('setup', -1.0, w0, time.time())
        w0 = time.time(); m.start(); ev('start', -1.0, w0, time.time())
        meta['ft_stream'] = lg.wait_stream(FT_MIN_MSGS, FT_WAIT_S)
        print(f'[ft] stream check: {meta["ft_stream"]}', flush=True)
        if not meta['ft_stream']['ok']:
            raise RuntimeError(f'F/T stream: {meta["ft_stream"]["n"]} msgs < {FT_MIN_MSGS} within {FT_WAIT_S} s '
                               f'(logger exit {meta["ft_stream"]["logger_exit"]}); no takeoff')
        loop, writer, nominal = build_loop(m, meta['setup_06a']['gains_after_setup']['read_back'])
        meta['policy'] = loop.policy.describe()
        w0 = time.time()
        try:
            meta['after_start'] = connect_chain(m, loop, writer)
        except setup_06a.ModeError as e:
            meta['after_start'] = dict(e.report, refused=str(e))
            raise RuntimeError(f'impedance chain not established, no takeoff: {e}') from e
        finally:
            ev('after_start (publisher connected)', -1.0, w0, time.time())
        meta['preflight'] = io.preflight(comps, sources)
        bad = classify_preflight(meta['preflight'])
        jdump(meta['preflight'], 'preflight.json', OUT_DIR)
        if bad:
            raise RuntimeError(f'preflight failed for non-pending sources {bad}; no takeoff')
        pend.seed(meta['preflight'])
        snaps['after_start'] = snapshot(m, 'after_start', 0.0)

        p0 = io.read_pom(m.pom)[0]['pos']
        seg = (np.asarray(p0, float), np.asarray(p0, float))
        gotos, windows = list(cfg['gotos']), cfg['windows']
        N = int(round(cfg['tf'] / DT))
        wo_done, gi = False, 0
        win_state = {k: None for k in windows}
        verify_pending = dict(VERIFY_AT)
        last_ui_ts, last_ui_change = math.nan, time.time()
        abort_land = None             # dict(t, land_args, land_sent, end) after a software abort
        t0 = time.time()
        for i in range(N):
            ts = i * DT
            if abort_land is None:
                if not wo_done and ts >= cfg['wo_zero'][0]:
                    w0 = time.time(); m.phynt.set_wo_zero(duration=cfg['wo_zero'][1])
                    ev('phynt.set_wo_zero', ts, w0, time.time())
                    wo_done = True
                if gi < len(gotos) and ts >= gotos[gi][0]:
                    args = gotos[gi][1]
                    w0 = time.time(); r = flight.goto(m, args)
                    ev('maneuver.goto(ack)', ts, w0, time.time(), {'args': list(args), 'reply': repr(r)[:200]})
                    if pend.goto_wall is None:
                        pend.goto_wall = w0
                    seg = (seg[1], np.array(args[:3], float))
                    gi += 1
            else:
                if not abort_land['land_sent'] and ts >= abort_land['t'] + SAFETY['retreat_s']:
                    w0 = time.time(); r = flight.goto(m, abort_land['land_args'])
                    ev('ABORT land goto', ts, w0, time.time(), {'args': list(abort_land['land_args'])})
                    abort_land['land_sent'] = True
                if ts >= abort_land['end']:
                    landed = True
                    break
            for name, (a, b) in windows.items():
                st = win_state[name]
                if st is None and ts >= a:
                    win_state[name] = time.time()
                    ev(f'window {name} start', ts, win_state[name], win_state[name])
                elif isinstance(st, float) and ts >= b:
                    w1 = time.time()
                    ev(f'window {name} end', ts, w1, w1)
                    s_ = ft_window(lg, st, w1)
                    s_.update(wall=(st, w1))
                    meta['ft_live'][name] = s_
                    if s_.get('n', 0) > 1:
                        ft_summary(s_, name)
                    win_state[name] = 'done'
            for lbl, t_v in list(verify_pending.items()):
                if ts >= t_v:
                    w0 = time.time()
                    try:
                        meta['verify'][lbl] = setup_06a.verify_chain(m, None, writer.last[0])
                    except Exception as e:   # recorded; the flight goes on
                        meta['verify'][lbl] = {'error': f'{type(e).__name__}: {e}'}
                    ev(f'verify_chain {lbl}', ts, w0, time.time())
                    snaps[lbl] = snapshot(m, lbl, ts)
                    del verify_pending[lbl]

            # 1. impedance loop (pom, nominal, K, shaping, write)
            lo = loop.step(ts)
            # 2. monitoring reads
            t_wall = time.time()
            row, errors, read_s = read_all(comps, sources, all_counts)
            row['pom'] = lo['pom']
            row['man_des'] = nominal.last_sample or io.invalid_sample(io.RB_FIELDS)
            for s_, e in errors.items():
                if e:
                    tgt = pend_counts if pend.is_pending(s_) else err_counts
                    tgt[s_] = tgt.get(s_, 0) + 1
            pend_flags = {s_: pend.is_pending(s_) for s_ in PENDING_SOURCES}
            pend_trip = pend.update(row, errors, time.time())
            _, sig = safety.check(row, wo_done, seg)      # recorded only
            trips = [f'read error {s_}: {e}' for s_, e in errors.items() if e and not pend.is_pending(s_)]
            if lo['error']:
                err_counts['loop'] = err_counts.get('loop', 0) + 1
                trips.append(f'loop: {lo["error"]}')
            ui_ts = row['uav_input'][0]['ts']
            if np.isfinite(ui_ts) and ui_ts != last_ui_ts:
                last_ui_ts, last_ui_change = ui_ts, time.time()
            if time.time() - last_ui_change > STALE_S:
                trips.append(f'uav_input.ts stale for {time.time() - last_ui_change:.2f} s (connection lost)')
            if pend_trip is not None:
                trips.append(pend_trip)

            lg.tail.poll()
            last = lg.tail.rows[-1] if lg.tail.n else (math.nan,) * len(ft_log.COLS)
            rec.add_scalar('i', i)
            rec.add_scalar('t_nominal', ts)
            rec.add_scalar('t_wall', t_wall)
            rec.add_scalar('t_mono', time.monotonic())
            rec.add_scalar('loop.t_start_mono', lo['t_start_mono'])
            rec.add_scalar('loop.period_s', math.nan if lo['period_s'] is None else lo['period_s'])
            rec.add_scalar('loop.read_pom_s', lo['read_pom_s'])
            rec.add_scalar('loop.nominal_s', lo['nominal_s'])
            rec.add_scalar('loop.write_s', lo['write_s'])
            rec.add_scalar('loop.error', lo['error'] or '')
            rec.add_scalar('loop.nominal_live', bool(lo['nominal_live']))
            for k in ('p_d', 'v_d', 'a_d', 'K', 'K_v', 'p_r', 'v_r', 'a_r'):
                rec.add_scalar(f'loop.{k}', np.asarray(lo[k], float))
            rec.add_scalar('read_s', read_s)
            rec.add_scalar('late_s', (t_wall - t0) - ts)
            rec.add_scalar('goto_idx', gi)
            rec.add_scalar('ft.n', lg.tail.n)
            for c, v in zip(ft_log.COLS, last):
                rec.add_scalar(f'ft.last.{c}', v)
            for s_, v in pend_flags.items():
                rec.add_scalar(f'pending.{s_}', v)
            for k, v in sig.items():
                rec.add_scalar(f'safety.{k}', v)
            for src, sample in row.items():
                rec.add(src, sample)
                rec.add_scalar(f'{src}.error', errors.get(src, ''))

            if i % 50 == 0:
                p = row['pom'][0]['pos']; f = row['ext_wrench'][0]['force']
                print(f"t {ts:5.1f} pos [{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}] x_d {lo['p_d'][0]:.3f} "
                      f"live {int(lo['nominal_live'])} d {lo['p_d'][0] - p[0]:+.3f} K {lo['K'].tolist()} "
                      f"f_ext [{f[0]:.2f} {f[1]:.2f} {f[2]:.2f}] ft_fx {last[2]:+.3f} "
                      f"w [{sig['w_min']:.1f},{sig['w_max']:.1f}] write {1e3 * lo['write_s']:.1f} ms "
                      f'late {(t_wall - t0) - ts:.3f}', flush=True)

            if trips and meta['abort'] is None:
                meta['abort'] = dict(t_nominal=ts, t_wall=t_wall, reasons=trips,
                                     signals={k: (None if isinstance(v, float) and math.isnan(v) else v)
                                              for k, v in sig.items()})
                if lo['error'] or not lo['written']:
                    print(f'[ABORT software error] t={ts:.2f}: {trips} -> 06a chain, retreat, land, stop()', flush=True)
                    meta['restore'] = restore_06a_chain(m)
                    flight.retreat(m, ev, ts)
                    landed = True
                    break
                print(f'[ABORT software error] t={ts:.2f}: {trips} -> retreat + land through the loop', flush=True)
                r_args, l_args = retreat_args(lo['pom'][0]['pos'])
                w0 = time.time(); flight.goto(m, r_args)
                ev('ABORT retreat goto', ts, w0, time.time(), {'args': list(r_args)})
                abort_land = dict(t=ts, land_args=l_args, land_sent=False,
                                  end=ts + SAFETY['retreat_s'] + SAFETY['land_s'] + 1.0)

            if PACE:
                target = (i + 1) * DT
                elapsed = time.time() - t0
                if target > elapsed:
                    time.sleep(target - elapsed)
        landed = True
        try:
            meta['verify']['before_stop'] = setup_06a.verify_chain(m, None, writer.last[0])
        except Exception as e:
            meta['verify']['before_stop'] = {'error': f'{type(e).__name__}: {e}'}
        snaps['before_stop'] = snapshot(m, 'before_stop', cfg['tf'])
    except BaseException as e:
        error = ''.join(traceback.format_exception(type(e), e, e.__traceback__))
        raise
    finally:
        try:
            if not landed:
                safe_land(m, ev, meta)
        finally:
            try:
                w0 = time.time(); m.stop(); ev('stop', -1.0, w0, time.time())
            finally:
                lg.stop()
                if where == 'host':
                    meta['container_logs'] = fetch_logs(OUT_DIR)
                meta['rtf']['end'] = read_rtf(where)
                meta['ft_logger'] = lg.info
                meta['finished_unix'] = time.time()
                meta['error'] = error
                meta['read_error_counts'] = err_counts
                meta['read_error_counts_pending'] = pend_counts
                meta['read_error_counts_all'] = all_counts
                meta['pending'] = pend.summary()
                jdump(meta, 'meta.json', OUT_DIR)
                jdump(events, 'events.json', OUT_DIR)
                jdump(snaps, 'snapshots.json', OUT_DIR)
                arrays = rec.to_arrays() if rec.cols else {}
                np.savez(os.path.join(OUT_DIR, NPZ_NAME), **arrays, meta_json=json.dumps(meta, default=str),
                         events_json=json.dumps(events, default=str), snapshots_json=json.dumps(snaps, default=str))
                print(f'saved {len(arrays.get("i", []))} samples, F/T {lg.info.get("n_messages")} msgs '
                      f'({lg.info.get("n_bad")} bad) to {OUT_DIR}; abort={meta["abort"]} '
                      f'RTF start {meta["rtf"]["start"].get("window")} end {meta["rtf"]["end"].get("window")}',
                      flush=True)
    return 1 if meta['abort'] else 0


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


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true',
                    help='on the ground: impedance chain, ground loop, F/T stream, phynt af=0 probe; no flight')
    ap.add_argument('--container', action='store_true', help='genomixd at localhost:8080 (inside the container)')
    a = ap.parse_args(argv)
    try:
        where, host = resolve_target(a.container)
    except acados_env.AcadosEnvError as e:
        print(e, file=sys.stderr)
        return 2
    print(f'[t05] where={where} genomix_host={host or "localhost:8080"} mode={MODE}', flush=True)
    return (run_check if a.check else run_flight)(where=where, host=host)


if __name__ == '__main__':
    sys.exit(main())
