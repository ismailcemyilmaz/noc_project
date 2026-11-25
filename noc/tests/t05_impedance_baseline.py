"""
t05_impedance_baseline — fixed-gain impedance controller in steady wall contact.

uavpos already implements f = m a_d + Kp (p_d - p) + Kv (v_d - v) + m g with Kixy = 0; here it
tracks maneuver/desired directly (setup_06a mode 'impedance': AF out of the reference chain,
phynt WO only). Gains stay at the 06a defaults (Kpxy 5, Kvxy 7, Kpz 25, Kvz 18, Kixy 0, Kiz 1);
no gain change, no ramp. Prediction in steady contact: F = Kpxy * d0 = 5 * 0.184 = 0.92 N.

Pre-registered criteria: noc/config/t05_impedance_baseline_criteria.json (committed before the
flight; change_log). Analysis: noc/analysis/a05_impedance_baseline.py.

Scenario (SCENARIO below, recorded in meta.json['scenario']; nominal wall s). The approach is
the t04 (admittance) approach: same target x = 1.55 (06a BODY_X_CONTACT), same 2 s maneuver
duration, from the same free hover point x = 1.2, so both modes meet the wall under the same
condition. Only the hold is longer (30 s).
   2  goto (0, 0, 1) 5 s        takeoff
  10  goto (1.2, 0, 1) 4 s      free hover
  20  phynt.set_wo_zero(2 s)    WO calibration
  26-34 FREE1                   F/T bias
  34  goto (1.55, 0, 1) 2 s     contact approach (as t04)
  36-66                         30 s contact hold (CONTACT window 44-66: settled part, as t04 starts at 44)
  66  goto (1.2, 0, 1) 3 s      retreat
  72-80 FREE2
  80  goto (0, 0, 0) 5 s        land
  88  stop()

No safety layer on the contact: aborts happen ONLY on software errors (a read error of a
non-pending source, a write/goto exception, uav_input not advancing for STALE_S = lost
connection, a pending source not ready). Force, lateral force, segment error and rotor speeds
are computed by flight.Safety, recorded, and never trip.

F/T: noc/experiments/log_ft.sh records /noc/ee_ft into <out>/ft.log. From the host it runs in
the container through `docker exec tk3lab setsid -w ...` (pid file next to ft.log, stopped with
kill -TERM of its process group); with --container it runs locally. Takeoff is refused if fewer
than FT_MIN_MSGS messages arrive within FT_WAIT_S after start().

Logged (50 Hz npz + component logs): pom state, maneuver desired, uavpos.get_reference,
uav_input, phynt external_wrench (f_ext) and desired, rotor speeds, last F/T sample, safety signals.
meta.rtf.start / .end: Gazebo /stats (noc/common/rtf.py), recorded only.
Software error while flying -> blocking retreat + land, then 06a stop().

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
from noc.common.flight import (SAFETY, Safety, components, read_all, jdump, git_rev, snapshot, make_ev, retreat)
# SAFETY / Safety: signals only (recorded in the npz as safety.*); t05 never trips on them.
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
CHECK_GROUND_S = 2.0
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
    s = flight.all_sources(phynt)
    s['uavpos_ref'] = ('uavpos', setup_06a.read_uavpos_get_reference, io.RB_FIELDS)
    return s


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
              fetch_logs=flight.fetch_container_logs, read_rtf=rtf_mod.read_rtf, probe_idle=False):
    os.makedirs(CHECK_DIR, exist_ok=True)
    cfg = load_criteria()
    res = dict(where=where, genomix_host=host, mode=MODE, rtf={'start': read_rtf(where)}, model=ft_log.model_info())
    lg = make_logger(os.path.join(CHECK_DIR, FT_NAME), where)
    lg.start()
    m = _load(load, CHECK_DIR, host)
    comps, sources = components(m), sources_for(m.phynt)
    bad, ft_ok, chain_ok = ['preflight not run'], None, False
    try:
        check_contact_x(m)
        res['setup_06a'] = setup_06a.setup(m, MODE)
        m.start()
        # F/T first: independent of the controller chain (an exception later must not hide it)
        res['ft_stream'] = lg.wait_stream(FT_MIN_MSGS, FT_WAIT_S)
        ft_ok = res['ft_stream']['ok']
        try:
            res['after_start'] = setup_06a.after_start(m, MODE)
            chain_ok = True
        except setup_06a.ModeError as e:
            res['after_start'] = dict(e.report, refused=str(e))
            print(f'[check] impedance chain refused: {e}', flush=True)
            if probe_idle:
                res['probe_idle_reference'] = setup_06a.probe_idle_reference(m)
        time.sleep(0.5 if PACE else 0.0)
        res['preflight'] = io.preflight(comps, sources)
        bad = classify_preflight(res['preflight'])
        w1 = time.time(); time.sleep(CHECK_GROUND_S if PACE else 0.05)
        g = ft_window(lg, w1, time.time())
        res['ft_ground'] = g
        if g.get('n', 0) > 1:
            ft_summary(g, 'ground')
        res['verify_end'] = setup_06a.verify_chain(m)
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
    ok = not bad and ft_ok is True and chain_ok and 'error' not in res
    fs = res.get('ft_stream') or {}
    ft_txt = ('not checked (aborted before the stream check)' if ft_ok is None else
              f'{"OK" if ft_ok else "FAILED"} ({fs.get("n")} msgs within {fs.get("waited_s", 0):.2f} s, '
              f'need {fs.get("n_min")})')
    a = res.get('after_start') or {}
    print(f'[check] where={where} mode={MODE}: non-pending reads {"OK" if not bad else "FAILED " + str(bad)}; '
          f'F/T stream {ft_txt}, {lg.info.get("n_messages")} msgs in total; '
          f'impedance chain {"OK" if chain_ok else "REFUSED: " + str(a.get("refused", a.get("error")))[:160]}; '
          f'RTF start {res["rtf"]["start"].get("window")} end {res["rtf"]["end"].get("window")}', flush=True)
    return 0 if ok else 1


# ---------------------------------------------------------------- flight
def run_flight(load=setup_06a.load_06a, where='container', host=None, make_logger=make_ft_logger,
               fetch_logs=flight.fetch_container_logs, read_rtf=rtf_mod.read_rtf):
    os.makedirs(OUT_DIR, exist_ok=True)
    cfg = load_criteria()
    meta = dict(git_rev=git_rev(), where=where, genomix_host=host, mode=MODE, criteria_file=CRITERIA,
                criteria=cfg['raw'], scenario=cfg['scenario'], dt=DT, stale_s=STALE_S,
                abort_policy='software errors only (read error of a non-pending source, write/goto exception, '
                             'uav_input stale > stale_s, pending source not ready); Safety signals recorded, never trip', model_06a=setup_06a.MODEL_06A, model=ft_log.model_info(),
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
    landed_safely = False
    try:
        check_contact_x(m)
        w0 = time.time(); meta['setup_06a'] = setup_06a.setup(m, MODE); ev('setup', -1.0, w0, time.time())
        w0 = time.time(); m.start(); ev('start', -1.0, w0, time.time())
        meta['ft_stream'] = lg.wait_stream(FT_MIN_MSGS, FT_WAIT_S)
        print(f'[ft] stream check: {meta["ft_stream"]}', flush=True)
        if not meta['ft_stream']['ok']:
            raise RuntimeError(f'F/T stream: {meta["ft_stream"]["n"]} msgs < {FT_MIN_MSGS} within {FT_WAIT_S} s '
                               f'(logger exit {meta["ft_stream"]["logger_exit"]}); no takeoff')
        w0 = time.time()
        try:
            meta['after_start'] = setup_06a.after_start(m, MODE)
        except setup_06a.ModeError as e:
            meta['after_start'] = dict(e.report, refused=str(e))
            raise RuntimeError(f'impedance chain refused, no takeoff: {e}') from e
        finally:
            ev('after_start', -1.0, w0, time.time())
        meta['preflight'] = io.preflight(comps, sources)
        bad = classify_preflight(meta['preflight'])
        jdump(meta['preflight'], 'preflight.json', OUT_DIR)
        if bad:
            raise RuntimeError(f'preflight failed for non-pending sources {bad}; no takeoff')
        pend.seed(meta['preflight'])
        snaps['after_start'] = snapshot(m, 'after_start', 0.0)

        p0 = io.read_pom(m.pom)[0]['pos']
        seg = (np.asarray(p0, float), np.asarray(p0, float))
        gotos, windows = cfg['gotos'], cfg['windows']
        N = int(round(cfg['tf'] / DT))
        wo_done, gi = False, 0
        last_ui_ts, last_ui_change = math.nan, time.time()
        win_state = {k: None for k in windows}
        verify_pending = dict(VERIFY_AT)
        t0 = time.time()
        for i in range(N):
            ts = i * DT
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
            for name, (a, b) in windows.items():
                st = win_state[name]
                if st is None and ts >= a:
                    win_state[name] = time.time()
                    ev(f'window {name} start', ts, win_state[name], win_state[name])
                elif isinstance(st, float) and ts >= b:
                    w1 = time.time()
                    ev(f'window {name} end', ts, w1, w1)
                    s = ft_window(lg, st, w1)
                    s.update(wall=(st, w1))
                    meta['ft_live'][name] = s
                    if s.get('n', 0) > 1:
                        ft_summary(s, name)
                    win_state[name] = 'done'
            for lbl, t_v in list(verify_pending.items()):
                if ts >= t_v:
                    w0 = time.time()
                    try:
                        meta['verify'][lbl] = setup_06a.verify_chain(m)
                    except Exception as e:   # recorded; the flight goes on
                        meta['verify'][lbl] = {'error': f'{type(e).__name__}: {e}'}
                    ev(f'verify_chain {lbl}', ts, w0, time.time())
                    snaps[lbl] = snapshot(m, lbl, ts)
                    del verify_pending[lbl]

            t_wall = time.time()
            row, errors, read_s = read_all(comps, sources, all_counts)
            for s_, e in errors.items():
                if e:
                    tgt = pend_counts if pend.is_pending(s_) else err_counts
                    tgt[s_] = tgt.get(s_, 0) + 1
            pend_flags = {s_: pend.is_pending(s_) for s_ in PENDING_SOURCES}
            pend_trip = pend.update(row, errors, time.time())
            _, sig = safety.check(row, wo_done, seg)      # recorded only: no force / rotor / segment trip
            trips = [f'read error {s_}: {e}' for s_, e in errors.items() if e and not pend.is_pending(s_)]
            ui_ts = row['uav_input'][0]['ts']
            if np.isfinite(ui_ts) and ui_ts != last_ui_ts:
                last_ui_ts, last_ui_change = ui_ts, time.time()
            if time.time() - last_ui_change > STALE_S:
                trips.append(f'uav_input.ts stale for {time.time() - last_ui_change:.2f} s (connection lost)')
            lg.tail.poll()
            last = lg.tail.rows[-1] if lg.tail.n else (math.nan,) * len(ft_log.COLS)
            rec.add_scalar('i', i)
            rec.add_scalar('t_nominal', ts)
            rec.add_scalar('t_wall', t_wall)
            rec.add_scalar('t_mono', time.monotonic())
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
                rec.add_scalar(f'{src}.error', errors[src])

            if i % 50 == 0:
                p = row['pom'][0]['pos']; f = row['ext_wrench'][0]['force']
                xd = row['man_des'][0]['pos'][0]
                print(f't {ts:5.1f} pos [{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}] x_d {xd:.3f} d {xd - p[0]:+.3f} '
                      f'f_ext [{f[0]:.2f} {f[1]:.2f} {f[2]:.2f}] ft_fx {last[2]:+.3f} ft_n {lg.tail.n} '
                      f"f_cmd_xy {sig['f_cmd_xy']:.2f} w [{sig['w_min']:.1f},{sig['w_max']:.1f}] "
                      f'late {(t_wall - t0) - ts:.3f}', flush=True)

            if pend_trip is not None:
                trips = trips + [pend_trip]
            if trips:
                meta['abort'] = dict(t_nominal=ts, t_wall=t_wall, reasons=trips,
                                     signals={k: (None if isinstance(v, float) and math.isnan(v) else v)
                                              for k, v in sig.items()})
                print(f'[ABORT software error] t={ts:.2f}: {trips} -> retreat, land, stop()', flush=True)
                retreat(m, ev, ts)
                landed_safely = True
                break

            if PACE:
                target = (i + 1) * DT
                elapsed = time.time() - t0
                if target > elapsed:
                    time.sleep(target - elapsed)
        landed_safely = True
        try:
            meta['verify']['before_stop'] = setup_06a.verify_chain(m)
        except Exception as e:
            meta['verify']['before_stop'] = {'error': f'{type(e).__name__}: {e}'}
        snaps['before_stop'] = snapshot(m, 'before_stop', cfg['tf'])
    except BaseException as e:
        error = ''.join(traceback.format_exception(type(e), e, e.__traceback__))
        raise
    finally:
        try:
            if not landed_safely:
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
    """After an exception: if the robot is airborne, retreat from the wall and land (blocking)
    before 06a stop() cuts the rotors. Failures are recorded, never raised."""
    try:
        z = io.read_pom(m.pom)[0]['pos'][2]
        meta['safe_land'] = dict(z=float(z))
        if np.isfinite(z) and z > SAFETY['z_fly']:
            retreat(m, ev, -1.0)
            meta['safe_land']['done'] = True
    except Exception as e:
        meta['safe_land'] = {'error': f'{type(e).__name__}: {e}'}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='on the ground: impedance chain + preflight + F/T stream, no flight')
    ap.add_argument('--container', action='store_true', help='genomixd at localhost:8080 (inside the container)')
    ap.add_argument('--probe-idle-reference', action='store_true',
                    help='with --check, on the ground: connect uavpos to the idle maneuver/desired for 2 s, '
                         'log what uavpos does, reconnect phynt/desired (opt-in)')
    a = ap.parse_args(argv)
    try:
        where, host = resolve_target(a.container)
    except acados_env.AcadosEnvError as e:
        print(e, file=sys.stderr)
        return 2
    print(f'[t05] where={where} genomix_host={host or "localhost:8080"} mode={MODE}', flush=True)
    if a.check:
        return run_check(where=where, host=host, probe_idle=a.probe_idle_reference)
    if a.probe_idle_reference:
        print('--probe-idle-reference needs --check', file=sys.stderr)
        return 2
    return run_flight(where=where, host=host)


if __name__ == '__main__':
    sys.exit(main())
