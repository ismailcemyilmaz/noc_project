"""
t05a_gain_probe — does uavpos.set_servo_gain work in flight, and how long does it take?

Smallest flight that answers the open points of noc/docs/impedance_notes.md §1/§3:
hover, no contact; Kpxy 5 -> 6 -> 5 with a read-back after every call; then
N_REPEAT write+read pairs with unchanged gains (one per 50 Hz cycle) for the latency
statistics. Pre-registered criteria: noc/config/t05a_gain_probe_criteria.json
(p95 of set+get < 10 ms; every read-back equals the command).

noc defaults: setup_06a.setup (rotor_measure fix), flight.goto (ack=True), flight.Safety.
The 06a chain is unchanged (uavpos.reference <- phynt/desired, AF on).

Scenario (nominal time, s):
   2  goto (0, 0, 1)   takeoff, 5 s
  15  Kpxy 5 -> 6      set_servo_gain + get_servo_parameters, timed separately
  25  Kpxy 6 -> 5
  35  N_REPEAT x (set unchanged gains + read back), one pair per cycle (ends 39)
  45  goto (0, 0, 0)   land, 5 s
  55  stop()
Every set sends all 6 gains: the values read back after setup, with only Kpxy changed.
A failing call or a read-back mismatch aborts: retreat, land, stop().

Where it runs (recorded in meta.where):
  host      (default when GENOMIX_HOST is set): genomix over the Docker bridge,
            component logs copied out with `docker cp` after stop().
  container (--container, or GENOMIX_HOST unset): genomixd at localhost:8080.

HOST, after simulation.sh is up and Gazebo Play pressed:
  export GENOMIX_HOST=$(docker inspect tk3lab --format '{{.NetworkSettings.Networks.bridge.IPAddress}}'):8080
  .venv/bin/python -m noc.tests.t05a_gain_probe --check && .venv/bin/python -m noc.tests.t05a_gain_probe
CONTAINER (T2):
  cd /shared-workspace && python3 -m noc.tests.t05a_gain_probe --container --check \
      && python3 -m noc.tests.t05a_gain_probe --container
Output: logs/noc/t05a_gain_probe/ (flight) or logs/noc/t05a_check/ (check).
Exit code: 0 = completed and latency criterion met, 1 = aborted / check failed / criterion missed.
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
from noc.common import setup_06a
from noc.common import telekyb_io as io
from noc.common.flight import (SAFETY, Safety, components, all_sources, read_all, jdump, git_rev,
                               make_ev, retreat)

REPO = setup_06a.REPO
OUT_DIR = os.path.join(REPO, 'logs', 'noc', 't05a_gain_probe')
CHECK_DIR = os.path.join(REPO, 'logs', 'noc', 't05a_check')
BASELINE = os.path.join(REPO, 'noc', 'config', 'af_on_baseline.json')
CRITERIA = os.path.join(REPO, 'noc', 'config', 't05a_gain_probe_criteria.json')
NPZ_NAME = 't05a_gain_probe.npz'

DT = 0.02
WAYPOINTS = [
    (2.0, (0.0, 0.0, 1.0, 0, 5.0)),     # takeoff, hover
    (45.0, (0.0, 0.0, 0.0, 0, 5.0)),    # land
]
KPXY_SCHEDULE = [(15.0, 6.0), (25.0, 5.0)]
T_REPEAT = 35.0
N_REPEAT = 200
TF = 55.0
WIN_PRE, WIN_POST = 2.0, 3.0           # s, position-jump windows around each change

CALL_NONE, CALL_CHANGE, CALL_REPEAT, CALL_CHECK = 0, 1, 2, 3


class GainMismatch(RuntimeError):
    pass


# ---------------------------------------------------------------- config
def load_json(path):
    with open(path) as f:
        return json.load(f)


def baseline_gains(path=BASELINE):
    u = load_json(path)['uavpos']
    return {f: float(u[f]) for f in io.SERVO_GAIN_FIELDS}


def criteria(path=CRITERIA):
    c = load_json(path)
    return dict(p95_ms=float(c['latency']['p95_set_plus_get_ms_max']), rtol=float(c['readback']['rtol']))


def resolve_target(force_container=False, environ=None):
    """('host', '<ip>:<port>') when GENOMIX_HOST is set and --container is not given,
    else ('container', None) = genomixd at localhost:8080."""
    env = os.environ if environ is None else environ
    if force_container or not env.get('GENOMIX_HOST'):
        return 'container', None
    return 'host', acados_env.genomix_host(env)


# ---------------------------------------------------------------- gain helpers
def gains_equal(read, cmd, rtol):
    det = {f: math.isclose(read[f], cmd[f], rel_tol=rtol, abs_tol=1e-15) for f in io.SERVO_GAIN_FIELDS}
    return all(det.values()), det


def gain_command(base, kpxy):
    cmd = dict(base)
    cmd['Kpxy'] = float(kpxy)
    return cmd


def set_and_read(uavpos, cmd, kind, t_nom, calls, rtol):
    """One timed set_servo_gain and one timed get_servo_parameters. Appends a record to
    ``calls``; raises the genomix exception or GainMismatch after recording it."""
    rec = dict(kind=kind, t_nominal=t_nom, t_wall=time.time(), cmd=dict(cmd),
               set_s=None, get_s=None, verify=None, detail=None, error=None)
    calls.append(rec)
    try:
        p0 = time.perf_counter()
        reply = uavpos.set_servo_gain({'gain': dict(cmd)})
        rec['set_s'] = time.perf_counter() - p0
        rec['reply'] = repr(reply)[:200]
        p0 = time.perf_counter()
        back = io.read_uavpos_servo_gain(uavpos)
        rec['get_s'] = time.perf_counter() - p0
    except Exception as e:
        rec['error'] = f'{type(e).__name__}: {e}'
        raise
    ok, det = gains_equal(back, cmd, rtol)
    rec.update(verify=ok, detail=det, read_back=back)
    if not ok:
        raise GainMismatch(f'get_servo_parameters after set (Kpxy={cmd["Kpxy"]}): mismatch {det} read {back}')
    return rec


def check_initial_gains(m, base, rtol):
    read = io.read_uavpos_servo_gain(m.uavpos)
    ok, det = gains_equal(read, base, rtol)
    if not ok:
        raise GainMismatch(f'uavpos gains after setup differ from {BASELINE}: {det} read={read}')
    return read, dict(ok=ok, detail=det, read=read)


# ---------------------------------------------------------------- statistics
def _stats(x_ms):
    x = np.asarray([v for v in x_ms if v is not None and np.isfinite(v)], float)
    if x.size == 0:
        return dict(n=0, mean=None, p95=None, max=None)
    return dict(n=int(x.size), mean=float(x.mean()), p95=float(np.percentile(x, 95)), max=float(x.max()))


def latency_summary(calls, p95_max_ms, kinds=(CALL_CHANGE, CALL_REPEAT)):
    sel = [c for c in calls if c['kind'] in kinds and c['set_s'] is not None and c['get_s'] is not None]
    set_ms = [1e3 * c['set_s'] for c in sel]
    get_ms = [1e3 * c['get_s'] for c in sel]
    pair_ms = [s + g for s, g in zip(set_ms, get_ms)]
    out = dict(set_ms=_stats(set_ms), get_ms=_stats(get_ms), set_plus_get_ms=_stats(pair_ms),
               criterion_p95_ms=p95_max_ms)
    p95 = out['set_plus_get_ms']['p95']
    out['pass'] = bool(p95 is not None and p95 < p95_max_ms)
    return out


def jump_summary(t, pos, thrust_xy, t_changes, pre=WIN_PRE, post=WIN_POST):
    """Per change time t_c (same clock as t): deviation from the pre-window mean and
    per-sample steps, in [t_c-pre, t_c) and [t_c, t_c+post]. Descriptive only."""
    t, pos, fxy = np.asarray(t, float), np.asarray(pos, float), np.asarray(thrust_xy, float)
    res = []
    for tc in t_changes:
        a = (t >= tc - pre) & (t < tc)
        b = (t >= tc) & (t <= tc + post)
        if a.sum() < 2 or b.sum() < 2:
            res.append(dict(t_change=tc, note='window too short'))
            continue
        p_ref = np.nanmean(pos[a], axis=0)

        def win(mask, lead_in):
            idx = np.flatnonzero(mask)
            # steps: include the transition from the last sample before the window (post window),
            # so a jump exactly at t_c is counted
            sidx = np.r_[idx[0] - 1, idx] if (lead_in and idx[0] > 0) else idx
            dev = np.linalg.norm(pos[idx] - p_ref, axis=1)
            step = np.linalg.norm(np.diff(pos[sidx], axis=0), axis=1)
            fstep = np.abs(np.diff(fxy[sidx]))
            return dict(max_dev_m=float(np.nanmax(dev)), max_step_m=float(np.nanmax(step)),
                        max_thrust_xy_step_N=float(np.nanmax(fstep)) if fstep.size else None,
                        thrust_xy_range_N=float(np.nanmax(fxy[idx]) - np.nanmin(fxy[idx])))
        res.append(dict(t_change=tc, pre=win(a, False), post=win(b, True)))
    return res


# ---------------------------------------------------------------- check mode
def run_check(load=setup_06a.load_06a, where='container', host=None, fetch_logs=flight.fetch_container_logs):
    os.makedirs(CHECK_DIR, exist_ok=True)
    crit = criteria()
    m = load(CHECK_DIR, host) if host else load(CHECK_DIR)
    comps = components(m)
    sources = all_sources(m.phynt)
    res = dict(where=where, genomix_host=host, sources=io.describe_sources(sources))
    calls = []
    ok_gain = False
    try:
        res['setup_06a'] = setup_06a.setup(m)
        read, res['initial_gains'] = check_initial_gains(m, baseline_gains(), crit['rtol'])
        m.start()
        time.sleep(1.0)
        res['preflight'] = io.preflight(comps, sources)
        # unchanged gains, on the ground: tests the round trip only
        set_and_read(m.uavpos, dict(read), CALL_CHECK, 0.0, calls, crit['rtol'])
        ok_gain = True
    except Exception as e:
        res['error'] = ''.join(traceback.format_exception(type(e), e, e.__traceback__))
        print(f'[check] ERROR {type(e).__name__}: {e}', flush=True)
    finally:
        try:
            m.stop()
        finally:
            if where == 'host':
                res['container_logs'] = fetch_logs(CHECK_DIR)
            res['gain_calls'] = calls
            jdump(res, 'check.json', CHECK_DIR)
    pf = res.get('preflight') or {}
    reads_ok = bool(pf) and all(v['ok'] for v in pf.values())
    c = calls[-1] if calls else {}
    print(f'[check] where={where} reads {"ALL OK" if reads_ok else "FAILED"}; gain round trip: {ok_gain} '
          f'(set {1e3 * (c.get("set_s") or math.nan):.2f} ms, get {1e3 * (c.get("get_s") or math.nan):.2f} ms)',
          flush=True)
    return 0 if (reads_ok and ok_gain) else 1


# ---------------------------------------------------------------- flight
def run_flight(load=setup_06a.load_06a, where='container', host=None, fetch_logs=flight.fetch_container_logs):
    os.makedirs(OUT_DIR, exist_ok=True)
    crit = criteria()
    m = load(OUT_DIR, host) if host else load(OUT_DIR)
    comps = components(m)
    sources = all_sources(m.phynt)
    rec = io.Recorder()
    events, calls = [], []
    ev = make_ev(events)
    safety = Safety(SAFETY)
    meta = dict(git_rev=git_rev(), where=where, genomix_host=host, model_06a=setup_06a.MODEL_06A,
                tf=TF, dt=DT, waypoints=WAYPOINTS, kpxy_schedule=KPXY_SCHEDULE, t_repeat=T_REPEAT,
                n_repeat=N_REPEAT, criteria_file=CRITERIA, criteria=crit, baseline=BASELINE,
                safety=SAFETY, safety_version=flight.SAFETY_VERSION, sources=io.describe_sources(sources),
                goto_mode='ack=True', seed=None, seed_note='no RNG in this script; simulator has no recorded seed',
                started_unix=time.time(), abort=None)
    error = None
    err_counts = {}
    change_walls = []
    try:
        w0 = time.time(); meta['setup_06a'] = setup_06a.setup(m); ev('setup', -1.0, w0, time.time())
        base, meta['initial_gains'] = check_initial_gains(m, baseline_gains(), crit['rtol'])
        w0 = time.time(); m.start(); ev('start', -1.0, w0, time.time())
        meta['preflight'] = io.preflight(comps, sources)
        jdump(meta['preflight'], 'preflight.json', OUT_DIR)

        p0 = io.read_pom(m.pom)[0]['pos']
        seg = (p0.copy(), p0.copy())
        expected = dict(base)
        kpxy = expected['Kpxy']
        wp_idx = k_idx = n_rep = 0
        t0 = time.time()
        for i in range(int(round(TF / DT))):
            ts = i * DT
            if wp_idx < len(WAYPOINTS) and ts >= WAYPOINTS[wp_idx][0]:
                args = WAYPOINTS[wp_idx][1]
                w0 = time.time(); r = flight.goto(m, args)
                ev('maneuver.goto(ack)', ts, w0, time.time(), {'args': list(args), 'reply': repr(r)[:200]})
                seg = (seg[1], np.array(args[:3], float))
                wp_idx += 1

            kind, set_s, get_s = CALL_NONE, math.nan, math.nan
            gain_abort = None
            try:
                if k_idx < len(KPXY_SCHEDULE) and ts >= KPXY_SCHEDULE[k_idx][0]:
                    kind = CALL_CHANGE
                    expected = gain_command(base, KPXY_SCHEDULE[k_idx][1])
                    r = set_and_read(m.uavpos, expected, kind, ts, calls, crit['rtol'])
                    kpxy = expected['Kpxy']
                    k_idx += 1
                    change_walls.append(r['t_wall'])
                    ev(f'set_servo_gain Kpxy={kpxy}', ts, r['t_wall'], r['t_wall'] + r['set_s'],
                       {'set_ms': 1e3 * r['set_s'], 'get_ms': 1e3 * r['get_s']})
                elif ts >= T_REPEAT and n_rep < N_REPEAT:
                    kind = CALL_REPEAT
                    r = set_and_read(m.uavpos, expected, kind, ts, calls, crit['rtol'])
                    n_rep += 1
                    if n_rep in (1, N_REPEAT):
                        ev(f'set_servo_gain repeat {n_rep}/{N_REPEAT}', ts, r['t_wall'], r['t_wall'] + r['set_s'])
                if kind != CALL_NONE:
                    set_s, get_s = calls[-1]['set_s'], calls[-1]['get_s']
            except Exception as e:   # recorded in calls; abort below
                gain_abort = f'{type(e).__name__}: {e}'

            t_wall = time.time()
            row, errors, read_s = read_all(comps, sources, err_counts)
            trips, sig = safety.check(row, False, seg)   # no set_wo_zero in t05a -> f_ext check off
            rec.add_scalar('i', i)
            rec.add_scalar('t_nominal', ts)
            rec.add_scalar('t_wall', t_wall)
            rec.add_scalar('t_mono', time.monotonic())
            rec.add_scalar('read_s', read_s)
            rec.add_scalar('late_s', (t_wall - t0) - ts)
            rec.add_scalar('wp_idx', wp_idx)
            rec.add_scalar('kpxy_cmd', kpxy)
            rec.add_scalar('gain_call.kind', kind)
            rec.add_scalar('gain_call.set_s', set_s if set_s is not None else math.nan)
            rec.add_scalar('gain_call.get_s', get_s if get_s is not None else math.nan)
            for k, v in sig.items():
                rec.add_scalar(f'safety.{k}', v)
            for src, sample in row.items():
                rec.add(src, sample)
                rec.add_scalar(f'{src}.error', errors[src])

            if i % 50 == 0:
                p = row['pom'][0]['pos']
                print(f"t {ts:5.1f} pos [{p[0]:.3f} {p[1]:.3f} {p[2]:.3f}] Kpxy {kpxy:g} "
                      f"f_cmd_xy {sig['f_cmd_xy']:.3f} w [{sig['w_min']:.1f},{sig['w_max']:.1f}] "
                      f"late {(t_wall - t0) - ts:.3f}", flush=True)

            if gain_abort is not None:
                trips = trips + [f'set_servo_gain: {gain_abort}']
            if trips:
                meta['abort'] = dict(t_nominal=ts, t_wall=t_wall, reasons=trips)
                print(f'[SAFETY] TRIP at t={ts:.2f}: {trips} -> retreat, land, stop()', flush=True)
                retreat(m, ev, ts)
                break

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
            arrays = rec.to_arrays() if rec.cols else {}
            meta['latency'] = latency_summary(calls, crit['p95_ms'])
            if arrays:
                thrust = arrays['uav_input.thrust']
                meta['position_jump'] = jump_summary(
                    arrays['t_wall'], arrays['pom.pos'], np.hypot(thrust[:, 0], thrust[:, 1]), change_walls)
            meta['finished_unix'] = time.time()
            meta['error'] = error
            meta['read_error_counts'] = err_counts
            meta['n_gain_calls'] = len(calls)
            jdump(meta, 'meta.json', OUT_DIR)
            jdump(events, 'events.json', OUT_DIR)
            jdump(calls, 'gain_calls.json', OUT_DIR)
            np.savez(os.path.join(OUT_DIR, NPZ_NAME), **arrays,
                     meta_json=json.dumps(meta, default=str), events_json=json.dumps(events, default=str),
                     gain_calls_json=json.dumps(calls, default=str))
            lat = meta['latency']
            print(f"saved {len(arrays.get('i', []))} samples, {len(calls)} gain calls to {OUT_DIR}; "
                  f"abort={meta['abort']}", flush=True)
            for k in ('set_ms', 'get_ms', 'set_plus_get_ms'):
                print(f'  {k:16s} {lat[k]}', flush=True)
            print(f"  latency criterion p95(set+get) < {crit['p95_ms']} ms: "
                  f"{'PASS' if lat['pass'] else 'FAIL'}", flush=True)
            for j in meta.get('position_jump', []):
                print(f'  jump {j}', flush=True)
    return 0 if (meta['abort'] is None and meta['latency']['pass']) else 1


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='setup+start+preflight+gain round trip+stop, no flight')
    ap.add_argument('--container', action='store_true', help='genomixd at localhost:8080 (run inside the container)')
    a = ap.parse_args(argv)
    try:
        where, host = resolve_target(a.container)
    except acados_env.AcadosEnvError as e:
        print(e, file=sys.stderr)
        return 2
    print(f'[t05a] where={where} genomix_host={host or "localhost:8080"}', flush=True)
    run = run_check if a.check else run_flight
    return run(where=where, host=host)


if __name__ == '__main__':
    sys.exit(main())
