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

The flight runs in the shared runner noc/common/impedance_flight.py (read schedule, timing, abort
policy: software errors only; force, rotor speeds etc. recorded, never trip).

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
from noc.common import impedance_flight as IF
from noc.common.impedance_flight import (DockerFtLogger, make_ft_logger, sources_for, build_loop, connect_chain,
                                         restore_06a_chain, retreat_args, safe_land, LOG_FT_SH)
from noc.control.impedance_loop import ImpedanceLoop, ManeuverHold, ReferencePublisher
from noc.control.k_policy import ConstantK
from noc.tests.t02_live_k import check_contact_x
from noc.tests.t03_k_ramp import Pending, classify_preflight, PENDING_SOURCES
from noc.tests.t04_ft_check import FtLogger, ft_window, ft_summary

REPO = setup_06a.REPO
OUT_DIR = os.path.join(REPO, 'logs', 'noc', 't05_baseline')
CHECK_DIR = os.path.join(REPO, 'logs', 'noc', 't05_baseline_check')
CRITERIA = os.path.join(REPO, 'noc', 'config', 't05_impedance_baseline_criteria.json')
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
    """ConstantK through the shared runner (noc/common/impedance_flight.py). Module constants are
    read at call time so that tests can patch them."""
    cfg = load_criteria()
    spec = IF.FlightSpec(name='t05_impedance_baseline', out_dir=OUT_DIR, npz_name=NPZ_NAME, criteria_file=CRITERIA,
                         criteria_raw=cfg['raw'], scenario=cfg['scenario'], make_policy=None,
                         verify_at=dict(VERIFY_AT), pace=PACE, ft_wait_s=FT_WAIT_S, ft_min_msgs=FT_MIN_MSGS,
                         dt=DT, stale_s=STALE_S)
    return IF.run_flight(spec, load=load, where=where, host=host, make_logger=make_logger,
                         fetch_logs=fetch_logs, read_rtf=read_rtf)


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
