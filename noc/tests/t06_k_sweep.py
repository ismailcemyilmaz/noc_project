"""
t06_k_sweep — static K sweep in steady wall contact (Stage 2): per-axis stiffness by reference shaping.

Chain (the same as t05, shared runner noc/common/impedance_flight.py):
    maneuver -> ManeuverHold -> ScheduledK -> reference shaping -> noc publisher -> uavpos.reference
    phynt: WO only (af = 0). uavpos gains fixed at Kbar (Kpxy 5, Kvxy 7, Kpz 25, Kvz 18, Kixy 0).
uavpos then applies f = m a_d + K (p_d - p) + K_v (v_d - v) + m g with the scheduled K.
No clamping, no safety layer on the contact; abort only on software errors (as t05).

K policy (noc/control/k_policy.py ScheduledK, parameters from the criteria file 'sweep'):
    x axis K_x = 4, 6, 8, 10, 12 N/m, K_vx = 2 zeta sqrt(m K_x), zeta = 0.7;
    y, z at Kbar; K_x and K_vx ramp at 2 /s each, 20 s wall hold per level; Kbar before / after.

Scenario (SCENARIO, meta.json['scenario']; nominal wall s; approach = t05):
   2  goto (0, 0, 1) 5 s        takeoff
  10  goto (1.2, 0, 1) 4 s      free hover
  20  phynt.set_wo_zero(2 s)    WO calibration
  26-34 FREE1                   F/T bias
  34  goto (1.55, 0, 1) 2 s     contact approach (t05 / t04)
  36-44                         contact at Kbar
  44-152.7                      sweep: R1 L1 R2 L2 ... L5 R_END (windows, events 'window L<k> start/end')
 156  goto (1.2, 0, 1) 3 s      retreat
 162-170 FREE2
 170  goto (0, 0, 0) 5 s        land
 178  stop()
meta.json['levels']: every ramp / hold with nominal and wall start/end; meta.rtf start/end.

Pre-registered criteria: noc/config/t06_k_sweep_criteria.json. Analysis: noc/analysis/a06_k_sweep.py.

--check (on the ground, no takeoff): criteria file committed and unchanged, schedule = criteria
timeline, impedance chain + publisher, F/T stream, 1 s ground loop with the policy evaluated in
the L5 hold (K_x = 12): K / K_v used, p_r from the shaping, uavpos.get_reference == written.

HOST (T1: sim_noc.sh up, Gazebo Play pressed):
  export GENOMIX_HOST=$(docker inspect tk3lab --format '{{.NetworkSettings.Networks.bridge.IPAddress}}'):8080
  .venv/bin/python -m noc.tests.t06_k_sweep --check && .venv/bin/python -m noc.tests.t06_k_sweep
CONTAINER (T2): add --container.
Output: logs/noc/t06_k_sweep/ (flight), logs/noc/t06_k_sweep_check/ (check).
Exit code: 0 = completed without abort, 1 = check failed / aborted, 2 = environment error.
"""

import argparse
import json
import os
import subprocess
import sys
import time
import traceback

import numpy as np

from noc.common import acados_env
from noc.common import flight
from noc.common import ft_log
from noc.common import impedance_flight as IF
from noc.common import params as P
from noc.common import rtf as rtf_mod
from noc.common import setup_06a
from noc.common import telekyb_io as io
from noc.common.flight import components, jdump, snapshot
from noc.common.ref_shaping import shaped_reference
from noc.control.k_policy import ScheduledK
from noc.tests.t02_live_k import check_contact_x
from noc.tests.t03_k_ramp import classify_preflight

REPO = setup_06a.REPO
OUT_DIR = os.path.join(REPO, 'logs', 'noc', 't06_k_sweep')
CHECK_DIR = os.path.join(REPO, 'logs', 'noc', 't06_k_sweep_check')
CRITERIA = os.path.join(REPO, 'noc', 'config', 't06_k_sweep_criteria.json')
NPZ_NAME = 't06_k_sweep.npz'
FT_NAME = 'ft.log'
MODE = 'impedance'

DT = 0.02
PACE = True                 # False in host dry runs / tests
FT_WAIT_S = 5.0
FT_MIN_MSGS = 50
STALE_S = 0.5
CHECK_GROUND_S = 1.0
SCHEDULE_TOL_S = 1e-3       # criteria levels_expected_nominal_s are rounded to 1 ms
FINAL_CONTACT_S = 3.3       # contact at Kbar between the END ramp (152.69) and the retreat goto

SCENARIO = dict(
    note='approach identical to t05 (and t04): x 1.2 -> 1.55 in one 2 s goto; K sweep from 44 s',
    gotos=[
        dict(t=2.0, args=[0.0, 0.0, 1.0, 0, 5.0], role='takeoff'),
        dict(t=10.0, args=[1.2, 0.0, 1.0, 0, 4.0], role='free'),
        dict(t=34.0, args=[1.55, 0.0, 1.0, 0, 2.0], role='contact'),
        dict(t=156.0, args=[1.2, 0.0, 1.0, 0, 3.0], role='retreat'),
        dict(t=170.0, args=[0.0, 0.0, 0.0, 0, 5.0], role='land'),
    ],
    approach=dict(from_x=1.2, to_x=1.55, duration_s=2.0, t_nominal=34.0, same_as='t05 contact goto'),
    wo_zero=[20.0, 2.0],
    windows=dict(FREE1=[26.0, 34.0], FREE2=[162.0, 170.0]),     # sweep windows added by scenario_with_levels
    stop=178.0)


# ---------------------------------------------------------------- configuration
def load_criteria(path=None):
    with open(CRITERIA if path is None else path) as f:
        return json.load(f)


def make_policy_factory(crit):
    sw = crit['sweep']
    m = float(crit['experiment']['mass_kg'])
    if abs(m - P.MASS) > 1e-9:
        raise ValueError(f'criteria mass {m} != params.MASS {P.MASS}')

    def make(gains):
        return ScheduledK.from_uavpos_gains(gains, sw['K_x_levels_N_per_m'], sw['t_sweep_start_nominal_s'],
                                            sw['hold_s_wall'], sw['ramp_rate_per_s'], sw['zeta'], m, axis=0)
    return make


def nominal_policy(crit):
    """The policy built from the expected uavpos gains (for the scenario windows and the check)."""
    return make_policy_factory(crit)(crit['experiment']['uavpos_gains_expected'])


def schedule_vs_criteria(policy, crit, tol=SCHEDULE_TOL_S):
    exp = crit['sweep']['levels_expected_nominal_s']
    bad = []
    for s, e in zip(policy.segments, exp):
        if s['level'] != e['level'] or abs(s['K_to'] - e['K_x']) > 1e-12:
            bad.append(f"{s['level']}: level/K {s['level']} {s['K_to']} != {e['level']} {e['K_x']}")
        for k in ('ramp', 'hold'):
            a, b = s[k], e[k]
            if (a is None) != (b is None) or (a is not None and max(abs(x - y) for x, y in zip(a, b)) > tol):
                bad.append(f"{s['level']} {k}: {a} != {b}")
    if len(policy.segments) != len(exp):
        bad.append(f'{len(policy.segments)} segments != {len(exp)}')
    return bad


def scenario_with_levels(policy, scenario=SCENARIO):
    """Window per ramp (R<k>, R_END) and per hold (L<k>): the runner records their wall times as events."""
    sc = json.loads(json.dumps(scenario))
    for i, s in enumerate(policy.segments):
        tag = 'R_END' if s['level'] == 'END' else f'R{i + 1}'
        sc['windows'][tag] = [s['ramp'][0], s['ramp'][1]]
        if s['hold'] is not None:
            sc['windows'][s['level']] = list(s['hold'])
    last = policy.segments[-1]['ramp'][1]
    retreat = [g['t'] for g in sc['gotos'] if g['role'] == 'retreat'][0]
    if retreat < last + FINAL_CONTACT_S - 1e-9:
        raise ValueError(f'retreat goto {retreat} s before the end of the sweep {last:.3f} + {FINAL_CONTACT_S} s')
    sc['sweep_end_nominal_s'] = last
    return sc


def level_timestamps(policy, events):
    """meta['levels']: every segment with nominal bounds and the wall times of its window events."""
    wall = {}
    for e in events:
        n = e['name']
        if n.startswith('window '):
            _, name, kind = n.split()
            wall.setdefault(name, {})[kind] = e['wall_start']
    out = []
    for i, s in enumerate(policy.segments):
        r = 'R_END' if s['level'] == 'END' else f'R{i + 1}'
        d = dict(level=s['level'], K_x=s['K_to'], K_vx=s['K_v_to'], K_x_from=s['K_from'], K_vx_from=s['K_v_from'],
                 ramp_nominal=s['ramp'], hold_nominal=s['hold'],
                 ramp_wall=[wall.get(r, {}).get('start'), wall.get(r, {}).get('end')])
        if s['hold'] is not None:
            d['hold_wall'] = [wall.get(s['level'], {}).get('start'), wall.get(s['level'], {}).get('end')]
        out.append(d)
    return out


def make_spec(out_dir=None, pace=None, name='t06_k_sweep', crit=None):
    crit = load_criteria() if crit is None else crit
    make = make_policy_factory(crit)
    pol = nominal_policy(crit)
    bad = schedule_vs_criteria(pol, crit)
    if bad:
        raise ValueError(f'schedule differs from the criteria: {bad}')
    sc = scenario_with_levels(pol)
    holder = {}

    def make_policy(gains):
        holder['policy'] = make(gains)
        return holder['policy']

    def finalize(meta, events):
        meta['levels'] = level_timestamps(holder.get('policy', pol), events)
        meta['levels_note'] = ('nominal = loop time t (wall s from the first cycle); wall = unix time of the runner '
                               'window events (ramp R<k> / hold L<k>)')
    l3 = [s for s in pol.segments if s['level'] == 'L3'][0]['hold']
    return IF.FlightSpec(name=name, out_dir=OUT_DIR if out_dir is None else out_dir, npz_name=NPZ_NAME,
                         criteria_file=CRITERIA, criteria_raw=crit, scenario=sc, make_policy=make_policy,
                         verify_at={'L3': 0.5 * (l3[0] + l3[1])}, pace=PACE if pace is None else pace,
                         ft_wait_s=FT_WAIT_S, ft_min_msgs=FT_MIN_MSGS, dt=DT, stale_s=STALE_S, finalize=finalize,
                         extra_meta=dict(sweep=crit['sweep'], scenario_note='scenario incl. sweep windows'))


def resolve_target(force_container=False, environ=None):
    env = os.environ if environ is None else environ
    if force_container or not env.get('GENOMIX_HOST'):
        return 'container', None
    return 'host', acados_env.genomix_host(env)


def criteria_committed(path=CRITERIA, run=subprocess.run):
    """The criteria file is tracked and has no uncommitted change (pre-registration)."""
    rel = os.path.relpath(path, REPO)
    r1 = run(['git', '-C', REPO, 'ls-files', '--error-unmatch', rel], capture_output=True, text=True)
    r2 = run(['git', '-C', REPO, 'diff', '--quiet', 'HEAD', '--', rel], capture_output=True, text=True)
    r3 = run(['git', '-C', REPO, 'log', '-1', '--format=%H %cI', '--', rel], capture_output=True, text=True)
    return dict(tracked=r1.returncode == 0, unchanged=r2.returncode == 0, commit=r3.stdout.strip() or None,
                ok=r1.returncode == 0 and r2.returncode == 0)


# ---------------------------------------------------------------- check mode
def run_check(load=setup_06a.load_06a, where='container', host=None, make_logger=IF.make_ft_logger,
              fetch_logs=flight.fetch_container_logs, read_rtf=rtf_mod.read_rtf, committed=criteria_committed):
    os.makedirs(CHECK_DIR, exist_ok=True)
    crit = load_criteria()
    res = dict(where=where, genomix_host=host, mode=MODE, rtf={'start': read_rtf(where)}, model=ft_log.model_info())
    res['criteria_git'] = committed()
    pol0 = nominal_policy(crit)
    res['schedule_mismatch'] = schedule_vs_criteria(pol0, crit)
    res['schedule'] = pol0.describe()
    lg = make_logger(os.path.join(CHECK_DIR, FT_NAME), where)
    lg.start()
    m = load(CHECK_DIR, host) if host else load(CHECK_DIR)
    comps, sources = components(m), IF.sources_for(m.phynt)
    bad, ft_ok, chain_ok, loop_ok = ['preflight not run'], None, False, False
    try:
        check_contact_x(m)
        res['setup_06a'] = setup_06a.setup(m, MODE)
        m.start()
        res['ft_stream'] = lg.wait_stream(FT_MIN_MSGS, FT_WAIT_S)
        ft_ok = res['ft_stream']['ok']
        gains = res['setup_06a']['gains_after_setup']['read_back']
        pol = make_policy_factory(crit)(gains)
        l5 = [s for s in pol.segments if s['level'] == 'L5'][0]
        loop, writer, nominal = IF.build_loop(m, gains, pol)
        try:
            res['after_start'] = IF.connect_chain(m, loop, writer)
            chain_ok = True
        except setup_06a.ModeError as e:
            res['after_start'] = dict(e.report, refused=str(e))
            raise
        # ground loop in the L5 hold: K = (12, Kbar, Kbar), K_v = (2 zeta sqrt(m 12), Kbar_v, Kbar_v)
        Kbar_p, Kbar_v = IF.kbar(gains)
        K_exp = np.array([l5['K_to'], Kbar_p[1], Kbar_p[2]])
        Kv_exp = np.array([l5['K_v_to'], Kbar_v[1], Kbar_v[2]])
        t_probe = l5['hold'][0] + 1.0
        n = int(round(CHECK_GROUND_S / DT))
        errs, dK, dKv, dsh, per = [], [], [], [], []
        t0 = time.time()
        for k in range(n):
            o = loop.step(t_probe + k * DT)
            errs.append(o['error'])
            dK.append(float(np.max(np.abs(o['K'] - K_exp))))
            dKv.append(float(np.max(np.abs(o['K_v'] - Kv_exp))))
            st = o['pom'][0]
            ref = shaped_reference(np.asarray(st['pos'], float), np.asarray(st['vel'], float), o['p_d'], o['v_d'],
                                   o['a_d'], K_exp, Kv_exp, Kbar_p, Kbar_v)
            dsh.append(float(np.max(np.abs(np.asarray(o['p_r']) - ref[0]))))
            if o['period_s'] is not None:
                per.append(o['period_s'])
            if PACE:
                time.sleep(max(0.0, (k + 1) * DT - (time.time() - t0)))
        res['ground_loop'] = dict(n=n, t_policy=[t_probe, t_probe + (n - 1) * DT], K_expected=K_exp.tolist(),
                                  K_v_expected=Kv_exp.tolist(), max_abs_K_err=max(dK), max_abs_K_v_err=max(dKv),
                                  max_abs_p_r_err=max(dsh), errors=[e for e in errs if e][:5],
                                  period_ms_mean=1e3 * float(np.mean(per)) if per else None)
        loop_ok = not any(errs) and max(dK) < 1e-9 and max(dKv) < 1e-9 and max(dsh) < 1e-9
        res['verify_after_loop'] = v = setup_06a.verify_chain(m, None, writer.last[0])
        loop_ok = loop_ok and bool(v.get('pos_equals_written'))
        res['preflight'] = io.preflight(comps, sources)
        bad = classify_preflight(res['preflight'])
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
    crit_ok = res['criteria_git']['ok'] and not res['schedule_mismatch']
    ok = crit_ok and not bad and ft_ok is True and chain_ok and loop_ok and 'error' not in res
    gl = res.get('ground_loop') or {}
    print(f'[check] where={where} mode={MODE}: criteria {"OK" if crit_ok else "FAILED"} '
          f'({res["criteria_git"]}, schedule mismatch {res["schedule_mismatch"]}); non-pending reads '
          f'{"OK" if not bad else "FAILED " + str(bad)}; F/T stream {ft_ok}; chain {"OK" if chain_ok else "FAILED"}; '
          f'ground loop at K_x=12 {"OK" if loop_ok else "FAILED"} (|K err| {gl.get("max_abs_K_err")}, '
          f'|p_r err| {gl.get("max_abs_p_r_err")}, errors {gl.get("errors")}); '
          f'RTF start {res["rtf"]["start"].get("window")} end {res["rtf"]["end"].get("window")}; '
          f'=> {"PASS" if ok else "FAIL"}', flush=True)
    return 0 if ok else 1


# ---------------------------------------------------------------- flight
def run_flight(load=setup_06a.load_06a, where='container', host=None, make_logger=IF.make_ft_logger,
               fetch_logs=flight.fetch_container_logs, read_rtf=rtf_mod.read_rtf):
    return IF.run_flight(make_spec(), load=load, where=where, host=host, make_logger=make_logger,
                         fetch_logs=fetch_logs, read_rtf=read_rtf)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true', help='on the ground: criteria, schedule, chain, ground loop; no flight')
    ap.add_argument('--container', action='store_true', help='genomixd at localhost:8080 (inside the container)')
    a = ap.parse_args(argv)
    try:
        where, host = resolve_target(a.container)
    except acados_env.AcadosEnvError as e:
        print(e, file=sys.stderr)
        return 2
    print(f'[t06] where={where} genomix_host={host or "localhost:8080"} mode={MODE}', flush=True)
    return (run_check if a.check else run_flight)(where=where, host=host)


if __name__ == '__main__':
    sys.exit(main())
