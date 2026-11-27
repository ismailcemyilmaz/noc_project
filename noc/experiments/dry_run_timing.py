"""
Paced dry run of an impedance flight with realistic genomix call latency (host, no Docker).

The fake module (noc/tests/fake_genomix.py, uavpos law + rigid body) answers instantly; here every
genomix call first sleeps for a latency drawn (bootstrap, seeded) from what the t05 flight measured
on the same host (logs/noc/t05_baseline/t05_impedance_baseline.npz):
    pom.frame                   <- loop.read_pom_s
    maneuver.desired            <- loop.nominal_s
    publisher write             <- loop.write_s
    each monitoring read        <- read_s / 8   (t05 timed the 8 monitoring reads of a cycle together)
    any other call (goto ack, set_wo_zero ack, enable, ...) <- the 5 goto(ack) blocking times of
                                   t05 events.json
The flight runs paced (real sleeps) through the shared runner with the experiment's own spec, so
the loop period statistics include the scheduling, recorder and F/T tail costs of this machine.

ASSUMPTIONS (computed, not measured on the simulator): call latencies are independent of each other
and of the call schedule; the t05 per-read monitoring latency is the cycle total / 8 (spikes are
smoothed); the fake F/T logger is a thread in this process (500 Hz), the real one is a separate
process.

Usage: .venv/bin/python -m noc.experiments.dry_run_timing {t05,t06} [--seed 0] [--out DIR]
Writes <out>/dry_run_timing.json (+ the runner's meta.json / npz in <out>/run).
"""

import argparse
import json
import os
import sys
import time
from unittest import mock

import numpy as np

from noc.common import impedance_flight as IF
from noc.common import setup_06a

REPO = setup_06a.REPO
T05_DIR = os.path.join(REPO, 'logs', 'noc', 't05_baseline')
T05_NPZ = 't05_impedance_baseline.npz'
N_MON_T05 = 8
FT_RATE = 500.0
MONITOR_CALLS = {('uavpos', 'uav_input'), ('rotorcraft', 'rotor_measure'), ('phynt', 'get_reference'),
                 ('phynt', 'desired'), ('uavatt', 'wrench_measure'), ('uavpos', 'get_reference'),
                 ('phynt', 'external_wrench')}


class Latency:
    def __init__(self, t05_dir=T05_DIR, seed=0):
        with np.load(os.path.join(t05_dir, T05_NPZ)) as d:
            def fin(k):
                x = np.asarray(d[k], float)
                return x[np.isfinite(x)]
            self.dist = dict(pom=fin('loop.read_pom_s'), nominal=fin('loop.nominal_s'), write=fin('loop.write_s'),
                             monitor=fin('read_s') / N_MON_T05)
        with open(os.path.join(t05_dir, 'events.json')) as f:
            ev = json.load(f)
        self.dist['other'] = np.array([e['blocked_s'] for e in ev if e['name'] == 'maneuver.goto(ack)'], float)
        self.rng = np.random.default_rng(seed)
        self.seed, self.source = seed, os.path.relpath(t05_dir, REPO)
        self.counts = {k: 0 for k in self.dist}

    def draw(self, kind):
        self.counts[kind] += 1
        x = self.dist[kind]
        return float(x[self.rng.integers(x.size)])

    def describe(self):
        return dict(source=self.source, seed=self.seed, n_monitor_reads_t05=N_MON_T05,
                    dist_ms={k: dict(n=int(v.size), median=float(np.median(v) * 1e3), p95=float(np.percentile(v, 95) * 1e3),
                                     max=float(v.max() * 1e3)) for k, v in self.dist.items()},
                    calls=dict(self.counts))


def _delayed(fn, lat, kind, sleep):
    def f(*a, **k):
        sleep(lat.draw(kind))
        return fn(*a, **k)
    return f


def add_latency(m, lat, sleep=time.sleep):
    """Wrap every callable of the component namespaces with a drawn latency (in place)."""
    for comp in ('pom', 'maneuver', 'phynt', 'uavatt', 'uavpos', 'rotorcraft'):
        ns = getattr(m, comp)
        for name in list(vars(ns)):
            fn = getattr(ns, name)
            if not callable(fn):
                continue
            if (comp, name) == ('uavpos', 'reference'):
                setattr(ns, name, _publisher_factory(fn, lat, sleep))
                continue
            kind = ('pom' if comp == 'pom' else 'nominal' if (comp, name) == ('maneuver', 'desired')
                    else 'monitor' if (comp, name) in MONITOR_CALLS else 'other')
            setattr(ns, name, _delayed(fn, lat, kind, sleep))
    return m


def _publisher_factory(make, lat, sleep):
    def f(path):
        return _Pub(make(path), lat, sleep)
    return f


class _Pub:
    def __init__(self, pub, lat, sleep):
        self.pub, self.lat, self.sleep, self.name = pub, lat, sleep, pub.name

    def __call__(self, data):
        self.sleep(self.lat.draw('write'))
        return self.pub(data)


def spec_for(exp, out_dir):
    if exp == 't05':
        from noc.tests import t05_impedance_baseline as T
        cfg = T.load_criteria()
        return IF.FlightSpec(name='dry_t05', out_dir=out_dir, npz_name=T.NPZ_NAME, criteria_file=T.CRITERIA,
                             criteria_raw=cfg['raw'], scenario=cfg['scenario'], verify_at=dict(T.VERIFY_AT),
                             pace=True, ft_wait_s=T.FT_WAIT_S, ft_min_msgs=T.FT_MIN_MSGS)
    if exp == 't06':
        from noc.tests import t06_k_sweep as T6
        return T6.make_spec(out_dir=out_dir, pace=True, name='dry_t06')
    raise ValueError(exp)


def run(exp, out, seed=0):
    from noc.tests.fake_genomix import make_module, FakeWorld
    from noc.tests.fake_ft import FakeFtLogger
    os.makedirs(out, exist_ok=True)
    w = FakeWorld()
    w.des_valid_after_goto = True
    lat = Latency(seed=seed)
    mod = add_latency(make_module(w), lat)
    run_dir = os.path.join(out, 'run')
    spec = spec_for(exp, run_dir)
    mk = lambda path, where: FakeFtLogger(path, world=w, rate=FT_RATE, f_contact=-0.92)
    rtf = lambda where: dict(window=None, note='dry run: no Gazebo')
    t0 = time.time()
    with mock.patch.object(IF, 'git_rev', lambda: 'dry-run'):
        rc = IF.run_flight(spec, load=lambda d, h=None: mod, make_logger=mk, fetch_logs=lambda d: {}, read_rtf=rtf)
    with open(os.path.join(run_dir, 'meta.json')) as f:
        meta = json.load(f)
    res = dict(experiment=exp, rc=rc, wall_s=time.time() - t0, abort=meta['abort'], error=meta['error'],
               latency=lat.describe(), timing_summary=meta['timing_summary'],
               assumptions=__doc__.split('ASSUMPTIONS (computed, not measured on the simulator):')[1].split('Usage')[0]
               .strip().replace('\n', ' '),
               t05_flight_reference=t05_reference())
    with open(os.path.join(out, 'dry_run_timing.json'), 'w') as f:
        json.dump(res, f, indent=1, default=str)
    return res


def t05_reference():
    """Period statistics of the t05 flight (before the timing fixes), same definition."""
    with np.load(os.path.join(T05_DIR, T05_NPZ)) as d:
        per = np.diff(np.asarray(d['loop.t_start_mono'], float)) * 1e3
    return dict(source='t05 flight npz loop.t_start_mono (before 729abfe)', mean=float(per.mean()),
                p95=float(np.percentile(per, 95)), max=float(per.max()), n_over_25=int((per > 25).sum()),
                n_over_30=int((per > 30).sum()), n=int(per.size))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('exp', choices=('t05', 't06'))
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--out', default=None)
    a = ap.parse_args(argv)
    out = a.out or os.path.join(REPO, 'logs', 'noc', f'dryrun_timing_{a.exp}')
    r = run(a.exp, out, a.seed)
    ps = (r['timing_summary'] or {}).get('period_ms')
    print(json.dumps(dict(rc=r['rc'], abort=r['abort'], period_ms=ps, t05_flight=r['t05_flight_reference']), indent=1))
    return 0 if r['rc'] == 0 and r['error'] is None else 1


if __name__ == '__main__':
    sys.exit(main())
