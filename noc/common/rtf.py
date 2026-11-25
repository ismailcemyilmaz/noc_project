"""
Gazebo real-time factor (RTF) from the /stats topic (gz.msgs.WorldStatistics).

Why: the genom controllers and pom run on the wall clock, Gazebo on its own sim clock.
t05b ran at RTF ~0.69 (noc/results/05b_diagnosis.md §3.5): dynamic quantities measured on the
wall clock (omega_n, zeta, settling time) scale with RTF; static forces do not.

/stats is published every physics iteration (2 ms of sim time with the noc worlds), so n
messages cover only ~2n ms. Two numbers are reported:
  inst_*   statistics of the per-message `real_time_factor` field (gz's own instantaneous value)
  window   (sim_time_last - sim_time_first) / (real_time_last - real_time_first) over the n messages
  cumulative  sim_time / real_time of the last message (since the world started; includes any
           time the world was paused, so it is only indicative)
Reading never raises: failures are returned in 'error' so a flight never stops because of it.
"""

import os
import re
import subprocess
import time

import numpy as np

CONTAINER = 'tk3lab'
FLIGHT_N = 1000          # messages read at flight start / end: ~2 s of sim time at 500 Hz
TIMEOUT_S = 20.0

_BLOCK = re.compile(r'(sim_time|real_time)\s*\{\s*(?:sec:\s*(-?\d+))?\s*(?:nsec:\s*(\d+))?\s*\}')
_RTF = re.compile(r'real_time_factor:\s*([-+0-9.eE]+)')


def parse_stats(text):
    """Split `gz topic -e -t /stats` output into messages: list of dicts sim, real [s], rtf."""
    msgs = []
    cur = {}
    for line_blk in re.split(r'\n\s*\n', text.strip()):
        cur = {}
        for kind, sec, nsec in _BLOCK.findall(line_blk):
            cur[kind] = int(sec or 0) + int(nsec or 0) * 1e-9
        m = _RTF.search(line_blk)
        if m:
            cur['rtf'] = float(m.group(1))
        if 'rtf' in cur or 'sim_time' in cur:
            msgs.append(dict(sim=cur.get('sim_time'), real=cur.get('real_time'), rtf=cur.get('rtf')))
    return msgs


def summarize(msgs):
    r = np.array([m['rtf'] for m in msgs if m.get('rtf') is not None], float)
    out = dict(n=len(msgs),
               inst_mean=float(r.mean()) if r.size else None,
               inst_min=float(r.min()) if r.size else None,
               inst_max=float(r.max()) if r.size else None,
               window=None, window_sim_s=None, cumulative=None)
    tv = [m for m in msgs if m.get('sim') is not None and m.get('real') is not None]
    if len(tv) >= 2:
        ds, dr = tv[-1]['sim'] - tv[0]['sim'], tv[-1]['real'] - tv[0]['real']
        out['window_sim_s'] = ds
        out['window'] = ds / dr if dr > 0 else None
    if tv and tv[-1]['real'] > 0:
        out['cumulative'] = tv[-1]['sim'] / tv[-1]['real']
    return out


def stats_cmd(where, n):
    gz = ['gz', 'topic', '-e', '-t', '/stats', '-n', str(int(n))]
    return gz if where == 'container' else ['docker', 'exec', CONTAINER] + gz


def in_container(path='/.dockerenv'):
    return os.path.exists(path)


def read_rtf(where='host', n=FLIGHT_N, run=subprocess.run, timeout=TIMEOUT_S, clock=time.time,
             inside=in_container):
    """Read n /stats messages (host: docker exec into the container, read-only; container: gz
    directly). Returns summarize() plus wall_start/wall_end/where/error. Never raises.
    where='container' outside a container is refused at once: a host gz (ROS gz_tools_vendor)
    is not on the container's gz-transport network and would block until the timeout."""
    res = dict(where=where, n_requested=int(n), wall_start=clock(), error=None)
    if where == 'container' and not inside():
        res.update(summarize([]), error='where=container but /.dockerenv missing: not read', wall_end=clock())
        return res
    try:
        p = run(stats_cmd(where, n), capture_output=True, text=True, timeout=timeout)
        msgs = parse_stats(p.stdout or '')
        if p.returncode != 0 and not msgs:
            res['error'] = (p.stderr or '').strip()[:300] or f'rc={p.returncode}'
        res.update(summarize(msgs))
        if not msgs and res['error'] is None:
            res['error'] = 'no /stats message parsed'
    except (OSError, subprocess.SubprocessError, ValueError) as e:
        res['error'] = f'{type(e).__name__}: {e}'
    res['wall_end'] = clock()
    return res
