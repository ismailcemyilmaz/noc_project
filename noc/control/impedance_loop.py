"""
Impedance loop: one chain for static, QP and NMPC impedance (they differ only in the K policy).

Every period:
  1. read pom p, v
  2. nominal reference (p_d, v_d, a_d) from the nominal source
  3. (K, K_v) = policy.update(t, state)            (noc/control/k_policy.py)
  4. p_r, v_r, a_r = shaped_reference(...)         (noc/common/ref_shaping.py, fixed Kbar)
  5. write (p_r, v_r, a_r) to our genomix publisher; uavpos.reference is connected to it
     (setup_06a mode 'impedance', reference_port = publisher name)
so that uavpos applies f = m a_d + K (p_d - p) + K_v (v_d - v) + m g. No clamping, no safety layer.
With ConstantK (K = Kbar) the shaping is the identity: p_r = p_d, v_r = v_d.

Nominal reference (ManeuverHold): maneuver is the trajectory generator. The maneuver doc gives the
inputs (target, duration) and the v/a/j/s limits but not the profile shape, and the profiles it
produced in t04 match no fixed polynomial (05_preflight_diagnosis.md; impedance_notes.md §9). So the
loop reads maneuver.desired: while it carries a position it is the nominal (same profile as t04 by
construction); when maneuver is idle (desired without pos) the last nominal position is held with
v_d = a_d = 0. uavpos never sees an idle reference.
"""

import time

import numpy as np

from noc.common import telekyb_io as io
from noc.common.ref_shaping import shaped_reference

PUB_NAME = 'noc_ref'


def _xyz(v, keys):
    return dict(zip(keys, (float(x) for x in v)))


def state_fields(p_r, v_r, a_r):
    z3 = (0.0, 0.0, 0.0)
    return dict(pos=_xyz(p_r, 'xyz'), att={'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0},
                vel=_xyz(v_r, ('vx', 'vy', 'vz')), avel=_xyz(z3, ('wx', 'wy', 'wz')),
                acc=_xyz(a_r, ('ax', 'ay', 'az')), aacc=_xyz(z3, ('awx', 'awy', 'awz')),
                jerk=_xyz(z3, ('jx', 'jy', 'jz')), snap=_xyz(z3, ('sx', 'sy', 'sz')))


class ReferencePublisher:
    """genomix publisher of type uavpos.reference (or_rigid_body::state). Data is keyed by the
    port name (genomix-encoding-pitfalls, t05b). connect() points uavpos.reference at it."""

    def __init__(self, uavpos, name=PUB_NAME, clock=time.time):
        self.uavpos, self.name_req, self.clock, self.pub = uavpos, name, clock, None
        self.last = None

    def open(self):
        self.pub = self.uavpos.reference(self.name_req)
        return self.pub.name

    @property
    def port(self):
        return None if self.pub is None else self.pub.name

    def write(self, p_r, v_r, a_r):
        t = self.clock()
        data = dict(ts={'sec': int(t), 'nsec': int((t % 1.0) * 1e9)}, intrinsic=False,
                    **state_fields(p_r, v_r, a_r))
        self.pub({'reference': data})
        self.last = (np.array(p_r, float), np.array(v_r, float), np.array(a_r, float))

    def connect(self):
        return self.uavpos.connect_port({'local': 'reference', 'remote': self.pub.name})


class ManeuverHold:
    """Nominal reference from maneuver.desired, holding the last position when maneuver is idle."""

    def __init__(self, maneuver, p_hold, reader=io.read_maneuver_desired):
        self.maneuver, self.reader = maneuver, reader
        self.p_d = np.array(p_hold, float)
        self.frozen = False
        self.last_sample = None

    def freeze(self, on=True):
        """While frozen the held position is used whatever maneuver publishes (ground probes)."""
        self.frozen = on

    def update(self):
        out, valid = self.reader(self.maneuver)
        self.last_sample = (out, valid)
        live = bool(valid.get('pos')) and np.all(np.isfinite(out['pos'])) and not self.frozen
        if live:
            self.p_d = np.array(out['pos'], float)
            v = np.array(out['vel'], float) if valid.get('vel') else np.zeros(3)
            a = np.array(out['acc'], float) if valid.get('acc') else np.zeros(3)
            v, a = np.nan_to_num(v), np.nan_to_num(a)
        else:
            v, a = np.zeros(3), np.zeros(3)
        return dict(p_d=self.p_d.copy(), v_d=v, a_d=a, live=live, ts=float(out['ts']))


class ImpedanceLoop:
    def __init__(self, pom, nominal, policy, Kbar_p, Kbar_v, writer,
                 mono=time.monotonic, perf=time.perf_counter):
        self.pom, self.nominal, self.policy, self.writer = pom, nominal, policy, writer
        self.Kbar_p, self.Kbar_v = np.asarray(Kbar_p, float), np.asarray(Kbar_v, float)
        self.mono, self.perf = mono, perf
        self.last_start = None

    def step(self, t):
        """One period. Never raises for a read/write failure: it is returned in 'error'
        (the caller treats it as a software error)."""
        t_start = self.mono()
        period = None if self.last_start is None else t_start - self.last_start
        self.last_start = t_start
        res = dict(t=t, t_start_mono=t_start, period_s=period, error=None, written=False)
        p0 = self.perf()
        try:
            st, valid = io.read_pom(self.pom)
        except Exception as e:
            st, valid = io.invalid_sample(io.STATE_FIELDS)
            res['error'] = f'pom read: {type(e).__name__}: {e}'
        res['read_pom_s'] = self.perf() - p0
        res['pom'] = (st, valid)
        p, v = np.asarray(st['pos'], float), np.asarray(st['vel'], float)
        p1 = self.perf()
        try:
            nom = self.nominal.update()
        except Exception as e:
            nom = dict(p_d=self.nominal.p_d.copy(), v_d=np.zeros(3), a_d=np.zeros(3), live=False, ts=np.nan)
            res['error'] = res['error'] or f'nominal read: {type(e).__name__}: {e}'
        res['nominal_s'] = self.perf() - p1
        res.update(p_d=nom['p_d'], v_d=nom['v_d'], a_d=nom['a_d'], nominal_live=nom['live'])
        p3 = self.perf()
        K, K_v = self.policy.update(t, dict(p=p, v=v, **nom))
        res['policy_s'] = self.perf() - p3
        res.update(K=np.asarray(K, float), K_v=np.asarray(K_v, float))
        nan3 = np.full(3, np.nan)
        res.update(p_r=nan3, v_r=nan3, a_r=nan3, write_s=np.nan, shaping_s=np.nan)
        if res['error'] is None and not (np.all(np.isfinite(p)) and np.all(np.isfinite(v))):
            res['error'] = f'pom invalid: {valid}'
        if res['error'] is None:
            p4 = self.perf()
            p_r, v_r, a_r = shaped_reference(p, v, nom['p_d'], nom['v_d'], nom['a_d'], K, K_v,
                                             self.Kbar_p, self.Kbar_v)
            res['shaping_s'] = self.perf() - p4
            res.update(p_r=p_r, v_r=v_r, a_r=a_r)
            p2 = self.perf()
            try:
                self.writer.write(p_r, v_r, a_r)
                res['written'] = True
            except Exception as e:
                res['error'] = f'write: {type(e).__name__}: {e}'
            res['write_s'] = self.perf() - p2
        return res
