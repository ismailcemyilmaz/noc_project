"""
Stiffness policies for the impedance loop (noc/control/impedance_loop.py).

Common interface (static, QP and NMPC differ only here):
    policy.update(t, state) -> (K, K_v)
K and K_v are diagonal gains as 3-vectors (x, y, z), N/m and N s/m. `state` is the dict the
loop builds every period: p, v (pom), p_d, v_d, a_d (nominal reference), and anything a later
policy needs. No clamping or safety logic belongs here: the contact behaviour is set by the
uavpos impedance law with the K a policy returns.

ConstantK: K = Kbar_p, K_v = Kbar_v (the fixed uavpos gains). With reference shaping this gives
p_r = p_d, v_r = v_d (noc/common/ref_shaping.py), i.e. plain uavpos tracking of the nominal
reference.

ScheduledK: K steps through levels on one axis with rate-limited ramps and fixed holds (t06).
"""

import numpy as np


class KPolicy:
    """Base class: update(t, state) -> (K, K_v), each a 3-vector (x, y, z)."""
    name = 'base'

    def update(self, t, state):
        raise NotImplementedError

    def describe(self):
        return {'name': self.name}


def _vec3(x, name):
    a = np.asarray(x, dtype=float)
    if a.ndim == 0:
        a = np.full(3, float(a))
    if a.shape != (3,) or not np.all(np.isfinite(a)):
        raise ValueError(f'{name}: expected a finite 3-vector, got {x!r}')
    return a


class ConstantK(KPolicy):
    """Static impedance: the same K, K_v every period."""
    name = 'constant'

    def __init__(self, K, K_v):
        self.K, self.K_v = _vec3(K, 'K'), _vec3(K_v, 'K_v')

    @classmethod
    def from_uavpos_gains(cls, g):
        """K = Kbar from a uavpos gain dict {Kpxy, Kpz, Kvxy, Kvz, ...}."""
        return cls([g['Kpxy'], g['Kpxy'], g['Kpz']], [g['Kvxy'], g['Kvxy'], g['Kvz']])

    def update(self, t, state):
        return self.K.copy(), self.K_v.copy()

    def describe(self):
        return {'name': self.name, 'K': self.K.tolist(), 'K_v': self.K_v.tolist()}


class ScheduledK(KPolicy):
    """Piecewise K schedule on one axis (t06 K sweep); the other axes stay at the base gains.

    Starting from (K0, K_v0) on `axis`, for each level K_i the policy ramps K and K_v linearly
    towards (K_i, kv_rule(K_i)), each at `rate` per second in its own unit; the hold of length
    `hold_s` starts when both have arrived. After the last level it ramps back to `end`
    (default: the start values) and stays there. Time is the loop's nominal time t (wall clock
    from the first cycle). Before t_start: the start values. No clamping.
    """
    name = 'scheduled'

    def __init__(self, K_base, K_v_base, levels, t_start, hold_s, rate, kv_rule, axis=0, end=None):
        self.K_base, self.K_v_base = _vec3(K_base, 'K_base'), _vec3(K_v_base, 'K_v_base')
        self.axis, self.rate, self.hold_s, self.t_start = int(axis), float(rate), float(hold_s), float(t_start)
        if not self.rate > 0 or self.hold_s < 0:
            raise ValueError('rate must be > 0 and hold_s >= 0')
        self.levels = [float(k) for k in levels]
        start = (float(self.K_base[axis]), float(self.K_v_base[axis]))
        end = start if end is None else (float(end[0]), float(end[1]))
        targets = [(f'L{i + 1}', k, float(kv_rule(k))) for i, k in enumerate(self.levels)] + [('END', *end)]
        self.segments = []
        t, (K, V) = self.t_start, start
        for label, k, v in targets:
            d = max(abs(k - K), abs(v - V)) / self.rate
            hold = None if label == 'END' else [t + d, t + d + self.hold_s]
            self.segments.append(dict(level=label, K_from=K, K_to=k, K_v_from=V, K_v_to=v, ramp=[t, t + d], hold=hold))
            t = t + d + (0.0 if hold is None else self.hold_s)
            K, V = k, v
        self.start, self.end, self.t_end = start, end, t

    @classmethod
    def from_uavpos_gains(cls, g, levels, t_start, hold_s, rate, zeta, mass, axis=0):
        """Base = Kbar from the uavpos gains; K_v(level) = 2 zeta sqrt(mass K)."""
        rule = lambda k: 2.0 * zeta * np.sqrt(mass * k)
        p = cls([g['Kpxy'], g['Kpxy'], g['Kpz']], [g['Kvxy'], g['Kvxy'], g['Kvz']], levels, t_start, hold_s, rate,
                rule, axis=axis)
        p.zeta, p.mass = float(zeta), float(mass)
        return p

    @staticmethod
    def _toward(a, b, step):
        return b if abs(b - a) <= step else a + np.sign(b - a) * step

    def axis_gains(self, t):
        if t < self.t_start:
            return self.start
        for s in self.segments:
            hold_end = s['ramp'][1] if s['hold'] is None else s['hold'][1]
            if t < hold_end or s['level'] == 'END':
                step = self.rate * max(0.0, t - s['ramp'][0])
                return (self._toward(s['K_from'], s['K_to'], step), self._toward(s['K_v_from'], s['K_v_to'], step))
        return self.end

    def segment_at(self, t):
        """(level, 'pre' | 'ramp' | 'hold' | 'post')."""
        if t < self.t_start:
            return None, 'pre'
        for s in self.segments:
            if t < s['ramp'][1]:
                return s['level'], 'ramp'
            if s['hold'] is not None and t < s['hold'][1]:
                return s['level'], 'hold'
        return 'END', 'post'

    def update(self, t, state):
        K, K_v = self.K_base.copy(), self.K_v_base.copy()
        K[self.axis], K_v[self.axis] = self.axis_gains(t)
        return K, K_v

    def describe(self):
        d = dict(name=self.name, axis=self.axis, K_base=self.K_base.tolist(), K_v_base=self.K_v_base.tolist(),
                 levels=self.levels, rate_per_s=self.rate, hold_s=self.hold_s, t_start=self.t_start, t_end=self.t_end,
                 segments=self.segments)
        for k in ('zeta', 'mass'):
            if hasattr(self, k):
                d[k] = getattr(self, k)
        return d
