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
