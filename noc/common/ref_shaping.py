"""
Reference shaping: per-axis impedance through uavpos with fixed gains.

Group decision 2026-11-25 (CLAUDE.md): uavpos exposes one Kpxy, so the desired
stiffness K (and damping K_v) per axis is realised by shaping the reference that uavpos
tracks with its fixed gains (Kbar_p, Kbar_v). With the measured p, v of this period:

    p_r = p + Kbar_p^-1 K   (p_d - p)
    v_r = v + Kbar_v^-1 K_v (v_d - v)
    a_r = a_d

so the uavpos law (05a: f = m a_r + Kbar_p (p_r - p) + Kbar_v (v_r - v) + m g z_W, with
error sign e = p - p_r) becomes

    f = m a_d + K (p_d - p) + K_v (v_d - v) + m g z_W.

Assumptions (not handled here): p, v are the values uavpos uses; between two writes
uavpos holds p_r, v_r while p, v move (sample-and-hold, see noc/docs/impedance_notes.md §8).
Gains may be scalars, 3-vectors (diagonal) or 3x3 matrices; Kbar_p, Kbar_v must be invertible.
"""

import numpy as np


def as_matrix(g, name='gain'):
    """Scalar -> g*I, 3-vector -> diag(g), 3x3 -> itself."""
    a = np.asarray(g, dtype=float)
    if a.ndim == 0:
        return a * np.eye(3)
    if a.shape == (3,):
        return np.diag(a)
    if a.shape == (3, 3):
        return a
    raise ValueError(f'{name}: expected scalar, 3-vector or 3x3, got shape {a.shape}')


def _vec(x, name):
    a = np.asarray(x, dtype=float)
    if a.shape != (3,):
        raise ValueError(f'{name}: expected 3-vector, got shape {a.shape}')
    if not np.all(np.isfinite(a)):
        raise ValueError(f'{name}: non-finite value {a}')
    return a


def shaped_reference(p, v, p_d, v_d, a_d, K, K_v, Kbar_p, Kbar_v):
    """Return (p_r, v_r, a_r), each a 3-vector. Pure function, no state."""
    p, v = _vec(p, 'p'), _vec(v, 'v')
    p_d, v_d, a_d = _vec(p_d, 'p_d'), _vec(v_d, 'v_d'), _vec(a_d, 'a_d')
    Kp, Kv = as_matrix(K, 'K'), as_matrix(K_v, 'K_v')
    Kbp, Kbv = as_matrix(Kbar_p, 'Kbar_p'), as_matrix(Kbar_v, 'Kbar_v')
    for M, n in ((Kbp, 'Kbar_p'), (Kbv, 'Kbar_v')):
        if np.linalg.cond(M) > 1e12:
            raise ValueError(f'{n} is singular or ill-conditioned: {M.tolist()}')
    p_r = p + np.linalg.solve(Kbp, Kp @ (p_d - p))
    v_r = v + np.linalg.solve(Kbv, Kv @ (v_d - v))
    return p_r, v_r, a_d.copy()


def uavpos_force(p, v, p_r, v_r, a_r, Kbar_p, Kbar_v, mass, g=9.81):
    """uavpos force law as identified in 05a (x, y; z by the same form with Kpz, Kvz):
    f = m a_r + Kbar_p (p_r - p) + Kbar_v (v_r - v) + m g z_W."""
    return (mass * np.asarray(a_r, float) + as_matrix(Kbar_p) @ (np.asarray(p_r, float) - p)
            + as_matrix(Kbar_v) @ (np.asarray(v_r, float) - v) + mass * g * np.array([0.0, 0.0, 1.0]))


def impedance_force(p, v, p_d, v_d, a_d, K, K_v, mass, g=9.81):
    """Target law: f = m a_d + K (p_d - p) + K_v (v_d - v) + m g z_W."""
    return (mass * np.asarray(a_d, float) + as_matrix(K) @ (np.asarray(p_d, float) - p)
            + as_matrix(K_v) @ (np.asarray(v_d, float) - v) + mass * g * np.array([0.0, 0.0, 1.0]))
