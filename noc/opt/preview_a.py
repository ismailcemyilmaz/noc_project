"""Offline closed-loop simulation of formulation A (no Gazebo): preview vs no preview.

Plant (rigid contact, the model of form_a): F_k = xi K_k + bias, xi constant, K_{k+1} = K_k + u_0,
T_{k+1} = T_k - 1/2 xi^2 u_0. Every step the MPC gets the measured K, T, xi and
 - preview:    F_ref(t_k + j dt), j = 0..N  (the step is known in advance)
 - no preview: F_ref(t_k) for every stage  (only the current reference)
and the first input is applied. Tracking error e_k = F_k - F_ref(t_k).
"""

import numpy as np


def step_ref(t, t_step, F0, F1):
    return np.where(np.asarray(t) >= t_step - 1e-12, F1, F0)


def simulate(mpc, F_ref_fn, t_end, K0, T0, xi, preview, bias=0.0, F_meas_fn=None):
    """mpc: form_a.FormA. F_meas_fn(K, t) -> measured force for offset_free (default: the plant force)."""
    cfg = mpc.cfg
    n = int(round(t_end / cfg.dt))
    t = np.arange(n + 1) * cfg.dt
    K, T = np.empty(n + 1), np.empty(n + 1)
    K[0], T[0] = K0, T0
    U, times, walls, qp_iter, status = np.zeros(n), np.zeros(n), np.zeros(n), np.zeros(n, int), np.zeros(n, int)
    for k in range(n):
        tk = t[k]
        if preview:
            Fr = F_ref_fn(tk + np.arange(cfg.N + 1) * cfg.dt)
        else:
            Fr = np.full(cfg.N + 1, float(F_ref_fn(tk)))
        F_now = xi * K[k] + bias
        F_meas = F_now if F_meas_fn is None else F_meas_fn(K[k], tk)
        r = mpc.step(K[k], T[k], xi, Fr, F_meas=F_meas, K_prev=K[k - 1] if k else K[k])
        U[k], times[k], walls[k], qp_iter[k], status[k] = r['u'][0], r['time_tot_s'], r['wall_s'], r['qp_iter'], r['status']
        K[k + 1] = K[k] + U[k]
        T[k + 1] = T[k] - 0.5 * xi ** 2 * U[k]
    F = xi * K + bias
    Fr_t = F_ref_fn(t)
    e = F - Fr_t
    return dict(t=t, K=K, T=T, u=U, F=F, F_ref=Fr_t, e=e, rmse=float(np.sqrt(np.mean(e ** 2))),
                solve_time_s=times, solve_wall_s=walls, qp_iter=qp_iter, status=status)


def first_change_time(t, K, tol=1e-6):
    d = np.abs(K - K[0]) > tol
    return float(t[np.argmax(d)]) if d.any() else None


def ramp_steps(K_from, K_to, du_max):
    """Steps (and time at dt) the rate bound needs for K_from -> K_to."""
    dK = abs(K_to - K_from)
    return dict(dK=dK, du_max=du_max, steps_exact=dK / du_max, steps=int(np.ceil(dK / du_max - 1e-12)))
