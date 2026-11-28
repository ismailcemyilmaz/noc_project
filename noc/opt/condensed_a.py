"""Condensed formulation A in numpy (roadmap "Formülasyon A", rigid-contact special case).

Decision u = (u_0, ..., u_{N-1}),  K = 1 K_0 + L u  (K_1..K_N),  L = N x N lower-triangular ones.
D = diag(xi_bar_1, ..., xi_bar_N)  (force stages),  Xi = diag(xi_bar_0^2, ..., xi_bar_{N-1}^2)  (tank stages).
F = D L u + h_F,  h_F = D 1 K_0 + b 1.

    J(u) = ||F - F_ref||_Q^2 + ||K - 1 K_ref||_R^2 + ||u||_S^2 = 1/2 u' H u + g' u + const
    H = 2 (L' (D Q D + R) L + S)
    g = 2 L' (D Q (D 1 K_0 + b 1 - F_ref) + R 1 (K_0 - K_ref))

(with b = 0 this is the roadmap's H, g). Constraints A u <= c:
    K_min 1 <= 1 K_0 + L u <= K_max 1
    -r dt 1 <= u <= r dt 1
    D L u + D 1 K_0 <= r_xy 1                      (lateral command, no b)
    T_0 1 - 1/2 L Xi u >= T_min 1                  (tank, v = 0)
N = 1: J(K_1) = 1/2 h K_1^2 + g_K K_1 with every constraint an interval -> K* = clip(-g_K/h, K_lo, K_hi).
"""

import numpy as np


def lower_ones(N):
    return np.tril(np.ones((N, N)))


def stages(xi_bar, F_ref, N):
    """Split stage arrays (length N+1, stages 0..N) into the force part (1..N) and tank part (0..N-1)."""
    xi = np.broadcast_to(np.asarray(xi_bar, float), (N + 1,))
    Fr = np.broadcast_to(np.asarray(F_ref, float), (N + 1,))
    return xi[1:], xi[:N], Fr[1:]


def cost_matrices(cfg, K0, xi_bar, F_ref, b=0.0):
    N = cfg.N
    d, _, Fr = stages(xi_bar, F_ref, N)
    L, D, one = lower_ones(N), np.diag(d), np.ones(N)
    Q, R, S = cfg.q * np.eye(N), cfg.R * np.eye(N), cfg.S * np.eye(N)
    H = 2.0 * (L.T @ (D @ Q @ D + R) @ L + S)
    g = 2.0 * L.T @ (D @ Q @ (D @ one * K0 + b * one - Fr) + R @ one * (K0 - cfg.K_ref))
    return H, g


def constraints(cfg, K0, T0, xi_bar):
    """A u <= c, rows grouped (names) for reporting active sets."""
    N = cfg.N
    d, xt, _ = stages(xi_bar, np.zeros(N + 1), N)
    L, D, I, one = lower_ones(N), np.diag(d), np.eye(N), np.ones(N)
    Xi = np.diag(xt ** 2)
    blocks = [
        ('K_max', L, (cfg.K_max - K0) * one),
        ('K_min', -L, (K0 - cfg.K_min) * one),
        ('du_max', I, cfg.du_max * one),
        ('du_min', -I, cfg.du_max * one),
        ('lateral', D @ L, cfg.r_xy * one - D @ one * K0),
        ('tank', 0.5 * L @ Xi, (T0 - cfg.T_min) * one),
    ]
    A = np.vstack([b[1] for b in blocks])
    c = np.concatenate([b[2] for b in blocks])
    names = sum([[n] * N for n, _, _ in blocks], [])
    return A, c, names


def unconstrained(H, g):
    return -np.linalg.solve(H, g)


def trajectory(u, K0, T0, xi_bar):
    N = len(u)
    _, xt, _ = stages(xi_bar, np.zeros(N + 1), N)
    K = K0 + np.concatenate([[0.0], np.cumsum(u)])
    T = T0 - np.concatenate([[0.0], np.cumsum(0.5 * xt ** 2 * u)])
    return K, T


def cost_value(cfg, u, K0, xi_bar, F_ref, b=0.0):
    H, g = cost_matrices(cfg, K0, xi_bar, F_ref, b)
    return 0.5 * u @ H @ u + g @ u


def interval_N1(cfg, K0, T0, xi_bar):
    """N = 1: the feasible interval of K_1 from every constraint (roadmap: all a_i K <= b_i)."""
    xi = np.broadcast_to(np.asarray(xi_bar, float), (2,))
    lo = [cfg.K_min, K0 - cfg.du_max]
    hi = [cfg.K_max, K0 + cfg.du_max, cfg.r_xy / xi[1], K0 + 2.0 * (T0 - cfg.T_min) / xi[0] ** 2]
    return max(lo), min(hi)


def clip_N1(cfg, K0, T0, xi_bar, F_ref, b=0.0):
    """N = 1 closed form: J(K) = 1/2 h K^2 + g_K K, K* = clip(-g_K/h, K_lo, K_hi). Returns (K*, h, g_K, lo, hi)."""
    xi = np.broadcast_to(np.asarray(xi_bar, float), (2,))
    Fr = np.broadcast_to(np.asarray(F_ref, float), (2,))
    # J(K) = q (xi1 K + b - F)^2 + R (K - K_ref)^2 + S (K - K0)^2
    h = 2.0 * (cfg.q * xi[1] ** 2 + cfg.R + cfg.S)
    gK = -2.0 * (cfg.q * xi[1] * (Fr[1] - b) + cfg.R * cfg.K_ref + cfg.S * K0)
    lo, hi = interval_N1(cfg, K0, T0, xi)
    return float(np.clip(-gK / h, lo, hi)), h, gK, lo, hi


def kkt_certificate(cfg, u, K0, T0, xi_bar, F_ref, b=0.0, act_tol=1e-7):
    """Independent optimality check (no QP solver): feasibility + grad J + A_act' lam = 0, lam >= 0 (NNLS)."""
    from scipy.optimize import nnls
    H, g = cost_matrices(cfg, K0, xi_bar, F_ref, b)
    A, c, names = constraints(cfg, K0, T0, xi_bar)
    grad = H @ u + g
    slack = c - A @ u
    act = slack < act_tol
    if act.any():
        lam, _ = nnls(A[act].T, -grad, maxiter=50 * len(u))
        stat = grad + A[act].T @ lam
    else:
        stat = grad
    return dict(max_violation=float(max(0.0, -slack.min())), n_active=int(act.sum()),
                active=sorted({names[i] for i in np.where(act)[0]}),
                max_stationarity=float(np.max(np.abs(stat))))
