"""Formulation A (roadmap "Formülasyon A", rigid-contact special case): linear MPC over a horizon, acados.

Model (impedance mode, rigid wall, v = 0; roadmap "Ortak model ve kısıtların türetilmesi"):
    force prediction    F_k = xi_bar_k K_k (+ b)                  t06 C2: F = K_x xi validated at 5 levels
    stiffness           K_{k+1} = K_k + u_k,   u_k = Delta K_k
    energy tank         T_{k+1} = T_k - 1/2 xi_bar_k^2 u_k         (v = 0: no damping inflow)
State x = (K, T), input u = Delta K, integrator DISCRETE. Stage parameters p_k = (xi_bar_k, F_ref_k, b).

MODEL ASSUMPTION (stated, quantified in noc/results/07a_form_a_offline.md): xi_bar_k = xi_0 for every k,
xi_0 = the xi = x_d - x measured at the current step (pom). In reality xi falls with K (t06: 0.182 m at
K = 4 to 0.167 m at K = 12, the body pitches 3.3 -> 8.2 deg, 06_diagnosis.md section 2). The OCP takes
xi_bar_k as a parameter per stage, so a xi(K) model can be plugged in later without changing the OCP.

Cost (acados NONLINEAR_LS, W = 2 diag(q, R, S) so that the acados 1/2 ||.||_W^2 equals
    sum_{k=1}^{N} [ q (xi_bar_k K_k + b - F_ref_k)^2 + R (K_k - K_ref)^2 ] + sum_{k=0}^{N-1} S u_k^2
(cost_scaling = 1 on every stage; the stage-0 state term is constant because K_0 is fixed). This is the
condensed J of noc/opt/condensed_a.py exactly.

Constraints:
    K_min <= K_k <= K_max            k = 1..N   (box; K_max is numeric only, the lateral bound is the real one)
    |u_k| <= r dt                    k = 0..N-1 (r = 2 N/m/s as t06 ScheduledK)
    xi_bar_k K_k <= r_xy             k = 0..N   (uavpos lateral command, 5 N; no b: it bounds the command)
    T_k >= T_min                     k = 1..N
Force (lateral) and tank constraints can be made soft (slack, L1 + L2 penalty) with soft=True.

K_v is not a decision variable: K_v = 2 zeta sqrt(m K) with zeta = 0.7 and the K of the previous step
(as t06 ScheduledK). Therefore there is no damping box (roadmap K <= K_v^2 / (4 m zeta^2) drops out).

Offset-free option: b = F_meas - xi_0 K_0, constant over the horizon. F_meas comes from `f_source`:
'wo' (default; WO phynt.external_wrench, F = -efx) or 'ft' (F/T sensor, only for validation offline).
"""

import dataclasses
import os
import time

import numpy as np

from noc.common import acados_env
from noc.common import params as P

BUILD_ROOT = os.path.join('build', 'form_a')
F_SOURCES = ('wo', 'ft')

# K_min: the lowest stiffness flown and validated in contact (t06 L1, K_x = 4 N/m, C2 +7.3 %). Below it
# the model is untested and the contact force (K xi ~ 0.73 N at xi = 0.18) and the free-flight position
# stiffness (omega_n = sqrt(K/m) = 1.21 rad/s at K = 4) get smaller; see 07a_form_a_offline.md.
K_MIN = 4.0
K_MAX_BOX = 100.0         # numeric box only (never active); the lateral bound xi K <= r_xy is the upper limit
R_XY = 5.0                # N, uavpos lateral command limit used in t06 C4
RATE = 2.0                # N/m/s, t06 ScheduledK ramp_rate_per_s
ZETA = 0.7                # t06 ScheduledK zeta


def kv_rule(K, zeta=ZETA, m=P.MASS):
    """K_v = 2 zeta sqrt(m K) (t06 ScheduledK), applied with the K of the previous step."""
    return 2.0 * zeta * np.sqrt(m * np.maximum(K, 0.0))


@dataclasses.dataclass
class FormAConfig:
    N: int = 20
    dt: float = 0.05
    q: float = 100.0              # 1/N^2   force tracking
    R: float = 0.01               # 1/(N/m)^2  K - K_ref regularisation
    S: float = 1.0                # 1/(N/m)^2  Delta K
    K_ref: float = 5.0            # N/m = Kbar_p (uavpos gain, fixed)
    K_min: float = K_MIN
    K_max: float = K_MAX_BOX
    rate: float = RATE
    r_xy: float = R_XY
    T_min: float = 0.01           # J
    soft: bool = False            # soft lateral-force and tank constraints
    rho_l1: float = 1e3           # slack penalty, linear
    rho_l2: float = 1e3           # slack penalty, quadratic
    qp_solver: str = 'PARTIAL_CONDENSING_HPIPM'
    nlp_solver: str = 'SQP_RTI'
    offset_free: bool = False
    f_source: str = 'wo'
    tol: float = 1e-8
    qp_iter_max: int = 200

    @property
    def du_max(self):
        return self.rate * self.dt

    def tag(self):
        s = 'q' if 'QPOASES' in self.qp_solver else 'h'
        return f"form_a_N{self.N}_{s}{'_soft' if self.soft else ''}_{'rti' if self.nlp_solver == 'SQP_RTI' else 'sqp'}"


def build_ocp(cfg: FormAConfig):
    import casadi as ca
    from acados_template import AcadosModel, AcadosOcp

    if cfg.f_source not in F_SOURCES:
        raise ValueError(f'f_source {cfg.f_source!r} not in {F_SOURCES}')
    model = AcadosModel()
    model.name = cfg.tag()
    K, T = ca.SX.sym('K'), ca.SX.sym('T')
    u = ca.SX.sym('dK')
    xi, Fr, b = ca.SX.sym('xi_bar'), ca.SX.sym('F_ref'), ca.SX.sym('b')
    model.x = ca.vertcat(K, T)
    model.u = u
    model.p = ca.vertcat(xi, Fr, b)
    model.disc_dyn_expr = ca.vertcat(K + u, T - 0.5 * xi ** 2 * u)
    model.cost_y_expr = ca.vertcat(xi * K + b - Fr, K, u)
    model.cost_y_expr_e = ca.vertcat(xi * K + b - Fr, K)
    model.con_h_expr = xi * K
    model.con_h_expr_e = xi * K

    ocp = AcadosOcp()
    ocp.model = model
    so = ocp.solver_options
    so.N_horizon = cfg.N
    so.tf = cfg.N * cfg.dt
    so.cost_scaling = np.ones(cfg.N + 1)

    ocp.cost.cost_type = 'NONLINEAR_LS'
    ocp.cost.cost_type_e = 'NONLINEAR_LS'
    ocp.cost.W = 2.0 * np.diag([cfg.q, cfg.R, cfg.S])
    ocp.cost.W_e = 2.0 * np.diag([cfg.q, cfg.R])
    ocp.cost.yref = np.array([0.0, cfg.K_ref, 0.0])
    ocp.cost.yref_e = np.array([0.0, cfg.K_ref])
    ocp.parameter_values = np.array([0.18, 0.0, 0.0])

    c = ocp.constraints
    c.x0 = np.array([cfg.K_ref, 1.0])
    big = 1e4               # inactive bounds (T upper, lateral lower); 1e9 slows the HPIPM IPM
    c.idxbx = np.array([0, 1])
    c.lbx = np.array([cfg.K_min, cfg.T_min])
    c.ubx = np.array([cfg.K_max, big])
    c.idxbx_e = np.array([0, 1])
    c.lbx_e = np.array([cfg.K_min, cfg.T_min])
    c.ubx_e = np.array([cfg.K_max, big])
    c.idxbu = np.array([0])
    c.lbu = np.array([-cfg.du_max])
    c.ubu = np.array([cfg.du_max])
    c.lh = np.array([-big])
    c.uh = np.array([cfg.r_xy])
    c.lh_e = np.array([-big])
    c.uh_e = np.array([cfg.r_xy])
    if cfg.soft:
        c.idxsbx = np.array([1])          # T >= T_min soft (index into idxbx)
        c.idxsh = np.array([0])
        c.idxsbx_e = np.array([1])
        c.idxsh_e = np.array([0])
        ns = 2
        for s in ('', '_e'):
            setattr(ocp.cost, 'zl' + s, cfg.rho_l1 * np.ones(ns))
            setattr(ocp.cost, 'zu' + s, cfg.rho_l1 * np.ones(ns))
            setattr(ocp.cost, 'Zl' + s, cfg.rho_l2 * np.ones(ns))
            setattr(ocp.cost, 'Zu' + s, cfg.rho_l2 * np.ones(ns))

    so.integrator_type = 'DISCRETE'
    so.hessian_approx = 'GAUSS_NEWTON'
    so.nlp_solver_type = cfg.nlp_solver
    so.qp_solver = cfg.qp_solver
    so.qp_solver_iter_max = cfg.qp_iter_max
    if cfg.nlp_solver == 'SQP':
        so.nlp_solver_max_iter = 20
    for name in ('nlp_solver_tol_stat', 'nlp_solver_tol_eq', 'nlp_solver_tol_ineq', 'nlp_solver_tol_comp',
                 'qp_solver_tol_stat', 'qp_solver_tol_eq', 'qp_solver_tol_ineq', 'qp_solver_tol_comp'):
        setattr(so, name, cfg.tol)
    if 'HPIPM' in cfg.qp_solver:
        so.hpipm_mode = 'ROBUST'
    so.print_level = 0
    return ocp


class FormA:
    """acados solver for formulation A plus the per-step parameter handling (xi_bar = xi_0, offset b)."""

    def __init__(self, cfg: FormAConfig = None, build_root=BUILD_ROOT):
        from acados_template import AcadosOcpSolver
        acados_env.require()
        self.cfg = cfg or FormAConfig()
        ocp = build_ocp(self.cfg)
        out = os.path.join(build_root, self.cfg.tag())
        os.makedirs(out, exist_ok=True)
        ocp.code_gen_opts.code_export_directory = os.path.join(out, 'c_generated_code')
        ocp.code_gen_opts.json_file = os.path.join(out, f'{self.cfg.tag()}.json')
        self.solver = AcadosOcpSolver(ocp, verbose=False)

    @staticmethod
    def offset(F_meas, xi0, K0):
        """b = F_meas - xi_0 K_0 (constant over the horizon)."""
        return float(F_meas) - float(xi0) * float(K0)

    def solve(self, K0, T0, xi_bar, F_ref, b=0.0, u_init=None):
        """xi_bar, F_ref: length N+1 (stages 0..N). Returns dict with u, K, T and solver stats."""
        cfg, s = self.cfg, self.solver
        N = cfg.N
        xi_bar = np.broadcast_to(np.asarray(xi_bar, float), (N + 1,))
        F_ref = np.broadcast_to(np.asarray(F_ref, float), (N + 1,))
        x0 = np.array([K0, T0], float)
        s.set(0, 'lbx', x0)
        s.set(0, 'ubx', x0)
        for k in range(N + 1):
            s.set(k, 'p', np.array([xi_bar[k], F_ref[k], b]))
        if u_init is not None:
            Kk, Tk = float(K0), float(T0)
            for k in range(N):
                s.set(k, 'x', np.array([Kk, Tk]))
                s.set(k, 'u', np.array([u_init[k]]))
                Kk, Tk = Kk + u_init[k], Tk - 0.5 * xi_bar[k] ** 2 * u_init[k]
            s.set(N, 'x', np.array([Kk, Tk]))
        w0 = time.perf_counter()
        status = s.solve()
        wall = time.perf_counter() - w0
        X = np.array([s.get(k, 'x') for k in range(N + 1)])
        U = np.array([s.get(k, 'u')[0] for k in range(N)])
        return dict(status=int(status), u=U, K=X[:, 0], T=X[:, 1], cost=float(s.get_cost()),
                    time_tot_s=float(s.get_stats('time_tot')), wall_s=wall,
                    qp_iter=int(np.sum(np.atleast_1d(s.get_stats('qp_iter')))),
                    sqp_iter=int(s.get_stats('sqp_iter')) if cfg.nlp_solver == 'SQP' else 1)

    def step(self, K0, T0, xi0, F_ref_seq, F_meas=None, K_prev=None):
        """One control step with the stated assumption xi_bar_k = xi0 for all k. F_meas (from cfg.f_source)
        is used only with offset_free. Returns the solve dict plus the applied K, K_v (K_v from K_prev)."""
        cfg = self.cfg
        b = 0.0
        if cfg.offset_free:
            if F_meas is None:
                raise ValueError(f'offset_free needs F_meas from {cfg.f_source}')
            b = self.offset(F_meas, xi0, K0)
        r = self.solve(K0, T0, np.full(cfg.N + 1, xi0), F_ref_seq, b)
        K_next = float(K0 + r['u'][0])
        r.update(b=b, K_next=K_next, K_v=float(kv_rule(K0 if K_prev is None else K_prev)),
                 f_source=cfg.f_source if cfg.offset_free else None)
        return r


def wo_contact_force(efx):
    """Contact normal force magnitude from the WO x component (force on the robot, negative in contact)."""
    return -float(efx)
