"""Host acados smoke test: one small linear QP, two QP solvers, one reference.

Problem (shape of formulation A, numbers are test values, NOT physical):
  state  x_k = K_k  in R^3 (stiffness per axis), input u_k = dK_k in R^3
  x_{k+1} = x_k + u_k,  x_0 fixed,  N stages, dt = 1 (so EULER cost scaling = 1)
  min  sum_k 0.5 (|x_k - K_ref|^2_Q + |u_k|^2_R) + 0.5 |x_N - K_ref|^2_Q
  s.t. K_MIN <= x_k <= K_MAX (k = 1..N),  |u_k| <= DK_MAX
Bounds are chosen so that both the rate bound and a state bound are active.

Solved with acados (SQP on a linear problem) using
  PARTIAL_CONDENSING_HPIPM and FULL_CONDENSING_QPOASES,
and checked independently by a KKT certificate on the condensed problem
(scipy NNLS for the multipliers; no QP solver involved).

Run:  .venv/bin/python -m noc.control.acados_qp_check [--out noc/results/acados_qp_check/result.json]
Generated C code goes to build/acados_qp_check/ (gitignored).
"""

import argparse
import json
import os
import platform
import sys

import numpy as np

from noc.common import acados_env

N = 20
NX = 3
K0 = np.array([10.0, 10.0, 30.0])
K_REF = np.array([30.0, 8.0, 60.0])
K_MIN = np.array([5.0, 9.0, 5.0])      # y: K_REF below K_MIN -> state bound active
K_MAX = np.array([50.0, 50.0, 50.0])   # z: K_REF above K_MAX -> state bound active
DK_MAX = np.array([2.0, 2.0, 2.0])     # x, z: rate bound active early on
Q = np.diag([1.0, 1.0, 1.0])
R = np.diag([0.5, 0.5, 0.5])

SOLVERS = ('PARTIAL_CONDENSING_HPIPM', 'FULL_CONDENSING_QPOASES')
TOL = 1e-10
BUILD_DIR = os.path.join('build', 'acados_qp_check')


def build_ocp(qp_solver, build_dir=BUILD_DIR):
    import casadi as ca
    from acados_template import AcadosModel, AcadosOcp

    tag = 'hpipm' if 'HPIPM' in qp_solver else 'qpoases'
    model = AcadosModel()
    model.name = f'noc_qp_check_{tag}'      # distinct names: both .so live in one process
    model.x = ca.SX.sym('K', NX)
    model.u = ca.SX.sym('dK', NX)
    model.disc_dyn_expr = model.x + model.u

    ocp = AcadosOcp()
    ocp.model = model
    ocp.solver_options.N_horizon = N
    ocp.solver_options.tf = float(N)        # dt = 1

    ny = 2 * NX
    ocp.cost.cost_type = 'LINEAR_LS'
    ocp.cost.cost_type_e = 'LINEAR_LS'
    ocp.cost.Vx = np.vstack([np.eye(NX), np.zeros((NX, NX))])
    ocp.cost.Vu = np.vstack([np.zeros((NX, NX)), np.eye(NX)])
    ocp.cost.W = np.block([[Q, np.zeros((NX, NX))], [np.zeros((NX, NX)), R]])
    ocp.cost.yref = np.concatenate([K_REF, np.zeros(NX)])
    ocp.cost.Vx_e = np.eye(NX)
    ocp.cost.W_e = Q
    ocp.cost.yref_e = K_REF.copy()
    assert ocp.cost.W.shape == (ny, ny)

    ocp.constraints.x0 = K0
    ocp.constraints.idxbx = np.arange(NX)
    ocp.constraints.lbx = K_MIN
    ocp.constraints.ubx = K_MAX
    ocp.constraints.idxbx_e = np.arange(NX)
    ocp.constraints.lbx_e = K_MIN
    ocp.constraints.ubx_e = K_MAX
    ocp.constraints.idxbu = np.arange(NX)
    ocp.constraints.lbu = -DK_MAX
    ocp.constraints.ubu = DK_MAX

    so = ocp.solver_options
    so.integrator_type = 'DISCRETE'
    so.hessian_approx = 'GAUSS_NEWTON'
    so.nlp_solver_type = 'SQP'
    so.qp_solver = qp_solver
    so.nlp_solver_max_iter = 10
    so.qp_solver_iter_max = 200
    for name in ('nlp_solver_tol_stat', 'nlp_solver_tol_eq', 'nlp_solver_tol_ineq',
                 'nlp_solver_tol_comp', 'qp_solver_tol_stat', 'qp_solver_tol_eq',
                 'qp_solver_tol_ineq', 'qp_solver_tol_comp'):
        setattr(so, name, TOL)
    so.print_level = 0

    out = os.path.join(build_dir, tag)
    ocp.code_gen_opts.code_export_directory = os.path.join(out, 'c_generated_code')
    return ocp, os.path.join(out, f'{model.name}.json')


def solve_acados(qp_solver, build_dir=BUILD_DIR):
    from acados_template import AcadosOcpSolver

    ocp, json_file = build_ocp(qp_solver, build_dir)
    os.makedirs(os.path.dirname(json_file), exist_ok=True)
    solver = AcadosOcpSolver(ocp, json_file=json_file, verbose=False)
    status = solver.solve()
    x = np.array([solver.get(k, 'x') for k in range(N + 1)])
    u = np.array([solver.get(k, 'u') for k in range(N)])
    res = solver.get_residuals(recompute=True)
    return {
        'qp_solver': qp_solver,
        'status': int(status),
        'sqp_iter': int(solver.get_stats('sqp_iter')),
        'qp_iter': np.atleast_1d(solver.get_stats('qp_iter')).astype(int).tolist(),
        'cost': float(solver.get_cost()),
        'residuals_stat_eq_ineq_comp': [float(r) for r in res],
        'time_tot_s': float(solver.get_stats('time_tot')),
        'x': x.tolist(),
        'u': u.tolist(),
    }


def condensed_cost(u_flat):
    u = u_flat.reshape(N, NX)
    x = K0 + np.vstack([np.zeros(NX), np.cumsum(u, axis=0)])
    e = x - K_REF
    stage = 0.5 * np.einsum('ki,ij,kj->', e[:N], Q, e[:N]) \
        + 0.5 * np.einsum('ki,ij,kj->', u, R, u)
    return stage + 0.5 * e[N] @ Q @ e[N], x


def kkt_certificate(sol, act_tol=1e-7):
    """Independent optimality check of a solution, no QP solver involved.

    Condensed problem in u: x_{1..N} = K0 + L u, constraints A u <= b. For a
    convex QP, primal feasibility + grad J + A_act^T lam = 0 with lam >= 0 is
    sufficient for optimality. lam is fitted by non-negative least squares;
    the stationarity residual is the certificate.
    """
    from scipy.optimize import nnls

    u = np.array(sol['u']).ravel()
    L = np.kron(np.tril(np.ones((N, N))), np.eye(NX))
    k0 = np.tile(K0, N)
    x = k0 + L @ u
    grad = L.T @ (np.kron(np.eye(N), Q) @ (x - np.tile(K_REF, N))) + np.kron(np.eye(N), R) @ u
    I = np.eye(N * NX)
    A = np.vstack([L, -L, I, -I])
    b = np.concatenate([np.tile(K_MAX, N) - k0, k0 - np.tile(K_MIN, N),
                        np.tile(DK_MAX, N), np.tile(DK_MAX, N)])
    slack = b - A @ u
    act = slack < act_tol
    lam, _ = nnls(A[act].T, -grad, maxiter=50 * N * NX)
    stat = grad + A[act].T @ lam
    return {
        'max_primal_violation': float(max(0.0, -slack.min())),
        'n_active': int(act.sum()),
        'max_stationarity_residual': float(np.max(np.abs(stat))),
        'max_abs_grad': float(np.max(np.abs(grad))),
        'condensed_cost': float(condensed_cost(u)[0]),
    }


def compare(a, b):
    return {
        'max_abs_dx': float(np.max(np.abs(np.array(a['x']) - np.array(b['x'])))),
        'max_abs_du': float(np.max(np.abs(np.array(a['u']) - np.array(b['u'])))),
        'abs_dcost': float(abs(a['cost'] - b['cost'])),
    }


def active_sets(sol, tol=1e-6):
    x, u = np.array(sol['x'])[1:], np.array(sol['u'])
    return {
        'x_at_lower': int(np.sum(x <= K_MIN + tol)),
        'x_at_upper': int(np.sum(x >= K_MAX - tol)),
        'u_at_bound': int(np.sum(np.abs(u) >= DK_MAX - tol)),
    }


def run(build_dir=BUILD_DIR):
    env = acados_env.check()
    sols = {s: solve_acados(s, build_dir) for s in SOLVERS}
    h, q = (sols[s] for s in SOLVERS)
    return {
        'environment': env | {'python': platform.python_version(),
                              'platform': platform.platform()},
        'problem': {'N': N, 'K0': K0.tolist(), 'K_REF': K_REF.tolist(),
                    'K_MIN': K_MIN.tolist(), 'K_MAX': K_MAX.tolist(),
                    'DK_MAX': DK_MAX.tolist(), 'Q_diag': np.diag(Q).tolist(),
                    'R_diag': np.diag(R).tolist(), 'tol': TOL,
                    'note': 'test values, not physical parameters'},
        'solutions': sols,
        'active_constraints_hpipm': active_sets(h),
        'comparison': {'hpipm_vs_qpoases': compare(h, q)},
        'kkt_certificate': {s: kkt_certificate(sols[s]) for s in SOLVERS},
    }


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--out', default='noc/results/acados_qp_check/result.json')
    p.add_argument('--build-dir', default=BUILD_DIR)
    a = p.parse_args(argv)
    try:
        result = run(a.build_dir)
    except acados_env.AcadosEnvError as e:
        print(e, file=sys.stderr)
        return 2
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, 'w') as f:
        json.dump(result, f, indent=1)
    for s, sol in result['solutions'].items():
        print(f"{s:26s} status={sol['status']} sqp_iter={sol['sqp_iter']} "
              f"cost={sol['cost']:.10f} time={1e3 * sol['time_tot_s']:.3f} ms")
    print('active:', result['active_constraints_hpipm'])
    for k, v in result['comparison'].items():
        print(f'{k:18s}', {kk: f'{vv:.2e}' for kk, vv in v.items()})
    for k, v in result['kkt_certificate'].items():
        print(f'KKT {k:26s}', {kk: (f'{vv:.2e}' if isinstance(vv, float) else vv)
                                for kk, vv in v.items()})
    print('wrote', a.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
