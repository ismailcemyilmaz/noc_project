"""Error of the stated assumption xi_bar_k = xi_0 (constant over the horizon), from the t06 levels.

Data per level (noc/results/06_k_sweep/metrics.json, levels[]): K_x (scheduled), xi = d0_meas_m
(median x_d - x, pom) [ÖLÇÜM], F = F_meas_N (F/T, 0.5 s MA median) [ÖLÇÜM].

At level i the MPC measures xi_i and predicts at level j: F_hat = K_j xi_i. Errors [HESAP]:
  assumption error  e_xi  = K_j xi_i - K_j xi_j   (what the constant-xi assumption alone adds)
  total error       e_tot = K_j xi_i - F_j        (against the F/T measurement at level j)
  model error       e_mod = K_j xi_j - F_j        (the C2 error of F = K xi itself, xi measured at j)
Adjacent levels differ by Delta K = 2 N/m = r * N * dt (2 N/m/s * 20 * 0.05 s): the largest K change one
horizon can plan, so the adjacent pairs bound the in-horizon error at the default settings.
"""

import json
import os

import numpy as np

from noc.common import setup_06a

T06_METRICS = os.path.join(setup_06a.REPO, 'noc', 'results', '06_k_sweep', 'metrics.json')


def load_levels(path=T06_METRICS):
    with open(path) as f:
        d = json.load(f)
    lv = [l for l in d['levels'] if l['level'].startswith('L')]
    return [dict(level=l['level'], K=float(l['K_x']), xi=float(l['d0_meas_m']), F=float(l['F_meas_N'])) for l in lv]


def pair(a, b):
    Fh = b['K'] * a['xi']
    return dict(frm=a['level'], to=b['level'], K_from=a['K'], K_to=b['K'], dK=b['K'] - a['K'],
                xi_from=a['xi'], xi_to=b['xi'], F_hat=Fh, F_true_model=b['K'] * b['xi'], F_meas=b['F'],
                e_xi_N=Fh - b['K'] * b['xi'], e_xi_rel=(Fh - b['K'] * b['xi']) / (b['K'] * b['xi']),
                e_tot_N=Fh - b['F'], e_tot_rel=(Fh - b['F']) / b['F'],
                e_mod_N=b['K'] * b['xi'] - b['F'], e_mod_rel=(b['K'] * b['xi'] - b['F']) / b['F'])


def analyse(levels=None):
    levels = levels or load_levels()
    adj = [pair(levels[i], levels[i + 1]) for i in range(len(levels) - 1)] + \
          [pair(levels[i + 1], levels[i]) for i in range(len(levels) - 1)]
    full = [pair(levels[0], levels[-1]), pair(levels[-1], levels[0])]
    K = np.array([l['K'] for l in levels])
    xi = np.array([l['xi'] for l in levels])
    slope, icpt = np.polyfit(K, xi, 1)
    ea = np.array([abs(p['e_xi_rel']) for p in adj])
    return dict(levels=levels, adjacent=adj, full_range=full,
                xi_fit=dict(slope_m_per_N_per_m=float(slope), intercept_m=float(icpt),
                            note='least-squares line xi = a K + c over the 5 levels [HESAP]; a check, not used by the MPC'),
                adjacent_abs_rel_e_xi=dict(max=float(ea.max()), mean=float(ea.mean())),
                adjacent_abs_e_xi_N=dict(max=float(max(abs(p['e_xi_N']) for p in adj))))
