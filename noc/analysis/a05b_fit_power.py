"""
a05b_fit_power — pre-flight power check of the t05b natural-frequency criterion (COMPUTED, no flight).

Question: with a perfect controller (true omega_n = sqrt(K_y/m), zeta = 0.5), how often does the
pre-registered single-step fit (t05b fit_step) land outside +-20 %, when the y position carries the
hover disturbance measured in t05a?

Noise model (assumption): pom y - phynt desired y in t05a hover (nominal 8..44 s), mean removed,
replayed as additive noise from random offsets. In t05a the AF was in the chain; the disturbance
under reference shaping may differ.

Usage: .venv/bin/python -m noc.analysis.a05b_fit_power [n_trials]
Writes noc/results/05b_fit_power.json. Seed 0.
"""

import json
import math
import os
import sys

import numpy as np

from noc.common.params import MASS
from noc.tests.t05b_ref_shaping_probe import fit_step, step_response

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
NPZ = os.path.join(REPO, 'logs', 'noc', 't05a_gain_probe', 't05a_gain_probe.npz')
OUT = os.path.join(REPO, 'noc', 'results', '05b_fit_power.json')
TOL = 0.20
ZETA = 0.5
DELAY = 0.04
SEED = 0


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    n = int(argv[0]) if argv else 200
    d = np.load(NPZ)
    m = np.isfinite(d['phynt_des.pos'][:, 1]) & (d['t_nominal'] > 8) & (d['t_nominal'] < 44)
    noise = (d['pom.pos'][:, 1] - d['phynt_des.pos'][:, 1])[m]
    noise = noise - noise.mean()
    t = np.arange(0, 10, 0.02)
    rng = np.random.default_rng(SEED)

    def ratio(K, amp):
        wn = math.sqrt(K / MASS)
        s = rng.integers(0, noise.size - t.size)
        y = amp * np.where(t >= 2.0 + DELAY, step_response(t - 2.0 - DELAY, wn, ZETA), 0) + noise[s:s + t.size]
        return fit_step(t, y, 2.0, 0.0, amp, K, MASS, ZETA)['ratio']

    res = dict(noise_source=os.path.relpath(NPZ, REPO), noise_std_m=float(noise.std()), n_trials=n, seed=SEED,
               zeta=ZETA, tol=TOL, label='COMPUTED (simulated fits), not a measurement', cases={})
    for amp in (0.2, 0.3, 0.4):
        c = {}
        for K in (5.0, 10.0):
            single = np.array([ratio(K, amp) for _ in range(n)])
            pair = np.array([(ratio(K, amp) + ratio(K, amp)) / 2 for _ in range(n)])
            c[str(K)] = dict(single_fail=float(np.mean(np.abs(single - 1) > TOL)),
                             single_ratio_std=float(single.std()),
                             mean_of_2_fail=float(np.mean(np.abs(pair - 1) > TOL)),
                             lateral_force_at_step_N=K * amp)
        c['P_all_4_single_pass'] = float(np.prod([(1 - c[k]['single_fail']) ** 2 for k in ('5.0', '10.0')]))
        c['P_both_mean_of_2_pass'] = float(np.prod([1 - c[k]['mean_of_2_fail'] for k in ('5.0', '10.0')]))
        res['cases'][str(amp)] = c
    with open(OUT, 'w') as f:
        json.dump(res, f, indent=1)
    print(json.dumps(res, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
