"""Host -> container genomixd reachability probe (read-only).

Connects to genomixd at $GENOMIX_HOST, loads the pom client and reads the
`frame robot` OUTPUT port n times. Calls no service and writes no port.
Only transport and latency are tested; port contents are not validated.

Run on the host, while the simulation is up:
  export GENOMIX_HOST=$(docker inspect tk3lab --format '{{.NetworkSettings.Networks.bridge.IPAddress}}'):8080
  .venv/bin/python -m noc.experiments.genomix_host_probe [--n 200]
"""

import argparse
import json
import os
import statistics
import sys
import time

from noc.common import acados_env
from noc.common import telekyb_io as io

PLUGINS = '/opt/openrobots/lib/genom/pocolibs/plugins'   # path inside the container


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--n', type=int, default=200)
    p.add_argument('--out', default='noc/results/acados_qp_check/genomix_host_probe.json')
    a = p.parse_args(argv)
    try:
        host = acados_env.genomix_host()
    except acados_env.AcadosEnvError as e:
        print(e, file=sys.stderr)
        return 2
    import genomix

    t = time.perf_counter()
    g = genomix.connect(host)
    t_connect = time.perf_counter() - t
    g.rpath(PLUGINS)
    pom = g.load('pom')
    dt = []
    for _ in range(a.n):
        t = time.perf_counter()
        sample, valid = io.read_pom(pom)
        dt.append(time.perf_counter() - t)
    g.close()
    dt.sort()
    q = lambda f: 1e3 * dt[min(len(dt) - 1, int(f * len(dt)))]
    res = {
        'genomix_host': host,
        'genomix_client_version': genomix.VERSION,
        'connect_ms': 1e3 * t_connect,
        'n_reads': a.n,
        'read_pom_ms': {'median': 1e3 * statistics.median(dt), 'p95': q(0.95), 'max': 1e3 * dt[-1]},
        'last_sample_valid': valid,
        'last_sample_ts': sample.get('ts'),
        'note': 'transport/latency only; pom content not validated',
    }
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    with open(a.out, 'w') as f:
        json.dump(res, f, indent=1)
    print(json.dumps(res, indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
