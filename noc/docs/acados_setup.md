# acados setup and closed-loop access path

Date: 2026-11-25. Host: Ubuntu, Python 3.12.3, Docker 29.8.0. Container: `tk3lab` (`art/tk3lab:ionic-0.2`).

## Decision

**acados runs on the host. The host reaches genomixd in the container over the Docker bridge network,
at `<container bridge IP>:8080`.** Nothing is installed in the container.

The container fallback (section 4) is not needed. It is listed for the case where the host path breaks.

## 1. acados on the host (verified)

| Item | Value | Source |
|---|---|---|
| acados source | `~/acados`, origin `https://github.com/acados/acados.git` | `git remote -v` |
| acados commit | `dc6668f8538e49831f03a36ddf755de6e92d38ea` (`v0.5.4-7-gdc6668f85`, 2026-05-18) | `git rev-parse HEAD`, `lib/git_commit_hash` |
| `acados_template` | 0.5.1, editable install from `~/acados/interfaces/acados_template` | `pip show` |
| casadi | 3.7.2 (pinned in `requirements.txt`; the 3.7 series is the newest acados `dc6668f` tests) | `pip show` |
| Tera renderer | `~/acados/bin/t_renderer` | file present |
| Libraries | `libacados`, `libblasfeo`, `libhpipm`, `libqpOASES_e` | `~/acados/lib` |

The `acados_template` package metadata says 0.5.1 while the checkout is at tag v0.5.4+7. This is what
was observed. The commit hash is the reference, not the package version.

`~/.bashrc` puts `~/acados_install/lib` first on `LD_LIBRARY_PATH`, so `libacados.so` is loaded from there.
On 2026-11-25 the four libraries in `~/acados_install/lib` and `~/acados/lib` had identical SHA-256.
`acados_env.check()` fails if they stop being identical.

### QP smoke test

`noc/control/acados_qp_check.py` builds one small linear OCP shaped like formulation A:

- state `K` ∈ R³, input `ΔK` ∈ R³
- dynamics `K⁺ = K + ΔK`, N = 20, dt = 1
- LINEAR_LS cost
- box bounds on `K` and `ΔK`

The numbers are test values, not physical parameters. The bounds are chosen so that lower state bounds,
upper state bounds and rate bounds are all active.

The script solves the problem with both QP solvers (SQP, tolerances 1e-10). It then checks each solution
independently with a KKT certificate on the condensed problem. The certificate uses scipy NNLS for the
multipliers and no QP solver.

Result: [`noc/results/acados_qp_check/result.json`](../results/acados_qp_check/result.json)

| | PARTIAL_CONDENSING_HPIPM | FULL_CONDENSING_QPOASES |
|---|---|---|
| status | 0 | 0 |
| SQP / QP iterations | 1 / 13 | 1 / 55 |
| cost | 3721.98205080757 | 3721.98205080763 |
| `time_tot` (first solve) | 0.96 ms | 2.77 ms |
| KKT: max primal violation | 3.6e-15 | 1.2e-12 |
| KKT: max stationarity residual (max \|∇J\| = 289) | 8.5e-14 | 1.0e-13 |

Active constraints at the solution: 20 at the lower `K` bound, 11 at the upper `K` bound, 19 at the `ΔK` bound.

HPIPM against qpOASES: max |Δx| = 2.6e-12, max |Δu| = 2.6e-12, |Δcost| = 5.9e-11.

The solve times are single wall-clock measurements on this host, not benchmarks.

Warning seen, with no effect on this result:

- `FULL_CONDENSING_QPOASES does not support one-sided constraints yet.` All bounds here are two-sided.

casadi history: the first run used casadi 3.8.2. acados warned `CasADi version 3.8.2 is not tested with
acados yet.` casadi is now pinned to 3.7.2. With 3.7.2 the warning is gone, and status, iteration counts,
cost, solver agreement and KKT values are the same as with 3.8.2 to the printed precision.

The generated C code goes to `build/acados_qp_check/`, which is gitignored. The problem is deterministic,
so no seed is needed.

```bash
.venv/bin/python -m noc.control.acados_qp_check      # writes result.json
.venv/bin/python -m unittest noc.tests.test_acados_env
```

## 2. Container network and genomixd access from the host

`docker inspect tk3lab`:

- `NetworkMode=bridge`
- only `80/tcp → 6080` (noVNC) is published
- container IP `172.17.0.2` on 2026-11-25

Inside the container, `genomixd` listens on `0.0.0.0:8080`, its default port. That port is **not published**:
`localhost:8080` from the host fails. **The bridge IP works:** `curl http://172.17.0.2:8080/` returns an
HTTP reply.

### Python client on the host

The client is `robotpkg-py312-python-genomix` 1.2.1. It is pure Python, uses only the standard library and
targets Python 3.12, the same version as the host. It was copied unchanged from the container into the host
venv. Only the container was read: `docker cp` copies out of the container.

```bash
docker cp tk3lab:/opt/openrobots/lib/python3.12/site-packages/genomix \
          ~/noc-ws/.venv/lib/python3.12/site-packages/
```

The per-file SHA-256 of the copied files matches the container. `genomix.connect('172.17.0.2:8080')`
succeeds. genomixd checks that the server version is at least 1.7.1, and the server is 1.8.

### Read probe

`noc/experiments/genomix_host_probe.py`, run while the simulation was up. It loads `pom` and reads the
`frame robot` output port 200 times. It calls no service and writes no port.

Result: [`genomix_host_probe.json`](../results/acados_qp_check/genomix_host_probe.json)

| | Measured |
|---|---|
| connect | 7.3 ms |
| `read_pom` median | 0.27 ms |
| `read_pom` p95 | 2.0 ms |
| `read_pom` max | 4.4 ms |

All fields were valid. Only transport and latency were tested. The pom content was not checked, because the
stack had not run `setup()` and the pose was all zeros.

```bash
export GENOMIX_HOST=$(docker inspect tk3lab --format '{{.NetworkSettings.Networks.bridge.IPAddress}}'):8080
.venv/bin/python -m noc.experiments.genomix_host_probe
```

### Container paths on the host: `/shared-workspace` symlink

06a uses container paths. At import, `model_hexa_fa.py:54` runs `os.makedirs` on
`LOG_DIR = '/shared-workspace/logs/06a-physical-interaction/gazebo'`. On the host this fails unless the path
exists. A symlink to the repo was created on the host on 2026-11-25:

```bash
sudo ln -s ~/noc-ws /shared-workspace      # once per host; /shared-workspace -> /home/<user>/noc-ws
```

The bind mount puts the same directory at `/shared-workspace` in the container, so a path written by 06a
or by a component names the same file on both sides.

When `host` is given, `setup_06a.load_06a(log_dir, host)` checks first that `/shared-workspace` exists and
resolves to this repo (`check_container_ws`). Otherwise it raises `HostPathError` with the `ln` command
above.

Component logs are not covered by the symlink, because 06a `start()` writes them to the container's
`/tmp`. Host runs copy them out with `docker cp` (`flight.fetch_container_logs`).

### Constraints of this path

- **The bridge IP is not fixed.** It can change when the container is recreated. `GENOMIX_HOST` has no
  default and must be set each session with the command above.
- **The path works only from this host.** Port 8080 is not published, so another machine cannot reach
  genomixd this way.
- **The client runs on wall-clock time.** The simulation runs at RTF ≈ 0.64–0.68 (t04). A host-side
  controller must use the simulation timestamps (`ts`) from the ports, not its own clock.
- **Writes are not tested yet.** Input ports such as `phynt.reference` and service calls such as
  `set_af_parameters` have not been tested from the host. Only one output port was read. The first
  closed-loop test must check the `set_af_parameters` round trip from the host. Inside the container, the
  measured p95 is 6–8 ms (t02, t03).
- **The genomix client is not in `requirements.txt`.** It is not pip-installable from this repo. Use the
  `docker cp` command above, and repeat it if the image updates the client.

## 3. Environment check: `noc/common/acados_env.py`

`acados_env.check()` raises `AcadosEnvError` that lists every problem it finds:

- `ACADOS_SOURCE_DIR` is unset or not a directory.
- A library is missing in `$ACADOS_SOURCE_DIR/lib`.
- An include directory is missing.
- `bin/t_renderer` is missing. Without it, `acados_template` would try to download one.
- `LD_LIBRARY_PATH` does not reach `libacados.so`.
- `LD_LIBRARY_PATH` resolves `libacados.so` to a copy whose bytes differ from `$ACADOS_SOURCE_DIR/lib`.
- `casadi` or `acados_template` cannot be imported.

`acados_env.genomix_host()` requires `GENOMIX_HOST=<ip>:<port>`.

`LD_LIBRARY_PATH` is read by the dynamic loader at process start. It must be exported in the shell, not set
from Python.

```bash
export ACADOS_SOURCE_DIR=$HOME/acados
export LD_LIBRARY_PATH=$HOME/acados/lib:$LD_LIBRARY_PATH
.venv/bin/python -m noc.common.acados_env --genomix     # prints commit and versions, exit 1 on error
```

## 4. Fallback: acados inside the container (not done, not needed)

This was gathered read-only from the container on 2026-11-25. Nothing was installed.

| Need | Container has |
|---|---|
| cmake ≥ 3.13 | cmake 3.28.3 |
| C compiler | gcc/g++ 13.3.0, make |
| Python | 3.12.3, pip 24.0 (system), numpy 2.4.4 |
| casadi | **missing** |
| acados_template | **missing** |
| git | needed for the submodules. A clone made on the host is visible in the container through the bind mount. |
| OS | Ubuntu 24.04.4 |

If the host path fails, build acados under `/shared-workspace` so that the build survives the container.
Clone on the host first, since no network is needed in the container:

```bash
# HOST
cd ~/noc-ws && git clone https://github.com/acados/acados.git build/acados-ctr
cd build/acados-ctr && git checkout dc6668f8538e49831f03a36ddf755de6e92d38ea && git submodule update --recursive --init
mkdir -p bin && cp ~/acados/bin/t_renderer bin/     # container has no copy; avoids a download
```

```bash
# CONTAINER (T2)
cd /shared-workspace/build/acados-ctr && mkdir -p build && cd build
cmake -DACADOS_WITH_QPOASES=ON -DACADOS_PYTHON=ON .. && make -j4 install
python3 -m venv --system-site-packages /shared-workspace/build/venv-ctr
/shared-workspace/build/venv-ctr/bin/pip install casadi==3.7.2 -e /shared-workspace/build/acados-ctr/interfaces/acados_template
export ACADOS_SOURCE_DIR=/shared-workspace/build/acados-ctr
export LD_LIBRARY_PATH=$ACADOS_SOURCE_DIR/lib:$LD_LIBRARY_PATH
/shared-workspace/build/venv-ctr/bin/python -m noc.control.acados_qp_check
```

The genomix module is at `/opt/openrobots/lib/python3.12/site-packages`. A plain `docker exec` shell could not
import it (`PYTHONPATH` empty), so the venv may need that path on `PYTHONPATH`. This is unverified, as is
pip network access in the container.
