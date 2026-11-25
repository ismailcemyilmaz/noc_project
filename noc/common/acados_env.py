"""Environment check for the host-side acados + genomix closed loop.

Chosen access path (noc/docs/acados_setup.md): acados runs on the HOST; the
host talks to genomixd inside the container over the Docker bridge network.

Call ``check()`` (or ``require()``) before building any acados solver. It
fails with an ``AcadosEnvError`` that lists every missing piece, instead of
the late, opaque errors acados gives (missing ``libacados.so`` at ctypes load
time, Tera renderer download attempts, include errors at compile time).

Environment variables:
  ACADOS_SOURCE_DIR   acados checkout with ``lib/``, ``include/``, ``bin/t_renderer``.
  LD_LIBRARY_PATH     must contain ``$ACADOS_SOURCE_DIR/lib`` (or a directory
                      whose ``libacados.so`` is byte-identical). Read by the
                      dynamic loader at process start, so it must be exported
                      in the shell, not set from Python.
  GENOMIX_HOST        ``<ip>:<port>`` of genomixd, e.g. ``172.17.0.2:8080``.
                      Required only by ``genomix_host()``. No default: the
                      bridge IP can change when the container is recreated.

CLI:  .venv/bin/python -m noc.common.acados_env [--genomix]
"""

import hashlib
import importlib
import importlib.metadata
import json
import os
import subprocess
import sys

LIBS = ('libacados.so', 'libblasfeo.so', 'libhpipm.so', 'libqpOASES_e.so')
INCLUDES = ('acados', 'acados_c', 'blasfeo/include', 'hpipm/include')


class AcadosEnvError(RuntimeError):
    """Raised when the acados / genomix environment is incomplete."""


def _sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def _first_on_path(name, path_var):
    for d in path_var.split(os.pathsep):
        if d and os.path.isfile(os.path.join(d, name)):
            return os.path.join(d, name)
    return None


def acados_commit(src):
    """Commit of the acados build: lib/git_commit_hash, else `git rev-parse`."""
    marker = os.path.join(src, 'lib', 'git_commit_hash')
    if os.path.isfile(marker):
        with open(marker) as f:
            short = f.read().strip()
    else:
        short = None
    try:
        full = subprocess.run(['git', '-C', src, 'rev-parse', 'HEAD'],
                              capture_output=True, text=True, timeout=10,
                              check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        full = None
    return {'lib_git_commit_hash': short, 'source_head': full}


def problems(environ=None, import_module=importlib.import_module):
    """Return (problems, info). Empty problems list means the env is usable."""
    env = os.environ if environ is None else environ
    errs, info = [], {}

    src = env.get('ACADOS_SOURCE_DIR')
    if not src:
        errs.append('ACADOS_SOURCE_DIR is not set (expected e.g. ~/acados).')
    elif not os.path.isdir(src):
        errs.append(f'ACADOS_SOURCE_DIR={src} is not a directory.')
    else:
        src = os.path.realpath(src)
        info['acados_source_dir'] = src
        libdir = os.path.join(src, 'lib')
        for lib in LIBS:
            if not os.path.isfile(os.path.join(libdir, lib)):
                errs.append(f'{libdir}/{lib} missing: build and `make install` acados.')
        for inc in INCLUDES:
            if not os.path.isdir(os.path.join(src, 'include', inc)):
                errs.append(f'{src}/include/{inc} missing.')
        tera = os.path.join(src, 'bin', 't_renderer')
        if not os.access(tera, os.X_OK):
            errs.append(f'{tera} missing or not executable: acados_template '
                        'would try to download it.')

        ld = env.get('LD_LIBRARY_PATH', '')
        found = _first_on_path('libacados.so', ld)
        ref = os.path.join(libdir, 'libacados.so')
        if found is None:
            errs.append(f'LD_LIBRARY_PATH does not contain {libdir}: '
                        f'export LD_LIBRARY_PATH={libdir}:$LD_LIBRARY_PATH')
        elif os.path.isfile(ref) and os.path.realpath(found) != os.path.realpath(ref):
            if _sha256(found) != _sha256(ref):
                errs.append(f'LD_LIBRARY_PATH resolves libacados.so to {found}, '
                            f'which differs from {ref}: rebuild/reinstall or '
                            'reorder LD_LIBRARY_PATH.')
        info['libacados_loaded_from'] = found
        info['acados_commit'] = acados_commit(src)

    for mod in ('casadi', 'acados_template'):
        try:
            m = import_module(mod)
            ver = getattr(m, '__version__', None)
            if ver is None:
                try:
                    ver = importlib.metadata.version(mod)
                except importlib.metadata.PackageNotFoundError:
                    pass
            info[f'{mod}_version'] = ver
        except ImportError as e:
            errs.append(f'cannot import {mod}: {e}. See README "Host environment".')
    return errs, info


def check(environ=None):
    """Raise AcadosEnvError listing all problems; return info dict when OK."""
    errs, info = problems(environ)
    if errs:
        raise AcadosEnvError('acados environment incomplete:\n  - ' + '\n  - '.join(errs))
    return info


require = check


def genomix_host(environ=None):
    """genomixd address from GENOMIX_HOST, validated as host:port."""
    env = os.environ if environ is None else environ
    host = env.get('GENOMIX_HOST')
    if not host:
        raise AcadosEnvError(
            'GENOMIX_HOST is not set. Get the container IP with\n'
            "  docker inspect tk3lab --format '{{.NetworkSettings.Networks.bridge.IPAddress}}'\n"
            'and export GENOMIX_HOST=<ip>:8080')
    name, sep, port = host.rpartition(':')
    if not sep or not name or not port.isdigit():
        raise AcadosEnvError(f'GENOMIX_HOST={host!r} is not of the form <ip>:<port>.')
    return host


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    try:
        info = check()
        if '--genomix' in argv:
            info['genomix_host'] = genomix_host()
    except AcadosEnvError as e:
        print(e, file=sys.stderr)
        return 1
    print(json.dumps(info, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
