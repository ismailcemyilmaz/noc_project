"""
06a setup with the uavatt rotor_measure fix (F1 in noc/results/00b_diagnosis.md).

src/06a-physical-interaction/model_hexa_fa.py is NOT modified: it is loaded as a
module, its setup() is called unchanged, then one extra connection is made:

    uavatt.rotor_measure (in)  <-  rotorcraft/rotor_measure (out)

Before connecting, the port name is verified twice; on failure an exception is
raised and nothing is connected:
  1. documentation: noc/docs/genom/uavatt/README.adoc declares
     '=== rotor_measure (in)' of type '::or_rotorcraft::output'
     (skipped with a recorded note if the doc file is absent);
  2. live interface: the rotorcraft handle exposes 'rotor_measure' and reading it
     returns {'rotor_measure': {'rotor': [...]}} (or_rotorcraft::output).

Modes (group decision: only impedance is used for comparisons):
  'admittance' (default, unchanged 06a chain):
      maneuver/desired -> phynt (AF + WO) -> phynt/desired -> uavpos.reference
  'impedance': the AF leaves the reference chain, uavpos (f = m a_d + Kp (p_d - p) +
      Kv (v_d - v) + m g, Kixy = 0) is the impedance controller:
      maneuver/desired -> uavpos.reference;  phynt WO only (enable wo=1, af=0).
      setup(m, 'impedance') checks Kixy == 0 (06a default gains are kept).
      after_start(m, 'impedance') must be called right after 06a start(), because
      start() calls phynt.enable(wo=1, af=1) and starts uavpos.servo on phynt/desired.
      It disables the AF, makes maneuver.desired valid (goto the current pose if it is
      empty), reconnects uavpos.reference, and reads everything back.
"""


import importlib.util
import os
import re
import time

from noc.common import telekyb_io as io

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
MODEL_06A = os.path.join(REPO, 'src', '06a-physical-interaction', 'model_hexa_fa.py')
UAVATT_DOC = os.path.join(REPO, 'noc', 'docs', 'genom', 'uavatt', 'README.adoc')

LOCAL_PORT = 'rotor_measure'
REMOTE_PORT = 'rotorcraft/rotor_measure'
PORT_TYPE = '::or_rotorcraft::output'


class PortCheckError(RuntimeError):
    pass


CONTAINER_WS = '/shared-workspace'   # 06a module-level LOG_DIR lives here (os.makedirs at import)


class HostPathError(RuntimeError):
    pass


def check_container_ws(path=None, repo=None):
    """Host runs: 06a creates '/shared-workspace/logs/...' at import, so that path must
    exist on the host and resolve to this repo (symlink, noc/docs/acados_setup.md)."""
    path = CONTAINER_WS if path is None else path
    repo = REPO if repo is None else repo
    fix = f'sudo ln -s {repo} {path}'
    if not os.path.isdir(path):
        raise HostPathError(f'{path} does not exist on this host; 06a writes its logs there at import.\n'
                            f'Create the symlink once:\n  {fix}')
    if os.path.realpath(path) != os.path.realpath(repo):
        raise HostPathError(f'{path} resolves to {os.path.realpath(path)}, not to {repo}.\n'
                            f'Point it at this repo:\n  sudo ln -sfn {repo} {path}')


def load_06a(log_dir, host=None):
    """Import 06a (connects genomix, loads components) and redirect its LOG_DIR.

    host: genomixd address '<ip>:<port>' for runs from the host
    (noc/docs/acados_setup.md). 06a calls ``genomix.connect()`` with no argument
    (localhost:8080, correct inside the container); with ``host`` that call is
    redirected for the duration of the import only, and /shared-workspace must exist on
    the host (check_container_ws). 06a is not modified.
    """
    if host:
        check_container_ws()
    import genomix

    spec = importlib.util.spec_from_file_location('model_hexa_fa', MODEL_06A)
    mod = importlib.util.module_from_spec(spec)
    orig = genomix.connect
    if host:
        genomix.connect = lambda *a, **k: orig(host)
    try:
        spec.loader.exec_module(mod)
    finally:
        genomix.connect = orig
    mod.LOG_DIR = log_dir  # 06a stop() copies component logs here
    return mod


def check_doc(path=UAVATT_DOC):
    if not os.path.exists(path):
        return {'doc': path, 'checked': False, 'note': 'doc file not present'}
    with open(path) as f:
        txt = f.read()
    m = re.search(r'=== rotor_measure \((in|out)\)(.*?)\n\'\'\'', txt, re.S)
    if not m:
        raise PortCheckError(f'{path}: no rotor_measure port section')
    direction, body = m.group(1), m.group(2)
    if direction != 'in' or PORT_TYPE not in body:
        raise PortCheckError(f'{path}: rotor_measure is ({direction}), type ok={PORT_TYPE in body}')
    return {'doc': path, 'checked': True, 'direction': direction, 'type': PORT_TYPE}


def check_live(rotorcraft):
    if not hasattr(rotorcraft, 'rotor_measure'):
        raise PortCheckError('rotorcraft handle has no rotor_measure port')
    out, valid = io.read_rotor_measure(rotorcraft)  # raises PortFormatError on wrong structure
    return {'live_read': True, 'n_rotors': out['n_rotors'], 'velocity_valid': valid['velocity'],
            'ts_valid': valid['ts']}


MODES = ('admittance', 'impedance')
REF_IMPEDANCE = 'maneuver/desired'
REF_ADMITTANCE = 'phynt/desired'
GAINS_06A = {'Kpxy': 5.0, 'Kpz': 25.0, 'Kvxy': 7.0, 'Kvz': 18.0, 'Kixy': 0.0, 'Kiz': 1.0}


class ModeError(RuntimeError):
    pass


def check_gains(uavpos, expected=GAINS_06A):
    """Read the uavpos gains back; Kixy must be 0 (raises ModeError). Other differences from
    the 06a defaults are reported, not raised."""
    g = io.read_uavpos_servo_gain(uavpos)
    if g['Kixy'] != 0.0:
        raise ModeError(f'impedance mode needs Kixy = 0, uavpos reads {g}')
    diff = {k: (g[k], v) for k, v in expected.items() if g.get(k) != v}
    rep = {'read_back': g, 'Kixy_zero': True, 'differs_from_06a_defaults': diff}
    print(f'[setup_06a] uavpos gains read back {g}; Kixy = 0 OK; differs from 06a defaults: {diff or "none"}',
          flush=True)
    return rep


def setup(m, mode='admittance'):
    """06a setup() + verified uavatt rotor_measure connection. Returns a report dict.
    mode='impedance' also checks Kixy = 0; the chain itself is changed by after_start()."""
    if mode not in MODES:
        raise ValueError(f'mode {mode!r} not in {MODES}')
    m.setup()
    rep = {'mode': mode, 'local': LOCAL_PORT, 'remote': REMOTE_PORT}
    rep['doc_check'] = check_doc()
    rep['live_check'] = check_live(m.rotorcraft)
    rep['connect_reply'] = m.uavatt.connect_port({'local': LOCAL_PORT, 'remote': REMOTE_PORT})
    print(f'[setup_06a] uavatt.{LOCAL_PORT} <- {REMOTE_PORT} connected; {rep}', flush=True)
    if mode == 'impedance':
        rep['gains_after_setup'] = check_gains(m.uavpos)
    return rep


def _rb(sample):
    out, valid = sample
    return dict(ts=out['ts'], pos=[float(x) for x in out['pos']], valid_pos=bool(valid['pos']))


def _servo_running(state):
    return 'servo' in repr(state)


def after_start(m, mode='admittance', sleep=time.sleep, wait_s=3.0, settle_s=0.5):
    """Call right after 06a start(). Admittance: no-op. Impedance: AF off, reference chain
    maneuver/desired -> uavpos, everything read back. Raises ModeError when the uavpos servo
    is not running, uav_input stops updating or Kixy != 0 afterwards."""
    if mode not in MODES:
        raise ValueError(f'mode {mode!r} not in {MODES}')
    if mode == 'admittance':
        return {'mode': mode, 'note': '06a chain unchanged'}
    rep = {'mode': mode}
    # 1. AF off, WO on (06a start() enabled both)
    rep['phynt_enable_reply'] = repr(m.phynt.enable(enable={'wo': True, 'af': False}))[:200]
    rep['phynt_enable_sent'] = {'wo': True, 'af': False}
    # 2. maneuver.desired must be valid before uavpos reads it (idle maneuver publishes pos None)
    md = io.read_maneuver_desired(m.maneuver)
    rep['maneuver_desired_before'] = _rb(md)
    if not md[1]['pos']:
        p = io.read_pom(m.pom)[0]['pos']
        args = (float(p[0]), float(p[1]), float(p[2]), 0, 1.0)
        rep['hold_goto'] = dict(args=list(args), reply=repr(m.maneuver.goto(*args, ack=True))[:200])
        t = 0.0
        while t < wait_s:
            sleep(0.1); t += 0.1
            md = io.read_maneuver_desired(m.maneuver)
            if md[1]['pos']:
                break
        rep['hold_goto']['waited_s'] = t
    rep['maneuver_desired_after'] = _rb(md)
    if not md[1]['pos']:
        raise ModeError(f'maneuver.desired still has no position after {wait_s} s; uavpos not reconnected')
    # 3. reconnect uavpos.reference (servo keeps running, as in t05b)
    ui0 = io.read_uavpos_uav_input(m.uavpos)[0]['ts']
    rep['connect_reply'] = repr(m.uavpos.connect_port({'local': 'reference', 'remote': REF_IMPEDANCE}))[:200]
    rep['reference_source'] = REF_IMPEDANCE
    sleep(settle_s)
    rep['verify'] = verify_chain(m, ui0)
    v = rep['verify']
    if not v['uavpos_servo_running'] or not v['uav_input_advancing']:
        raise ModeError(f'uavpos after reconnect: {v}')
    print(f"[setup_06a] impedance chain: uavpos.reference <- {REF_IMPEDANCE}; phynt af off / wo on; "
          f"source evidence {v['reference_source_evidence']}; gains {v['gains']['read_back']}", flush=True)
    return rep


def verify_chain(m, ui_ts_before=None):
    """Read back what can be read: uavpos gains, genom_state (servo running), uav_input
    advancing, and which port uavpos.get_reference matches (genomix exposes no port
    connection list; phynt has no getter for enable, so the AF state is shown by
    phynt.desired == maneuver.desired once a force acts, see the analysis)."""
    rep = {'gains': check_gains(m.uavpos)}
    st = m.uavpos.genom_state()
    rep['uavpos_genom_state'] = repr(st)[:600]
    rep['uavpos_servo_running'] = _servo_running(st)
    ui = io.read_uavpos_uav_input(m.uavpos)[0]['ts']
    rep['uav_input_ts'] = ui
    rep['uav_input_advancing'] = bool(ui_ts_before is None or ui > ui_ts_before)
    ref = _rb(read_uavpos_get_reference(m.uavpos))
    man = _rb(io.read_maneuver_desired(m.maneuver))
    phy = _rb(io.read_phynt_desired(m.phynt))
    same = lambda a, b: (a['valid_pos'] and b['valid_pos'] and
                         all(abs(x - y) < 1e-9 for x, y in zip(a['pos'], b['pos'])))
    rep.update(uavpos_get_reference=ref, maneuver_desired=man, phynt_desired=phy)
    rep['reference_source_evidence'] = dict(
        pos_equals_maneuver=same(ref, man), pos_equals_phynt=same(ref, phy),
        ts_equals_maneuver=ref['ts'] == man['ts'], ts_equals_phynt=ref['ts'] == phy['ts'])
    return rep


def read_uavpos_get_reference(uavpos):
    """uavpos function get_reference: the reference uavpos currently uses."""
    return io.flatten(io.unwrap(uavpos.get_reference(), 'reference'), io.RB_FIELDS)
