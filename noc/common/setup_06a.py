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
      start() calls phynt.enable(wo=1, af=1). It disables the AF, tries and logs the maneuver
      initialisation, and currently REFUSES to reconnect uavpos.reference to maneuver/desired
      (ModeError): maneuver.desired has no position while maneuver is idle
      (IDLE_REFERENCE_NOTE, noc/results/05_preflight_diagnosis.md). Chain choice pending.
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
    """Raised by the impedance setup; .report holds everything logged up to the failure."""

    def __init__(self, msg, report=None):
        super().__init__(msg)
        self.report = report or {}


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


def call_result(handle, timeout=5.0):
    """genomix request sent with ack=True -> wait for completion and record status/result.
    Never raises (the outcome is data for the log)."""
    out = {'reply': repr(handle)[:200]}
    try:
        if hasattr(handle, 'wait'):
            handle.wait(timeout=timeout)
        out['status'] = repr(getattr(handle, 'status', None))[:200]
        out['result'] = repr(getattr(handle, 'result', None))[:400]
    except Exception as e:      # exception raised by the service (e.g. maneuver e_nostate) ends here
        out['error'] = f'{type(e).__name__}: {e}'[:400]
    return out


IDLE_REFERENCE_NOTE = (
    'maneuver publishes desired.pos only while a motion runs; at the end of every goto it publishes '
    'a desired without pos and keeps it (t04 npz: man_des pos valid 26 % of the flight, ts frozen '
    'between gotos; preflight before the first goto: pos None). uavpos would read a reference without '
    'position during every hover and the whole contact hold. Its behaviour then is not documented '
    '(uavpos README: servo throws e_input, condition not stated). uavpos is therefore NOT connected to '
    'maneuver/desired; the chain choice is open (noc/results/05_preflight_diagnosis.md).')


def after_start(m, mode='admittance', sleep=None, wait_s=3.0):
    """Call right after 06a start(). Admittance: no-op.
    Impedance: AF off / WO on (06a start() enabled both), then the maneuver initialisation is
    tried and logged (set_current_state, then a goto to the current pose; every reply waited for
    and recorded). Because maneuver.desired holds no position while maneuver is idle
    (IDLE_REFERENCE_NOTE), uavpos.reference is NOT reconnected: a ModeError carrying the full
    report is raised, so no flight starts. The chain left behind is logged:
    uavpos.reference <- phynt/desired (06a wiring), phynt AF off, WO on."""
    if mode not in MODES:
        raise ValueError(f'mode {mode!r} not in {MODES}')
    if mode == 'admittance':
        return {'mode': mode, 'note': '06a chain unchanged'}
    sleep = time.sleep if sleep is None else sleep
    rep = {'mode': mode}
    try:
        rep['phynt_enable'] = dict(sent={'wo': True, 'af': False},
                                   reply=repr(m.phynt.enable(enable={'wo': True, 'af': False}))[:200])
        rep['maneuver_desired_after_start'] = _rb(io.read_maneuver_desired(m.maneuver))
        # documented initialisation: set_current_state (activity, reads state), then goto
        rep['set_current_state'] = call_result(m.maneuver.set_current_state(ack=True))
        rep['maneuver_desired_after_set_current_state'] = _rb(io.read_maneuver_desired(m.maneuver))
        p = io.read_pom(m.pom)[0]['pos']
        args = (float(p[0]), float(p[1]), float(p[2]), 0, 1.0)
        rep['ground_goto'] = dict(args=list(args), **call_result(m.maneuver.goto(*args, ack=True), timeout=wait_s))
        seen, t = [], 0.0
        while t < wait_s:
            md = _rb(io.read_maneuver_desired(m.maneuver))
            seen.append(md['valid_pos'])
            sleep(0.1); t += 0.1
        rep['maneuver_desired_after_ground_goto'] = dict(md, frac_valid_over_wait=float(sum(seen) / len(seen)),
                                                          waited_s=t)
        rep['chain_left'] = dict(uavpos_reference='phynt/desired (06a wiring, not reconnected)',
                                 phynt={'af': False, 'wo': True}, verify=verify_chain(m))
    except ModeError:
        raise
    except Exception as e:
        rep['error'] = f'{type(e).__name__}: {e}'[:400]
        raise ModeError(f'impedance initialisation failed: {rep["error"]}', rep) from e
    rep['decision'] = IDLE_REFERENCE_NOTE
    print(f"[setup_06a] impedance: set_current_state {rep['set_current_state']}; ground goto {rep['ground_goto']}; "
          f"desired after goto {rep['maneuver_desired_after_ground_goto']}", flush=True)
    raise ModeError('uavpos not connected to maneuver/desired: ' + IDLE_REFERENCE_NOTE, rep)


def probe_idle_reference(m, duration=2.0, sleep=None, z_max=0.5):
    """GROUND ONLY, opt-in (t05 --check --probe-idle-reference): what does uavpos do with an idle
    maneuver/desired (no pos)? Connects uavpos.reference <- maneuver/desired for `duration` s,
    samples genom_state / uav_input / get_reference at 10 Hz, then reconnects phynt/desired and
    restarts uavpos.servo if it stopped. Refuses when the robot is not on the ground."""
    sleep = time.sleep if sleep is None else sleep
    z = float(io.read_pom(m.pom)[0]['pos'][2])
    if not z < z_max:
        raise ModeError(f'probe_idle_reference refused: pom z = {z:.3f} m >= {z_max} (ground only)')
    rep = {'z': z, 'maneuver_desired': _rb(io.read_maneuver_desired(m.maneuver)), 'samples': []}
    rep['connect'] = repr(m.uavpos.connect_port({'local': 'reference', 'remote': REF_IMPEDANCE}))[:200]
    try:
        t = 0.0
        while t < duration:
            ui = io.read_uavpos_uav_input(m.uavpos)[0]
            rep['samples'].append(dict(t=t, servo=_servo_running(m.uavpos.genom_state()), uav_input_ts=ui['ts'],
                                       thrust=[float(x) for x in ui['thrust']],
                                       get_reference=_rb(read_uavpos_get_reference(m.uavpos))))
            sleep(0.1); t += 0.1
    finally:
        rep['reconnect'] = repr(m.uavpos.connect_port({'local': 'reference', 'remote': REF_ADMITTANCE}))[:200]
        if not _servo_running(m.uavpos.genom_state()):
            rep['servo_restart'] = call_result(m.uavpos.servo(ack=True), timeout=1.0)
        rep['after'] = verify_chain(m)
    sm = rep['samples']
    rep['summary'] = dict(servo_running_all=all(x['servo'] for x in sm),
                          uav_input_advancing=len(sm) > 1 and sm[-1]['uav_input_ts'] > sm[0]['uav_input_ts'],
                          get_reference_pos_valid=[x['get_reference']['valid_pos'] for x in sm][-1:])
    print(f"[setup_06a] idle-reference probe: {rep['summary']}", flush=True)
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
