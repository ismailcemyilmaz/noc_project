"""
Fake genomix component handles for dry runs of t00/t01 scripts on the host.

Reply structures copy the real ones (logs/t00_probe.txt, logs/noc/t00/preflight.json,
noc/docs/genom/*/README.adoc). Input ports raise the TypeError genomix raises
without a 'path' argument, so any accidental input-port read fails loudly.
"""

import copy
import types

import numpy as np

INPUT_PORT_ERR = "Handle.__partial_pub.<locals>.partial() missing 1 required positional argument: 'path'"


def _ts(t):
    return {'sec': int(t), 'nsec': int((t % 1) * 1e9)}


def _input_port(*a, **k):
    raise TypeError(INPUT_PORT_ERR)


class FakeWorld:
    """Minimal state: position follows the last goto target; external force set by test."""

    def __init__(self, t0=1.79e9):
        self.t = t0
        self.pos = np.array([0.0, 0.0, 0.21])
        self.f_ext = np.zeros(3)
        self.wo_running = True
        self.rotor_vel = [71.0] * 6
        self.thrust = np.array([0.0, 0.0, 26.7])
        self.gotos = []
        self.af = {'mass': 5.0, 'B': [2 * (5.0 * k) ** 0.5 for k in (10, 100, 100, 50, 50, 50)],
                   'K': [10.0, 100.0, 100.0, 50.0, 50.0, 50.0],
                   'J': [0.05, 0, 0, 0, 0.05, 0, 0, 0, 0.05],
                   'force': {'x': 0, 'y': 0, 'z': 0}, 'torque': {'x': 0, 'y': 0, 'z': 0}}
        self.af_calls = []
        # uavpos servo gains as left by 06a setup() (noc/config/af_on_baseline.json)
        self.servo_gain = {'Kpxy': 5.0, 'Kpz': 25.0, 'Kvxy': 7.0, 'Kvz': 18.0, 'Kixy': 0.0, 'Kiz': 1.0}
        self.gain_calls = []
        self.gain_ignore = False    # test hook: set_servo_gain silently keeps the old gains
        self.gain_raise = None      # test hook: exception raised by set_servo_gain
        # t05b hooks
        self.vel = np.zeros(3)
        self.physics = False
        self.ref = None
        self.dt_cycle = 0.02        # simulated time per reference write (one 50 Hz period)
        self.mass = 2.72
        self.uavpos_connections = []
        self.state_calls = 0
        self.pub_writes = 0
        self.write_raise = None     # test hook: exception raised by a reference write
        self.af_ignore_k = False   # test hook: set_af_parameters silently keeps the old K
        self.af_raise = None       # test hook: exception raised by set_af_parameters
        # t03 hooks (defaults keep the t01/t02 behaviour):
        self.des_valid_after_goto = False   # phynt.desired pos/att valid once a goto was sent
        self.ext_empty_until_goto = False   # phynt.external_wrench raises EMPTY_POSTER before the first goto
        # t05 hooks (impedance mode)
        # maneuver (real behaviour, noc/results/05_preflight_diagnosis.md): desired.pos only while a
        # motion runs; None before the first motion and after each one (ts frozen at the end).
        self.motion_end = None                  # fake time at which the running motion ends
        self.motion_target = None
        self.motion_scale = 0.15                # fake s per nominal s (fake time ~ 3 ms per 20 ms cycle)
        self.set_current_state_calls = 0
        self.wo_zero_calls = []
        self.phynt_enable_calls = []
        self.uavpos_servo_running = True        # test hook: genom_state without the servo activity

    def tick(self):
        if not self.physics:          # once the uavpos law is simulated, time advances there only
            self.t += 0.001
        return self.t

    def publish_tick(self):
        """uavpos publishes uav_input at 1 kHz: every read sees a newer stamp (1 us in physics mode,
        where the simulated time otherwise advances only with reference writes)."""
        if self.physics:
            self.t += 1e-6
            return self.t
        return self.tick()

    # --- t05b: uavpos force law (05a) + rigid-body translation, 1 kHz sub-steps ------------
    def integrate(self, p_r, v_r, a_r, dt_total=None, dt=0.001, g=9.81):
        self.physics = True
        self.ref = (np.asarray(p_r, float), np.asarray(v_r, float), np.asarray(a_r, float))
        g_ = self.servo_gain
        Kp = np.array([g_['Kpxy'], g_['Kpxy'], g_['Kpz']])
        Kv = np.array([g_['Kvxy'], g_['Kvxy'], g_['Kvz']])
        ez = np.array([0.0, 0.0, 1.0])
        for _ in range(int(round((dt_total or self.dt_cycle) / dt))):
            f = self.mass * self.ref[2] + Kp * (self.ref[0] - self.pos) + Kv * (self.ref[1] - self.vel) \
                + self.mass * g * ez
            self.vel = self.vel + (f / self.mass - g * ez) * dt
            self.pos = self.pos + self.vel * dt
            if self.pos[2] < 0.21:
                self.pos[2] = 0.21
                self.vel[2] = max(0.0, self.vel[2])
            self.t += dt
        self.thrust = f


def make_module(world=None, rotor_measure_ok=True):
    w = world or FakeWorld()

    def frame(port):
        assert port == 'robot'
        return {'frame': {'ts': _ts(w.tick()), 'intrinsic': 0,
                          'pos': dict(zip('xyz', w.pos.tolist())),
                          'att': {'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0},
                          'vel': dict(zip(('vx', 'vy', 'vz'), w.vel.tolist())),
                          'avel': {'wx': 0.0, 'wy': 0.0, 'wz': 0.0},
                          'acc': {'ax': 0.0, 'ay': 0.0, 'az': 0.0}, 'aacc': None}}

    def rb_state(key, pos_none=True):
        return {key: {'ts': _ts(w.t), 'intrinsic': 0,
                      'pos': None if pos_none else dict(zip('xyz', w.pos.tolist())), 'att': None,
                      'vel': {'vx': 0, 'vy': 0, 'vz': 0}, 'avel': {'wx': 0, 'wy': 0, 'wz': 0},
                      'acc': {'ax': 0, 'ay': 0, 'az': 0}, 'aacc': None, 'jerk': None, 'snap': None}}

    def phynt_desired():
        if w.des_valid_after_goto and w.gotos:
            r = rb_state('desired', pos_none=False)
            r['desired']['att'] = {'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0}
            return r
        return rb_state('desired')

    def external_wrench():
        if w.ext_empty_until_goto and not w.gotos:
            raise RuntimeError("::genom::mwerr: {'what': 'phynt/external_wrench port: S_posterLib_EMPTY_POSTER'}")
        return wrench('external_wrench', w.wo_running)

    def wrench(key, valid):
        f = dict(zip('xyz', w.f_ext.tolist())) if valid else None
        return {key: {'ts': _ts(w.t) if valid else {'sec': 0, 'nsec': 0}, 'intrinsic': 0,
                      'force': f, 'force_cov': None,
                      'torque': {'x': 0, 'y': 0, 'z': 0} if valid else None, 'torque_cov': None}}

    class Handle:
        """genomix request handle (ack=True): wait(), status, result."""
        def __init__(self, result=None):
            self.status, self.result = 'done', ({} if result is None else result)

        def wait(self, status=None, timeout=None):
            return self

        def __repr__(self):
            return f'<fake request {self.status}>'

    def goto(x, y, z, yaw, dur, ack=False):
        w.gotos.append((x, y, z, yaw, dur, ack))
        target = np.array([x, y, max(z, 0.21)], float)
        start = w.motion_target if w.motion_target is not None else w.pos
        if np.linalg.norm(target - start) > 1e-6:          # zero-length goto: nothing to execute
            # with the t05b/t05 physics (time advances 20 ms per reference write) durations are real
            w.motion_end = w.t + dur * (1.0 if w.physics else w.motion_scale)
            w.motion_target = target
        if not w.physics:                                   # without physics the fake drone jumps there
            w.pos = target
        return Handle() if ack else {}

    def set_current_state(ack=False):
        w.set_current_state_calls += 1
        return Handle() if ack else {}

    def set_af(mass, B, K, J):
        w.af_calls.append(dict(mass=mass, B=list(B), K=list(K), J=list(J)))
        if w.af_raise is not None:
            raise w.af_raise
        w.af.update(mass=float(mass), B=[float(x) for x in B], J=[float(x) for x in J])
        if not w.af_ignore_k:
            w.af['K'] = [float(x) for x in K]
        return {}

    def set_servo_gain(arg):
        w.gain_calls.append(copy.deepcopy(arg))
        if w.gain_raise is not None:
            raise w.gain_raise
        g = arg['gain']
        new = {k: float(g.pop(k)) for k in list(g)}   # real genomix pops struct fields from the caller's dict
        if not w.gain_ignore:
            w.servo_gain = new
        return {}

    def get_servo_parameters():
        return {'servo': {'sat': {'x': 3.0, 'v': 3.0, 'ix': 0.5}, 'gain': copy.deepcopy(w.servo_gain),
                          'emerg': {'descent': 0.1, 'dx': 277.8, 'dv': 277.8}}}

    def _v(d, keys):
        return np.array([float(d[k]) for k in keys])

    def _write(data):
        if w.write_raise is not None:
            raise w.write_raise
        w.integrate(_v(data['pos'], 'xyz'), _v(data['vel'], ('vx', 'vy', 'vz')), _v(data['acc'], ('ax', 'ay', 'az')))

    class Publisher:
        name = 'genomix/uavpos/noc_ref'

        def __call__(self, data):
            # real genomix: port data keyed by the port name; a flat dict fails with
            # "missing value for reference.ts.sec" (seen in logs/noc/t05b_check, 2026-11-25)
            if set(data) != {'reference'} or 'sec' not in data['reference'].get('ts', {}):
                raise TypeError('missing value for reference.ts.sec')
            w.pub_writes += 1
            _write(data['reference'])

    def set_state(**kw):
        w.state_calls += 1
        _write(kw)
        return {}

    def man_desired():
        if w.motion_end is not None and w.t <= w.motion_end:
            x, y, z = w.motion_target
            r = rb_state('desired', pos_none=False)
            r['desired']['pos'] = {'x': float(x), 'y': float(y), 'z': float(z)}
            r['desired']['att'] = {'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0}
            return r
        return rb_state('desired')

    def get_reference():
        conn = [c['remote'] for c in w.uavpos_connections if c.get('local') == 'reference']
        if w.ref is None and conn and conn[-1] == 'maneuver/desired':
            return {'reference': man_desired()['desired']}
        r = w.ref
        pos = None if r is None else dict(zip('xyz', r[0].tolist()))
        return {'reference': {'ts': _ts(w.t), 'intrinsic': 0, 'pos': pos, 'att': None, 'vel': None,
                              'avel': None, 'acc': None, 'aacc': None, 'jerk': None, 'snap': None}}

    phynt = types.SimpleNamespace(
        desired=phynt_desired, reference=_input_port, wrench_measure=_input_port,
        state=_input_port,
        get_reference=lambda: rb_state('reference'),
        external_wrench=external_wrench,
        get_af_parameters=lambda: {'af': copy.deepcopy(w.af)},
        set_af_parameters=set_af,
        get_wo_parameters=lambda: {'wo': {'bias': [0] * 6}},
        get_body_parameters=lambda: {'body': {'mass': 2.72}},
        log_info=lambda: {'miss': 0, 'total': 0},
        set_wo_zero=lambda duration=2.0, ack=False: (w.wo_zero_calls.append((duration, ack)) or Handle()) if ack else w.wo_zero_calls.append((duration, ack)),
        enable=lambda enable: w.phynt_enable_calls.append(copy.deepcopy(enable)) or {})
    rc_attrs = dict(
        connect_port=lambda d: {})
    if rotor_measure_ok:
        rc_attrs['rotor_measure'] = lambda: {'rotor_measure': {'rotor': [
            {'ts': _ts(w.t), 'emerg': False, 'spinning': True, 'starting': False, 'disabled': False,
             'velocity': v, 'throttle': 0, 'consumption': 0, 'energy_level': 0} for v in w.rotor_vel]}}
    connections = []
    m = types.SimpleNamespace(
        world=w, connections=connections,
        pom=types.SimpleNamespace(frame=frame),
        phynt=phynt,
        maneuver=types.SimpleNamespace(desired=man_desired, goto=goto, set_current_state=set_current_state),
        uavatt=types.SimpleNamespace(
            wrench_measure=lambda: wrench('wrench_measure', True),
            connect_port=lambda d: connections.append(('uavatt', copy.deepcopy(d))) or {}),
        uavpos=types.SimpleNamespace(uav_input=lambda: {'uav_input': {
            # uavpos publishes at 1 kHz: every read sees a newer sample
            'ts': _ts(w.publish_tick()), 'intrinsic': 0, 'thrust': dict(zip('xyz', w.thrust.tolist())),
            'att': None, 'avel': None, 'aacc': None}},
            set_servo_gain=set_servo_gain, get_servo_parameters=get_servo_parameters,
            reference=lambda path: Publisher(), set_state=set_state, get_reference=get_reference,
            connect_port=lambda d: w.uavpos_connections.append(copy.deepcopy(d)) or {},
            genom_state=lambda: {'genom_state': {'servo' if w.uavpos_servo_running else 'idle': 'fake'}},
            servo=lambda ack=False: 'ack'),
        rotorcraft=types.SimpleNamespace(**rc_attrs),
        waypoints=[(0.0, (0, 0, 1.0, 0, 5)), (0.1, (1.55, 0, 1.0, 0, 2))],
        BODY_X_CONTACT=1.55,
        setup=lambda: None, start=lambda: None, stop=lambda: None, LOG_DIR=None)
    return m
