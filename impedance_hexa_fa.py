"""
Impedance control of the TiltHex in wall contact — simple single-file version.
Same structure, components and waypoints as 06a model_hexa_fa.py, but with an
impedance controller instead of the admittance filter.

Controller:
  uavpos already computes   f_d = m a_r + Kbar_p (p_r - p) + Kbar_v (v_r - v) + m g z
  i.e. an impedance with desired inertia = real mass. To get a per-axis stiffness K
  and damping K_V with uavpos gains left fixed, every DT this script sends uavpos a
  shaped reference (computed from the measured p, v):
      p_r = p + Kbar_p^-1 K   (p_d - p)
      v_r = v + Kbar_v^-1 K_V (v_d - v)
      a_r = a_d
  => f_d = m a_d + K (p_d - p) + K_V (v_d - v) + m g z
  In steady contact: F = K_x (x_d - x). With K = Kbar the shaping is the identity.

Differences from 06a:
  - uavatt.rotor_measure <- rotorcraft/rotor_measure is connected (without it the WO is inactive)
  - phynt: wrench observer only (af off); its estimate is only logged, not used
  - after the 06a start sequence: phynt AF off and uavpos.reference <- our genomix publisher
  - maneuver.goto / set_wo_zero are called with ack=True so the 50 Hz loop never blocks
    (maneuver.goto without ack blocks for the whole motion and the reference would freeze)
  - when maneuver is idle (maneuver.desired has no position) the last position is held

Data flow:
  maneuver/desired ─► [this script: hold + reference shaping] ─► noc_ref ─► uavpos/reference
  pom/frame/robot  ─► this script, uavpos/state, uavatt/state, phynt/state
  uavpos/uav_input ─► uavatt ─► rotorcraft ─► Gazebo
  rotorcraft/rotor_measure ─► uavatt ─► wrench_measure ─► phynt (WO, logged only)

Usage (inside the container):
  Terminal 1: sh /shared-workspace/sim_noc.sh, press Play
  Terminal 2: python3 -i /shared-workspace/impedance_hexa_fa.py
              >>> simulation()
"""

import genomix
import math
import numpy as np
import os
import time
import shutil

# ############################################
#  PARAMETERS
# ############################################

MASS = 2.72  # base 2.3 + 6 rotors × 0.07 (from mrsim-rotor SDF)
J = [0.0115, 0, 0, 0, 0.0114, 0, 0, 0, 0.0194]
ARMLEN = 0.38998
CF = 9.9016e-4
CT = 1.9e-5

# Wall (set in SDF, must match)
X_WALL = 2.0
L_BAR = 0.6
BODY_X_CONTACT = X_WALL - L_BAR + 0.15     # same contact target as 06a

# uavpos gains (fixed, as in 06a). Kixy must stay 0, otherwise the integrator
# winds up against the wall and the closed loop is no longer an impedance.
UAVPOS_GAIN = {'Kpxy': 5.0, 'Kpz': 25.0, 'Kvxy': 7.0, 'Kvz': 18.0, 'Kixy': 0.0, 'Kiz': 0.0}
KBAR_P = np.array([UAVPOS_GAIN['Kpxy'], UAVPOS_GAIN['Kpxy'], UAVPOS_GAIN['Kpz']])
KBAR_V = np.array([UAVPOS_GAIN['Kvxy'], UAVPOS_GAIN['Kvxy'], UAVPOS_GAIN['Kvz']])

# Desired impedance, per axis (x, y, z). K = KBAR_P, K_V = KBAR_V -> plain uavpos (t05 baseline).
# Example: K_x = 8 N/m with damping ratio 0.7 -> K_V_x = 2 * 0.7 * sqrt(MASS * 8) = 6.53 N s/m
damp_ratio = 0.8
K = np.array([5.0, 5.0, 25.0])      # N/m
K_V = 2*damp_ratio*np.sqrt(MASS*K)
print(f"The K_V is : {K_V}")

DT = 0.02                           # control + logging period (50 Hz)
PUB_NAME = 'noc_ref'

LOG_DIR = '/shared-workspace/logs/noc/impedance_simple'
os.makedirs(LOG_DIR, exist_ok=True)

# ############################################
#  GENOMIX SETUP
# ############################################

g = genomix.connect()
g.rpath(os.environ['HOME'] + '/openrobots/lib/genom/pocolibs/plugins')

optitrack = g.load('optitrack')
rotorcraft = g.load('rotorcraft')
pom = g.load('pom')
uavpos = g.load('uavpos')
uavatt = g.load('uavatt')
maneuver = g.load('maneuver')
phynt = g.load('phynt')

ref_pub = None    # our publisher of type uavpos.reference, created in start()


def setup():
    print("Waiting 5s for Gazebo plugins to load...")
    time.sleep(5)
    print("Connecting components...")

    # optitrack — motion capture from Gazebo
    optitrack.connect({
        'host': 'localhost', 'host_port': '1509', 'mcast': '', 'mcast_port': '0'
    })

    # rotorcraft — motor interface (Gazebo simulates serial port)
    rotorcraft.connect({'serial': '/tmp/pty-hr6', 'baud': 0})
    rotorcraft.set_sensor_rate({'rate': {
        'imu': 1000, 'mag': 0, 'motor': 20, 'battery': 1
    }})
    rotorcraft.set_imu_filter({
        'gfc': [20, 20, 20], 'afc': [5, 5, 5], 'mfc': [20, 20, 20]
    })

    # pom — state estimation
    pom.set_prediction_model('::pom::constant_acceleration')
    pom.set_process_noise({'max_jerk': 100, 'max_dw': 50})
    pom.set_history_length({'history_length': 0.25})
    pom.set_mag_field({'magdir': {
        'x': 23.8e-06, 'y': -0.4e-06, 'z': -39.8e-06
    }})
    pom.connect_port({'local': 'measure/imu', 'remote': 'rotorcraft/imu'})
    pom.add_measurement('imu')
    pom.connect_port({'local': 'measure/mag', 'remote': 'rotorcraft/mag'})
    pom.add_measurement('mag')
    pom.connect_port({
        'local': 'measure/mocap', 'remote': 'optitrack/bodies/HR_6'
    })
    pom.add_measurement('mocap')

    # uavpos — fully-actuated position controller (its reference is connected in start())
    uavpos.set_mass({'mass': MASS})
    uavpos.set_xyradius({'rxy': 5.0})
    uavpos.set_saturation({'sat': {'x': 3.0, 'v': 3.0, 'ix': 0.5}})
    uavpos.set_servo_gain({'gain': UAVPOS_GAIN})
    uavpos.set_emerg({'emerg': {
        'descent': 0.1, 'dx': 50.0, 'dv': 50.0
    }})
    uavpos.connect_port({'local': 'state', 'remote': 'pom/frame/robot'})
    uavpos.connect_port({'local': 'reference', 'remote': 'phynt/desired'})  # as 06a, switched in start()

    # uavatt — fully-actuated attitude controller
    uavatt.set_gtmrp_geom({
        'rotors': 6, 'cx': 0, 'cy': 0, 'cz': 0,
        'armlen': ARMLEN, 'mass': MASS,
        'rx': -21.2, 'ry': -18.7, 'rz': -1, 'cf': CF, 'ct': CT
    })
    uavatt.set_wlimit({'wmin': 16.0, 'wmax': 100.0})
    uavatt.set_servo_gain({'gain': {
        'Kqxy': 4.0, 'Kqz': 3.0,
        'Kwxy': 0.8, 'Kwz': 0.8
    }})
    uavatt.connect_port({'local': 'state', 'remote': 'pom/frame/robot'})
    uavatt.connect_port({'local': 'uav_input', 'remote': 'uavpos/uav_input'})
    # missing in 06a: without it wrench_measure is empty and the WO is inactive
    uavatt.connect_port({'local': 'rotor_measure', 'remote': 'rotorcraft/rotor_measure'})

    # rotorcraft reads from uavatt
    rotorcraft.connect_port({
        'local': 'rotor_input', 'remote': 'uavatt/rotor_input'
    })

    # maneuver — trajectory generator (nominal reference p_d, v_d, a_d)
    maneuver.set_bounds({
        'xmin': -100, 'xmax': 100,
        'ymin': -100, 'ymax': 100,
        'zmin': -100, 'zmax': 100,
        'yawmin': -2*math.pi, 'yawmax': 2*math.pi
    })
    maneuver.set_velocity_limit({'v': 1, 'w': 0.5})
    maneuver.set_acceleration_limit({'a': 0.8, 'dw': 0.5})
    maneuver.set_jerk_limit({'j': 5, 'ddw': 3})
    maneuver.set_snap_limit({'s': 25, 'dddw': 15})
    maneuver.connect_port({'local': 'state', 'remote': 'pom/frame/robot'})

    # phynt — wrench observer only (estimate logged, not used by the controller)
    phynt.set_mass(mass=MASS)
    phynt.set_geom(J=J)
    phynt.set_wo_gains(K=[1.0, 1.0, 1.0, 0.0, 0.0, 0.0])
    phynt.set_wo_fc(fc=[20.0, 20.0, 20.0, 1.0, 1.0, 1.0])
    phynt.connect_port({'local': 'state', 'remote': 'pom/frame/robot'})
    phynt.connect_port({
        'local': 'wrench_measure', 'remote': 'uavatt/wrench_measure'
    })
    phynt.connect_port({
        'local': 'reference', 'remote': 'maneuver/desired'
    })

    print("All components connected.")


def start():
    global ref_pub
    pom.log_state('/tmp/pom.log')
    pom.log_measurements('/tmp/pom-measurements.log')
    optitrack.set_logfile('/tmp/opti.log')
    rotorcraft.log('/tmp/rotorcraft.log')
    uavpos.log('/tmp/uavpos.log')
    uavatt.log('/tmp/uavatt.log')
    maneuver.log('/tmp/maneuver.log')

    rotorcraft.start()
    rotorcraft.servo(ack=True)

    uavpos.set_current_position()
    maneuver.set_current_state()

    # start exactly as 06a (phynt/desired gives uavpos a valid reference while on the ground) ...
    phynt.enable(enable={'wo': True, 'af': True})
    phynt.set_current_position()
    phynt.servo(ack=True)

    uavatt.servo(ack=True)
    uavpos.servo(ack=True)

    # ... then switch to impedance: AF off (WO stays on), open our publisher, write the
    # current pose (the port must hold valid data before uavpos reads it), point uavpos at it
    phynt.enable(enable={'wo': True, 'af': False})
    ref_pub = uavpos.reference(PUB_NAME)
    p, v = read_state()[0], np.zeros(3)
    write_reference(p, v, np.zeros(3))
    uavpos.connect_port({'local': 'reference', 'remote': ref_pub.name})
    print(f"Started: rotors armed, uavpos.reference <- {ref_pub.name}, WO on, AF off.")


def stop():
    rotorcraft.stop()
    uavpos.stop()
    uavatt.stop()
    phynt.stop()

    rotorcraft.log_stop()
    uavpos.log_stop()
    uavatt.log_stop()
    maneuver.log_stop()
    pom.log_stop()
    optitrack.unset_logfile()

    for f in ['rotorcraft.log', 'pom.log', 'pom-measurements.log',
              'uavpos.log', 'uavatt.log', 'maneuver.log', 'opti.log']:
        src = '/tmp/' + f
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(LOG_DIR, f))
    print(f"Logs saved to: {LOG_DIR}")


# ############################################
#  READ / WRITE
# ############################################

def read_state():
    """Current state from pom: pos, att (qw qx qy qz), vel, avel."""
    s = pom.frame('robot')['frame']
    pos = np.array([s['pos']['x'], s['pos']['y'], s['pos']['z']])
    att = np.array([s['att']['qw'], s['att']['qx'], s['att']['qy'], s['att']['qz']])
    vel = np.array([s['vel']['vx'], s['vel']['vy'], s['vel']['vz']])
    avel = np.array([s['avel']['wx'], s['avel']['wy'], s['avel']['wz']])
    return pos, att, vel, avel


def read_external_wrench():
    """WO estimate from the phynt external_wrench port (phynt.log is not written with af off)."""
    try:
        ew = phynt.external_wrench()['external_wrench']
        return np.array([ew['force']['x'], ew['force']['y'], ew['force']['z']])
    except Exception:
        return np.full(3, np.nan)


class NominalHold:
    """Nominal reference from maneuver.desired. When maneuver is idle the port has no
    position: hold the last one with v_d = a_d = 0."""

    def __init__(self, p_hold):
        self.p_d = np.array(p_hold, float)

    def update(self):
        try:
            d = maneuver.desired()['desired']
            pos, vel, acc = d.get('pos'), d.get('vel'), d.get('acc')
        except Exception:
            pos = vel = acc = None
        if pos:
            self.p_d = np.array([pos['x'], pos['y'], pos['z']], float)
            v_d = np.array([vel['vx'], vel['vy'], vel['vz']], float) if vel else np.zeros(3)
            a_d = np.array([acc['ax'], acc['ay'], acc['az']], float) if acc else np.zeros(3)
            return self.p_d.copy(), np.nan_to_num(v_d), np.nan_to_num(a_d)
        return self.p_d.copy(), np.zeros(3), np.zeros(3)


def shaped_reference(p, v, p_d, v_d, a_d):
    """Per-axis impedance (K, K_V) through uavpos with fixed gains (KBAR_P, KBAR_V)."""
    p_r = p + K / KBAR_P * (p_d - p)
    v_r = v + K_V / KBAR_V * (v_d - v)
    return p_r, v_r, a_d


def write_reference(p_r, v_r, a_r):
    """Write one or_rigid_body::state sample to our publisher (keyed by the port name)."""
    t = time.time()
    z = {'x': 0.0, 'y': 0.0, 'z': 0.0}
    ref_pub({'reference': {
        'ts': {'sec': int(t), 'nsec': int((t % 1.0) * 1e9)}, 'intrinsic': False,
        'pos': {'x': p_r[0], 'y': p_r[1], 'z': p_r[2]},
        'att': {'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0},
        'vel': {'vx': v_r[0], 'vy': v_r[1], 'vz': v_r[2]},
        'avel': {'wx': 0.0, 'wy': 0.0, 'wz': 0.0},
        'acc': {'ax': a_r[0], 'ay': a_r[1], 'az': a_r[2]},
        'aacc': {'awx': 0.0, 'awy': 0.0, 'awz': 0.0},
        'jerk': {'jx': 0.0, 'jy': 0.0, 'jz': 0.0},
        'snap': {'sx': 0.0, 'sy': 0.0, 'sz': 0.0},
    }})


# ############################################
#  WAYPOINT SEQUENCE — square pattern on wall (same as 06a)
# ############################################

waypoints = [
    (2.0,   (0, 0, 1.0, 0, 5)),                  # hover
    (10.0,  (1.2, 0, 1.0, 0, 4)),                # approach
    (22.0,  (BODY_X_CONTACT, 0, 1.0, 0, 2)),     # contact bottom-left
    (30.0,  (BODY_X_CONTACT, 1, 1.0, 0, 5)),     # bottom-right
    (38.0,  (BODY_X_CONTACT, 1, 2.0, 0, 5)),     # top-right
    (46.0,  (BODY_X_CONTACT, 0, 2.0, 0, 5)),     # top-left
    (54.0,  (BODY_X_CONTACT, 0, 1.0, 0, 5)),     # close square
    (62.0,  (1.0, 0, 1.0, 0, 4)),                # retract
    (69.0,  (0, 0, 0, 0, 5)),                    # land
]
T_WO_ZERO = 8.0     # zero the WO in hover, before the approach (06a: 20 s, while moving)


def simulation():
    print("=== Impedance control — Gazebo simulation ===")
    print(f"K = {K} N/m, K_V = {K_V} N s/m, uavpos gains {UAVPOS_GAIN}")
    setup()
    start()

    tf = 80.0
    N = int(tf / DT)
    log = {k: np.full((N, 3), np.nan) for k in ('pos', 'vel', 'p_d', 'v_d', 'p_r', 'f_ext')}
    log['att'] = np.full((N, 4), np.nan)
    log['t'] = np.zeros(N)

    nominal = NominalHold(read_state()[0])
    wo_zeroed = False
    wp_idx = 0
    t0 = time.time()

    for i in range(N):
        ts = i * DT

        # waypoint trigger (non-blocking)
        if wp_idx < len(waypoints) and ts >= waypoints[wp_idx][0]:
            args = waypoints[wp_idx][1]
            print(f"[t={ts:.1f}s] maneuver.goto{args}")
            maneuver.goto(*args, ack=True)
            wp_idx += 1

        # WO zero in hover (non-blocking)
        if not wo_zeroed and ts >= T_WO_ZERO:
            print(f"[t={ts:.1f}s] zeroing WO...")
            phynt.set_wo_zero(duration=2.0, ack=True)
            wo_zeroed = True

        # impedance control step
        pos, att, vel, _ = read_state()
        p_d, v_d, a_d = nominal.update()
        p_r, v_r, a_r = shaped_reference(pos, vel, p_d, v_d, a_d)
        write_reference(p_r, v_r, a_r)

        # log
        f_ext = read_external_wrench()
        log['t'][i] = ts
        log['pos'][i], log['att'][i], log['vel'][i] = pos, att, vel
        log['p_d'][i], log['v_d'][i], log['p_r'][i], log['f_ext'][i] = p_d, v_d, p_r, f_ext

        if i % 50 == 0:
            print(f"t: {ts:5.1f}  pos: [{pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f}]  "
                  f"p_d: [{p_d[0]:.2f}, {p_d[1]:.2f}, {p_d[2]:.2f}]  "
                  f"K_x(x_d-x): {K[0] * (p_d[0] - pos[0]):.2f} N  WO f_x: {f_ext[0]:.2f}")

        # real-time pacing
        elapsed = time.time() - t0
        target = (i + 1) * DT
        if target > elapsed:
            time.sleep(target - elapsed)

    print("Stopping...")
    stop()

    np.savez(os.path.join(LOG_DIR, 'simulation_data.npz'), K=K, K_V=K_V, **log)
    print(f"Data saved: {LOG_DIR}/simulation_data.npz")
    print("=== Simulation complete ===")


# To run:
#   python3 -i impedance_hexa_fa.py
#   >>> simulation()
