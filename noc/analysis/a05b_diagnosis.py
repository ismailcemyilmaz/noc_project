"""
a05b_diagnosis — where does the constant factor in the t05b step responses come from?

t05b (noc/results/05b_ref_shaping.md) measured omega_n / sqrt(K_y/m) ~ 0.67 and zeta ~ 0.33
instead of 0.5, while omega_n(K_y=10) / omega_n(K_y=5) ~ sqrt(2). No flight: everything is
computed from the existing logs in logs/noc/t05b_ref_shaping/. No parameter of a plant model
is fitted to the step responses; the sections only check whether each link of the chain
produces the intended equation.

  1. force law: uavpos lateral force command vs the shaping target K_y(y_d - y) + K_vy(v_d - v),
     sample by sample, slope c (through the origin) and R^2 per K_y. Three data sets:
     uavpos.log (1 kHz, uavpos' own state), npz uav_input as recorded (50 Hz) and npz uav_input
     rotated body->world with the pom attitude (50 Hz). Also: frame of uav_input, and the
     fixed-gain uavpos law on its own log.
  2. gains: commanded vs read back (meta.json), when; the law the running servo applied.
  3. mass and plant: params.MASS vs SDF; hover thrust -> effective mass; cf; thrust axes
     SDF vs compute_G; mrsim vibration parameters; momentum balance m*dv vs impulse;
     simulation time scale (gyro rate vs d(angle)/dt of the optitrack pose on the wall clock).
  4. loop period: the 48 intervals > 30 ms split into pom read / write / monitoring reads / sleep.
  5. x drift: null distribution of the pre-registered x statistic from random 5 s window pairs
     without a K_y change (seed fixed), percentile of the observed 1.75 cm.

Clocks: every log uses the host/container wall clock (shared kernel clock).

Usage: .venv/bin/python -m noc.analysis.a05b_diagnosis [log_dir]
Writes noc/results/05b_diagnosis/{metrics.json, steps_rtf.png}
"""

import json
import math
import os
import re
import sys
from collections import Counter

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from noc.analysis.logs import read_log
from noc.analysis.baseline_06a import sha256, rpy_to_R
from noc.common import params as P
from noc.tests import t05b_ref_shaping_probe as T

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
LOG_DIR = os.path.join(REPO, 'logs', 'noc', 't05b_ref_shaping')
OUT_DIR = os.path.join(REPO, 'noc', 'results', '05b_diagnosis')
# model loaded by noc/experiments/sim_noc.sh (noc-wall-world -> model://noc-tilthex); the flight logs do not
# record the world, the launcher in use since t04 is sim_noc.sh. mrsim-tilthex (06a) differs only by the
# ee link (0.01 kg, fixed joint with F/T sensor): rotor poses, cf and vibration terms are identical.
SDF = os.path.join(REPO, 'gazebo', 'models', 'noc-tilthex', 'model.sdf')
SDF_06A = os.path.join(REPO, 'gazebo', 'models', 'mrsim-tilthex', 'model.sdf')
SEED = 0
N_PAIRS = 1000
X_WIN = 5.0
RATE_HALF = 0.05          # s, half width of the central difference / moving integral (0.1 s)
MOM_T = 0.5               # s, momentum-balance window
EDGE = 0.05               # s, skip right after a write event
LOGS = ('uavpos', 'uavatt', 'rotorcraft', 'opti', 'pom')


# ---------------------------------------------------------------- small helpers
def slope0(f, g):
    """Least squares f ~ c g through the origin; R^2 against the mean of f."""
    f, g = np.asarray(f, float), np.asarray(g, float)
    ok = np.isfinite(f) & np.isfinite(g)
    f, g = f[ok], g[ok]
    c = float(np.sum(f * g) / np.sum(g * g))
    ss = np.sum((f - f.mean()) ** 2)
    return dict(c=c, r2=float(1 - np.sum((f - c * g) ** 2) / ss) if ss > 0 else math.nan, n=int(f.size))


def slope_bias(f, g, T_):
    """f ~ c g + b T_ (constant disturbance force b over windows of length T_)."""
    A = np.c_[g, np.full_like(g, T_)]
    (c, b), *_ = np.linalg.lstsq(A, f, rcond=None)
    ss = np.sum((f - f.mean()) ** 2)
    return dict(c=float(c), bias_N=float(b), r2=float(1 - np.sum((f - A @ [c, b]) ** 2) / ss), n=int(f.size))


def cumint(t, x):
    return np.concatenate([[0.0], np.cumsum(np.diff(t) * 0.5 * (x[1:] + x[:-1]))])


def quat_to_R(q):
    w, x, y, z = np.asarray(q, float).T
    R = np.empty((len(w), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z); R[:, 0, 1] = 2 * (x * y - w * z); R[:, 0, 2] = 2 * (x * z + w * y)
    R[:, 1, 0] = 2 * (x * y + w * z); R[:, 1, 1] = 1 - 2 * (x * x + z * z); R[:, 1, 2] = 2 * (y * z - w * x)
    R[:, 2, 0] = 2 * (x * z - w * y); R[:, 2, 1] = 2 * (y * z + w * x); R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def held(t_src, x_src, t):
    """Zero-order hold of x_src (valid where t_src finite) evaluated at t."""
    ok = np.isfinite(t_src)
    i = np.searchsorted(t_src[ok], t, side='right') - 1
    return np.asarray(x_src)[ok][np.clip(i, 0, None)]


def rate_from_angle(t_o, ang, t, h=RATE_HALF):
    a = np.unwrap(ang)
    return (np.interp(t + h, t_o, a) - np.interp(t - h, t_o, a)) / (2 * h)


def rate_from_gyro(t_g, w, t, h=RATE_HALF):
    ok = np.isfinite(w)
    c = cumint(t_g[ok], w[ok])
    return (np.interp(t + h, t_g[ok], c) - np.interp(t - h, t_g[ok], c)) / (2 * h)


def time_scale(t_g, gyro, t_o, angles, t0, t1, h=RATE_HALF):
    """Slope of d(angle)/dt (pose on the wall clock) against the gyro rate. 1 if the simulated
    body evolves at wall-clock speed; < 1 if the simulation runs slower than real time."""
    grid = np.arange(t0 + 2 * h, t1 - 2 * h, 0.01)
    gs = np.concatenate([rate_from_gyro(t_g, w, grid, h) for w in gyro])
    da = np.concatenate([rate_from_angle(t_o, a, grid, h) for a in angles])
    return slope0(da, gs)


def momentum(t_f, F, t_p, pos, a, b, mass, T_=MOM_T, h=RATE_HALF, step=0.05):
    """m (v(t+T) - v(t)) against the impulse of F over [t, t+T], v from the pose on the wall clock."""
    cum = cumint(t_f, F)
    ta = np.arange(a, b - T_, step)
    v = lambda tt: (np.interp(tt + h, t_p, pos) - np.interp(tt - h, t_p, pos)) / (2 * h)
    dv = mass * (v(ta + T_) - v(ta))
    I = np.interp(ta + T_, t_f, cum) - np.interp(ta, t_f, cum)
    return slope_bias(dv, I, T_)


# ---------------------------------------------------------------- load
def load(log_dir):
    d = dict(np.load(os.path.join(log_dir, T.NPZ_NAME)))
    with open(os.path.join(log_dir, 'events.json')) as f:
        events = json.load(f)
    with open(os.path.join(log_dir, 'meta.json')) as f:
        meta = json.load(f)
    logs = {n: read_log(os.path.join(log_dir, n + '.log'), text_cols=('name',) if n == 'opti' else ())
            for n in LOGS}
    return d, events, meta, logs


def event_times(events):
    E = {e['name']: e for e in events}
    t = lambda n: E[n].get('t_write_wall', E[n].get('wall_start'))
    steps = [(e['name'], e['t_write_wall'], e['K_y'], e['y_before'], e['y_new'])
             for e in events if e['name'].startswith('y_step')]
    kch = [(e['t_write_wall'], e['K_y']) for e in events if e['name'].startswith('K_y change')]
    sw = [e for e in events if e['name'].startswith('switch to shaping')][0]['wall_start']
    return dict(switch=sw, steps=steps, k_changes=kch, takeoff=t('maneuver.goto(ack) takeoff'))


def k_segments(et, d):
    """Wall-time spans with constant K_y after the first y step: K_y -> (a, b)."""
    s, k = et['steps'], et['k_changes']
    return {5.0: (s[0][1], k[0][0]), 10.0: (k[0][0], k[1][0])}


# ---------------------------------------------------------------- 1. force law
def force_law(d, u, et, mass):
    out = dict(per_K={})
    for K, (a, b) in k_segments(et, d).items():
        # a) uavpos.log, 1 kHz, uavpos' own state y = yd + e_y (e = p - p_r, 05a)
        m = (u['ts'] >= a + EDGE) & (u['ts'] < b)
        t = u['ts'][m]
        y, v = u['yd'][m] + u['e_y'][m], u['vyd'][m] + u['e_vy'][m]
        pd = held(d['t_write_wall'], d['p_d'][:, 1], t)
        Ky, Kvy = held(d['t_write_wall'], d['K'][:, 1], t), held(d['t_write_wall'], d['K_v'][:, 1], t)
        target = Ky * (pd - y) + Kvy * (0.0 - v)
        A = np.c_[pd - y, -v]
        (ka, kb), *_ = np.linalg.lstsq(A, u['fy'][m], rcond=None)
        log1k = dict(slope0(u['fy'][m], target), K_y=float(Ky[0]), K_vy=float(Kvy[0]),
                     check_two_term=dict(K_y=float(ka), K_vy=float(kb)))
        # b), c) npz, 50 Hz: pom p, v of the cycle (the values the shaping used)
        mm = (d['t_wall'] >= a + EDGE) & (d['t_wall'] < b) & (d['phase'] == 1)
        tgt50 = d['K'][mm, 1] * (d['p_d'][mm, 1] - d['pom.pos'][mm, 1]) + d['K_v'][mm, 1] * (0.0 - d['pom.vel'][mm, 1])
        Tin = d['uav_input.thrust'][mm]
        Tw = np.einsum('nij,nj->ni', quat_to_R(d['pom.att'][mm]), Tin)
        out['per_K'][str(K)] = dict(
            window_wall=[a, b],
            uavpos_log_1kHz=log1k,
            uav_input_as_recorded_50Hz=slope0(Tin[:, 1], tgt50),
            uav_input_rotated_by_pom_att_50Hz=slope0(Tw[:, 1], tgt50))
    # fixed-gain uavpos law on its own log over the shaping phase (05a form)
    g = dict(Kpxy=5.0, Kvxy=7.0, Kpz=25.0, Kvz=18.0)
    m = (u['ts'] >= et['switch'] + 0.1) & (u['ts'] < et['k_changes'][-1][0] + 5.0)
    res = {}
    for c in 'xy':
        pred = mass * u[f'a{c}d'][m] - g['Kpxy'] * u[f'e_{c}'][m] - g['Kvxy'] * u[f'e_v{c}'][m]
        res[c] = float(np.sqrt(np.mean((u[f'f{c}'][m] - pred) ** 2)))
    pred = mass * u['azd'][m] - g['Kpz'] * u['e_z'][m] - g['Kvz'] * u['e_vz'][m] + mass * P.G_ACC
    res['z'] = float(np.sqrt(np.nanmean((u['fz'][m] - pred) ** 2)))
    out['uavpos_fixed_gain_law_residual_rms_N'] = res
    # reference arrival: uavpos yd vs the p_r written (zero-order hold at the write time)
    pr = held(d['t_write_wall'], d['p_r'][:, 1], u['ts'][m])
    dy = u['yd'][m] - pr
    out['reference_arrival'] = dict(frac_rows_yd_equal_written=float(np.mean(np.abs(dy) < 1e-9)),
                                    rms_yd_minus_written_m=float(np.sqrt(np.mean(dy ** 2))))
    return out


def thrust_frame(d, u, logs, et):
    """Which frame is uav_input / uavpos f in? Compare with the rotor force from measured
    speeds (compute_G, SDF-consistent) in body and in world (optitrack attitude)."""
    r, o, at = logs['rotorcraft'], logs['opti'], logs['uavatt']
    a, b = et['steps'][0][1], et['k_changes'][-1][0]
    m = (r['ts'] >= a) & (r['ts'] < b)
    W = np.c_[[r[f'meas_v{i}'][m] for i in range(P.N_ROTORS)]].T
    Fb = (P.compute_G()[:3] @ (W * np.abs(W)).T).T
    t = r['ts'][m]
    R = rpy_to_R(*(np.interp(t, o['ts'], o[k]) for k in ('roll', 'pitch', 'yaw')))
    Fw = np.einsum('nij,nj->ni', R, Fb)
    ok = np.all(np.isfinite(Fb), 1)
    f_pos = np.interp(t, u['ts'], u['fy'])
    f_att = np.interp(t, at['ts'], at['fy'])
    return dict(
        rotor_world_y_vs_uavpos_fy=slope0(Fw[ok, 1], f_pos[ok]),
        rotor_body_y_vs_uavpos_fy=slope0(Fb[ok, 1], f_pos[ok]),
        rotor_body_y_vs_uavatt_fy=slope0(Fb[ok, 1], f_att[ok]),
        rotor_world_y_vs_uavatt_fy=slope0(Fw[ok, 1], f_att[ok])), (t[ok], Fw[ok], Fb[ok])


# ---------------------------------------------------------------- 2. gains
def gains(meta, events, u, et):
    E = {e['name']: e for e in events}
    g = meta['gains']
    out = dict(before=g['before'], commanded=g['commanded'], read_back=g['read_back'],
               read_back_equals_commanded=all(math.isclose(g['read_back'][k], g['commanded'][k])
                                              for k in g['commanded']),
               when=dict(after_setup_end_wall=E['setup']['wall_end'], before_start_wall=E['start']['wall_start'],
                         bracket_ms=1e3 * (E['start']['wall_start'] - E['setup']['wall_end'])),
               read_during_flight=None,
               note='t05b calls get_servo_parameters only once, right after set_servo_gain and before '
                    '06a start(); there is no read during the flight. 06a start() does not call set_servo_gain.')
    # free per-segment least squares of the uavpos log, 05a form, as the applied-gain evidence
    segs = {'K_y=5': (et['steps'][0][1], et['k_changes'][0][0]), 'K_y=10': (et['k_changes'][0][0], et['k_changes'][1][0])}
    fits = {}
    for name, (a, b) in segs.items():
        m = (u['ts'] >= a + 0.5) & (u['ts'] < b - 0.01)
        row = {}
        for c in 'xyz':
            cols = [u[f'e_{c}'][m], u[f'e_v{c}'][m]]
            ad = u[f'a{c}d'][m]
            has_ad = bool(np.any(ad != 0))      # a_r = a_d = 0 while shaping in hover
            if has_ad:
                cols.append(ad)
            if c == 'z':
                cols.append(np.ones(m.sum()))
            co, *_ = np.linalg.lstsq(np.c_[tuple(cols)], u[f'f{c}'][m], rcond=None)
            row[c] = dict(Kp=float(-co[0]), Kv=float(-co[1]),
                          mass=float(co[2]) if has_ad else None, a_d_all_zero=not has_ad)
            if c == 'z':
                row[c]['const_N'] = float(co[-1])
                row[c]['const_over_g_kg'] = float(co[-1] / P.G_ACC)
            row[c]['resid_rms_N'] = float(np.sqrt(np.mean((np.c_[tuple(cols)] @ co - u[f'f{c}'][m]) ** 2)))
        fits[name] = row
    out['applied_law_from_uavpos_log'] = fits
    return out


# ---------------------------------------------------------------- 3. mass, plant, time scale
def sdf_facts(path=SDF):
    txt = open(path).read()
    masses = [float(x) for x in re.findall(r'<mass>\s*([0-9.eE+-]+)\s*</mass>', txt)]
    cf = float(re.search(r'<cf>\s*([0-9.eE+-]+)\s*</cf>', txt).group(1))
    vib = {k: float(re.search(fr'<{k}>\s*([0-9.eE+-]+)\s*</{k}>', txt).group(1)) for k in ('vfxy', 'vfz', 'vtxy', 'vtz')}
    poses = re.findall(r'<name>rotor-(\d)</name>\s*<pose>([^<]+)</pose>', txt)
    dirs = []
    for _, p in sorted(poses):
        x, y, z, r, pi, ya = map(float, p.split())
        dirs.append(-rpy_to_R(np.array([r]), np.array([pi]), np.array([ya]))[0][:, 2])  # joint axis 0 0 -1
    return dict(masses_in_model_sdf=masses, cf=cf, vibration=vib, thrust_dirs=np.array(dirs))


def mass_plant(d, logs, et, frame_data):
    sd = sdf_facts()
    G = P.compute_G()
    gdirs = (G[:3] / P.CF).T
    r, o, u = logs['rotorcraft'], logs['opti'], logs['uavpos']
    t_r, Fw, _ = frame_data
    hover = [(tc - X_WIN, tc) for tc, _ in et['k_changes']]
    mh = np.zeros_like(t_r, bool)
    mu = np.zeros_like(u['ts'], bool)
    for a, b in hover:
        mh |= (t_r >= a) & (t_r < b)
        mu |= (u['ts'] >= a) & (u['ts'] < b)
    m_sdf_total = sum(sd['masses_in_model_sdf']) + P.N_ROTORS * P.MASS_ROTOR
    sd06 = sdf_facts(SDF_06A)
    rot = np.nanmean(np.c_[[r[f'meas_v{i}'][(r['ts'] >= hover[0][0]) & (r['ts'] < hover[-1][1])] for i in range(6)]])
    return dict(
        params_MASS=P.MASS,
        sdf_model_masses=sd['masses_in_model_sdf'], sdf_rotor_mass_each=P.MASS_ROTOR,
        sdf_total=m_sdf_total,
        sdf_06a_mrsim_tilthex_total=sum(sd06['masses_in_model_sdf']) + P.N_ROTORS * P.MASS_ROTOR,
        sdf_06a_same_rotor_axes=bool(np.allclose(sd06['thrust_dirs'], sd['thrust_dirs'])),
        omega_n_factor_sqrt_params_over_sdf=math.sqrt(P.MASS / m_sdf_total),
        hover_windows_wall=hover,
        m_eff_from_rotor_speeds_kg=float(np.mean(Fw[mh, 2]) / P.G_ACC),
        m_eff_from_uavpos_fz_kg=float(np.mean(u['fz'][mu]) / P.G_ACC),
        mean_e_z_hover_m=float(np.mean(u['e_z'][mu])),
        cf=dict(sdf=sd['cf'], params_CF=P.CF, model_06a_CF=9.9016e-4, compute_G_default=P.CF,
                equal=bool(sd['cf'] == P.CF)),
        thrust_axis_max_dev_sdf_vs_compute_G=float(np.max(np.abs(sd['thrust_dirs'] - gdirs))),
        thrust_axis_tilt_deg=float(np.degrees(np.arccos(np.mean(gdirs[:, 2])))),
        vibration=dict(sdf=sd['vibration'], rotor_speed_hover_Hz=float(rot),
                       radial_freq_Hz=float(rot), axial_freq_Hz=float(rot / 2),
                       doc='mrsim-gazebo README: vfxy/vfz/vtxy/vtz = amplitude of propeller-induced structure '
                           'vibrations relative to cf (force) / ct (torque), dimensionless (0.5 = 50 %); radial '
                           'sinusoid with the propeller period, axial one with doubled period, on each rotor joint. '
                           'Not a friction or drag term.'))


def time_scale_all(logs, et):
    r, o = logs['rotorcraft'], logs['opti']
    t0, t1 = et['switch'], et['k_changes'][-1][0] + 5.0
    m = (r['ts'] >= t0) & (r['ts'] < t1)
    tg = r['ts'][m]
    gy = [r['imu_wx'][m], r['imu_wy'][m], r['imu_wz'][m]]
    an = [o['roll'], o['pitch'], o['yaw']]
    out = dict(pooled=time_scale(tg, gy, o['ts'], an, t0, t1),
               per_axis={k: time_scale(tg, [g], o['ts'], [a], t0, t1) for k, g, a in zip('xyz', gy, an)})
    # yaw over long windows (filter / lag independent)
    ok = np.isfinite(gy[2])
    cw = cumint(tg[ok], gy[2][ok])
    au = np.unwrap(o['yaw'])
    lw = {}
    for T_ in (0.5, 2.0, 5.0):
        ta = np.arange(tg[0] + 0.1, tg[-1] - T_ - 0.1, 0.05)
        I = np.interp(ta + T_, tg[ok], cw) - np.interp(ta, tg[ok], cw)
        dA = np.interp(ta + T_, o['ts'], au) - np.interp(ta, o['ts'], au)
        lw[str(T_)] = slope_bias(dA, I, T_)
    out['yaw_long_windows'] = lw
    win = []
    for s in np.arange(t0, t1 - 5.0, 5.0):
        win.append(dict(t_rel_switch=float(s - t0), **time_scale(tg, gy, o['ts'], an, s, s + 5.0)))
    out['windows_5s'] = win
    rr = r['imu_rate'][m]
    out['imu_rate_reported_Hz'] = dict(median=float(np.nanmedian(rr)), p5=float(np.nanpercentile(rr, 5)))
    out['opti_rows_per_wall_s'] = float(np.sum((o['ts'] >= t0) & (o['ts'] < t1)) / (t1 - t0))
    return out


def momentum_all(logs, et, frame_data, mass):
    u, o = logs['uavpos'], logs['opti']
    t_r, Fw, _ = frame_data
    out = {}
    for name, ts_, K, *_ in et['steps']:
        a, b = ts_, ts_ + T.FIT_WIN
        out[name] = dict(rotor_force=momentum(t_r, Fw[:, 1], o['ts'], o['y'], a, b, mass),
                         uavpos_command=momentum(u['ts'], u['fy'], o['ts'], o['y'], a, b, mass))
    # z, takeoff after lift-off (contact-free part of the maneuver goto)
    tk = et['takeoff']
    z_air = o['ts'][(o['ts'] > tk) & (o['z'] > o['z'][o['ts'] > tk][0] + 0.02)][0]
    m_ = (u['ts'] >= tk) & (u['ts'] < tk + 8)
    out['z_takeoff_airborne'] = dict(
        from_wall=float(z_air), to_wall=float(tk + 7.0),
        uavpos_command=momentum(u['ts'][m_], u['fz'][m_] - mass * P.G_ACC, o['ts'], o['z'], z_air + 0.2, tk + 7.0, mass))
    return out


def predictions(meta, rtf):
    """omega_n ratio and zeta implied by a time scale s (sim time / wall time), controller on the wall
    clock: stiffness unchanged in sim time, velocity feedback scaled by s -> zeta_sim = s zeta;
    on the wall clock omega_n,wall = s omega_n,sim. Equivalent wall-clock force scale c = s^2."""
    s = rtf
    zeta_y = meta['criteria']['shaping']['zeta_y']
    rows = []
    for st in meta['evaluation']['steps']:
        rows.append(dict(t_nominal=st['t_nominal'], K_y=st['K_y'], ratio_fit=st['ratio'], ratio_pred=s,
                         zeta_fit=st['zeta'], zeta_pred=s * zeta_y))
    return dict(time_scale=s, c_equiv_pred=s * s, zeta_pred=s * zeta_y, steps=rows)


# ---------------------------------------------------------------- 4. loop
def loop(d):
    idx = np.where(d['phase'] == 1)[0]
    tm, tr, tw, twl = d['t_mono'], d['t_read_wall'], d['t_write_wall'], d['t_wall']
    pom, wr = d['read_pom_s'], d['write_s']
    mon = twl - (tw + np.nan_to_num(wr))
    pre = tw - tr - pom
    sleep = np.r_[tr[1:] - twl[:-1], np.nan]
    dtm = np.diff(tm[idx]) * 1e3
    long_ = np.where(dtm > 30.0)[0]
    meds = np.nanmedian(np.c_[pom, wr, mon][idx], 0) * 1e3
    rows, cls = [], []
    for j in long_:
        k, k1 = idx[j], idx[j + 1]
        comp = np.array([pom[k1], wr[k1], mon[k1]]) * 1e3
        cls.append(['pom_read', 'write', 'monitoring_reads'][int(np.argmax(comp - meds))])
        rows.append(dict(interval_ms=float(dtm[j]), sleep_before_ms=float(sleep[k] * 1e3),
                         pom_ms=float(comp[0]), write_ms=float(comp[1]), monitoring_ms=float(comp[2]),
                         shaping_ms=float(pre[k1] * 1e3), late_ms=float(d['late_s'][k1] * 1e3)))

    def st(x):
        x = np.asarray(x, float)
        return dict(mean=float(np.mean(x)), p95=float(np.percentile(x, 95)), max=float(np.max(x)),
                    n_over_25=int(np.sum(x > 25)), n_over_30=int(np.sum(x > 30)))
    return dict(
        note='t_mono is recorded at the END of each cycle (after the monitoring reads), so the pre-registered '
             '"cycle-start interval" = sleep_k + work_{k+1}; the true cycle start is t_read_wall.',
        intervals_ms={'t_mono (cycle end, gated)': st(dtm), 't_read_wall (cycle start)': st(np.diff(tr[idx]) * 1e3),
                      't_write_wall (write instant)': st(np.diff(tw[idx]) * 1e3)},
        component_median_ms=dict(pom_read=float(meds[0]), write=float(meds[1]), monitoring_reads=float(meds[2]),
                                 shaping=float(np.nanmedian(pre[idx]) * 1e3), sleep=float(np.nanmedian(sleep[idx]) * 1e3)),
        component_p95_ms=dict(pom_read=float(np.nanpercentile(pom[idx], 95) * 1e3),
                              write=float(np.nanpercentile(wr[idx], 95) * 1e3),
                              monitoring_reads=float(np.nanpercentile(mon[idx], 95) * 1e3)),
        late_max_ms=float(np.max(d['late_s'][idx]) * 1e3),
        n_long=int(len(long_)), dominant_excess=dict(Counter(cls)),
        long_intervals=sorted(rows, key=lambda r: -r['interval_ms']))


# ---------------------------------------------------------------- 5. x drift null distribution
def x_shift(t, x, tc, w=X_WIN):
    a = (t >= tc - w) & (t < tc)
    b = (t >= tc) & (t < tc + w)
    return float(np.mean(x[b]) - np.mean(x[a]))


def x_null(d, et, observed, seed=SEED, n=N_PAIRS, w=X_WIN):
    """Adjacent [tc-w, tc) / [tc, tc+w) pairs, tc uniform over all positions where the whole 2w span
    lies in one constant-K_y span of the shaping phase (span lengths as weights)."""
    t, x = d['pom.ts'], d['pom.pos'][:, 0]
    k = et['k_changes']
    spans = [(et['switch'], k[0][0]), (k[0][0], k[1][0]), (k[1][0], k[1][0] + w)]
    allowed = [(a + w, b - w) for a, b in spans if b - a > 2 * w]
    lens = np.array([b - a for a, b in allowed])
    rng = np.random.default_rng(seed)
    tcs, sh = [], []
    for _ in range(n):
        i = rng.choice(len(allowed), p=lens / lens.sum())
        tc = float(rng.uniform(*allowed[i]))
        tcs.append(tc)
        sh.append(x_shift(t, x, tc, w))
    a = np.abs(np.array(sh))
    steps = [s[1] for s in et['steps']]
    with_step = np.array([any(tc - w <= s < tc + w for s in steps) for tc in tcs])
    return dict(seed=seed, n_pairs=n, window_s=w, allowed_tc_rel_switch=[[p - et['switch'] for p in q] for q in allowed],
                abs_shift_m=dict(median=float(np.median(a)), p90=float(np.percentile(a, 90)),
                                 p95=float(np.percentile(a, 95)), max=float(a.max())),
                observed_abs_m=abs(observed),
                observed_percentile=float(100 * np.mean(a < abs(observed))),
                frac_pairs_over_gate_0p01=float(np.mean(a >= 0.01)),
                frac_pairs_containing_y_step=float(np.mean(with_step)),
                no_y_step_subset=dict(n=int((~with_step).sum())) if (~with_step).sum() == 0 else dict(
                    n=int((~with_step).sum()), observed_percentile=float(100 * np.mean(a[~with_step] < abs(observed))),
                    p95=float(np.percentile(a[~with_step], 95)))), np.array(sh)


# ---------------------------------------------------------------- plot
def plot(path, d, meta, et, s):
    m, zeta = meta['criteria']['experiment']['mass_kg'], meta['criteria']['shaping']['zeta_y']
    fig, axs = plt.subplots(2, 2, figsize=(11, 7), sharex=True)
    t, y = d['pom.ts'], d['pom.pos'][:, 1]
    for ax, (name, ts_, K, y0, y1) in zip(axs.ravel(), et['steps']):
        mk = (t >= ts_ - 1) & (t <= ts_ + T.FIT_WIN)
        tt = t[mk] - ts_
        ys = float(np.interp(ts_, t, y))
        wn = math.sqrt(K / m)
        ax.plot(tt, y[mk], 'k', lw=1.2, label='pom y (measured)')
        ax.plot(tt, ys + (y1 - ys) * T.step_response(tt, wn, zeta) * (tt >= 0), 'C0--',
                label=f'design: wn={wn:.2f}, zeta={zeta}')
        ax.plot(tt, ys + (y1 - ys) * T.step_response(tt, s * wn, s * zeta) * (tt >= 0), 'C3:',
                lw=2, label=f'time scale s={s:.3f}: wn={s * wn:.2f}, zeta={s * zeta:.2f}')
        ax.set_title(name)
        ax.grid(alpha=0.3)
    axs[0, 0].legend(fontsize=7)
    for ax in axs[1]:
        ax.set_xlabel('t - t_write [s] (wall clock)')
    for ax in axs[:, 0]:
        ax.set_ylabel('y [m]')
    fig.suptitle('t05b y steps; not a fit: s from gyro vs optitrack, y0 = y at the write, final = y_d')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


# ---------------------------------------------------------------- main
def run(log_dir=LOG_DIR, out_dir=OUT_DIR):
    d, events, meta, logs = load(log_dir)
    et = event_times(events)
    mass = float(meta['criteria']['experiment']['mass_kg'])
    res = dict(inputs=dict(log_dir=os.path.relpath(log_dir, REPO), seed=SEED, sdf=os.path.relpath(SDF, REPO),
                           sdf_sha256=sha256(SDF), sdf_06a=os.path.relpath(SDF_06A, REPO),
                           sha256={n: sha256(os.path.join(log_dir, n)) for n in
                                   (T.NPZ_NAME, 'events.json', 'meta.json', *(f'{x}.log' for x in LOGS))}))
    res['1_force_law'] = force_law(d, logs['uavpos'], et, mass)
    frame, frame_data = thrust_frame(d, logs['uavpos'], logs, et)
    res['1_force_law']['thrust_frame'] = frame
    res['2_gains'] = gains(meta, events, logs['uavpos'], et)
    res['3_mass_plant'] = mass_plant(d, logs, et, frame_data)
    ts_ = time_scale_all(logs, et)
    res['3_time_scale'] = ts_
    res['3_momentum'] = momentum_all(logs, et, frame_data, mass)
    res['3_predictions'] = predictions(meta, ts_['pooled']['c'])
    res['4_loop'] = loop(d)
    obs = [x for x in meta['evaluation']['x_unaffected'] if x['t_nominal'] == 35.0][0]['x_mean_shift_m']
    res['5_x_null'], _ = x_null(d, et, obs)
    os.makedirs(out_dir, exist_ok=True)
    plot(os.path.join(out_dir, 'steps_rtf.png'), d, meta, et, ts_['pooled']['c'])
    with open(os.path.join(out_dir, 'metrics.json'), 'w') as f:
        json.dump(res, f, indent=1)
    return res


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    res = run(argv[0] if argv else LOG_DIR)
    print(json.dumps(res, indent=1)[:20000])
    return 0


if __name__ == '__main__':
    sys.exit(main())
