#!/usr/bin/env python3
"""Sanity checks for a JSBSim vehicle folder: mass properties, rest on the ground, static thrust, level trim.

    python3 tools/vehicle_check.py vehicles/testbird [--speeds 12 15 18 22] [--height 100]
    python3 tools/vehicle_check.py vehicles/F450 [--climb-rates 3 1 -1 -3]

The vehicle folder is a JSBSim aircraft directory (<name>/<name>.xml, Engines/, Systems/). The checks print what JSBSim
computes; they do not judge the vehicle against fixed limits. Use them to catch generated values that are off by orders of
magnitude (for example ground springs sized for a full-size aircraft) before the vehicle is used anywhere else.

A vehicle whose vehicle.toml says `type = "multirotor"` gets hover checks instead of level-flight trims: the hover throttle,
what each motor does to the body rates (its sign, for PX4's control allocation), a flown hover, steady climbs and descents,
and the roll and yaw rate damping at fixed throttle. They run as simhost runs (1 ms, Adams-Bashforth 2).

Needs the JSBSim Python module (1.3.3), e.g. `pip install jsbsim==1.3.3`, or JSBSIM_PYTHON pointing to an unpacked wheel.
"""
import argparse
import json
import math
import os
import sys
import tempfile
import tomllib
from pathlib import Path

if os.environ.get('JSBSIM_PYTHON'):
    sys.path.insert(0, os.environ['JSBSIM_PYTHON'])
import jsbsim  # noqa: E402

FT = 0.3048
LBF = 4.4482216152605
SLUG_FT2 = 1.35581795


def load(folder, dt):
    folder = Path(folder).resolve()
    name = folder.name
    root = Path(tempfile.mkdtemp(prefix='vehicle_check_'))
    (root / 'aircraft').mkdir()
    (root / 'aircraft' / name).symlink_to(folder)
    fdm = jsbsim.FGFDMExec(str(root), None)
    fdm.set_debug_level(0)
    fdm.set_engine_path(str(Path('aircraft') / name / 'Engines'))
    fdm.set_systems_path(str(Path('aircraft') / name / 'Systems'))
    fdm.set_dt(dt)  # before load_model: components keep the dt they are loaded with
    if not fdm.load_model(name):
        raise SystemExit(f'JSBSim could not load {folder}')
    return fdm


def start(fdm, height_m, speed_m_s, theta_deg=0.0):
    fdm['ic/lat-geod-deg'] = 22.91
    fdm['ic/long-gc-deg'] = 120.31
    fdm['ic/psi-true-deg'] = 0.0
    fdm['ic/h-agl-ft'] = height_m / FT
    fdm['ic/u-fps'] = speed_m_s / FT
    fdm['ic/v-fps'] = 0.0
    fdm['ic/w-fps'] = 0.0
    fdm['ic/theta-deg'] = theta_deg
    fdm['ic/phi-deg'] = 0.0
    if not fdm.run_ic():
        raise SystemExit('run_ic failed')
    fdm['propulsion/set-running'] = -1


def controls(fdm, throttle=0.0, elevator=0.0, brake=0.0):
    fdm['fcs/throttle-cmd-norm'] = throttle
    fdm['fcs/elevator-cmd-norm'] = elevator
    fdm['fcs/aileron-cmd-norm'] = 0.0
    fdm['fcs/rudder-cmd-norm'] = 0.0
    fdm['fcs/left-brake-cmd-norm'] = brake
    fdm['fcs/right-brake-cmd-norm'] = brake


def run(fdm, seconds):
    for _ in range(int(round(seconds / fdm.get_delta_t()))):
        if not fdm.run():
            return False
    return True


def gear(fdm):
    # Bogeys (wheels) only: structure contacts have no WOW/compression properties.
    out = []
    pm = fdm.get_property_manager()
    for i in range(fdm.get_ground_reactions().get_num_gear_units()):
        if pm.hasNode(f'gear/unit[{i}]/WOW'):
            out.append({'unit': i, 'wow': bool(fdm[f'gear/unit[{i}]/WOW']),
                        'compression_m': round(fdm[f'gear/unit[{i}]/compression-ft'] * FT, 4)})
    return out


def fly_level(folder, speed, height, dt, seconds=60.0, average=5.0):
    """Steady level flight by flying it: the elevator holds the airspeed through pitch attitude, the throttle holds the
    height, the ailerons hold the wings level. Returns the averages over the last `average` seconds."""
    fdm = load(folder, dt)
    start(fdm, height, speed, theta_deg=1.0)
    theta_i, thr_i = math.radians(1.0), 0.7
    sums, n = {}, 0
    steps = int(round(seconds / dt))
    for k in range(steps):
        vt = fdm['velocities/vt-fps'] * FT
        hdot = fdm['velocities/h-dot-fps'] * FT
        h = fdm['position/h-agl-ft'] * FT
        theta_i = min(0.26, max(-0.26, theta_i - 0.01 * (speed - vt) * dt))
        theta_c = min(0.26, max(-0.26, theta_i - 0.02 * (speed - vt)))
        elev = min(1.0, max(-1.0, 1.0 * (fdm['attitude/theta-rad'] - theta_c) + 0.2 * fdm['velocities/q-rad_sec']))  # + nose down
        e_h = -hdot + 0.1 * (height - h)
        thr_i = min(1.0, max(0.0, thr_i + 0.05 * e_h * dt))
        thr = min(1.0, max(0.0, thr_i + 0.1 * e_h))
        ail = min(1.0, max(-1.0, -1.0 * fdm['attitude/phi-rad'] - 0.1 * fdm['velocities/p-rad_sec']))  # + rolls right
        controls(fdm, throttle=thr, elevator=elev)
        fdm['fcs/aileron-cmd-norm'] = ail
        if not fdm.run():
            return {'ok': False, 'error': f'stopped at {k * dt:.1f} s'}
        if k >= steps - int(round(average / dt)):
            vals = {'speed_m_s': vt, 'climb_m_s': hdot, 'alpha_deg': fdm['aero/alpha-deg'], 'theta_deg': fdm['attitude/theta-deg'],
                    'phi_deg': fdm['attitude/phi-deg'], 'elevator_norm': elev, 'aileron_norm': ail, 'throttle_norm': thr,
                    'thrust_N': fdm['propulsion/engine/thrust-lbs'] * LBF, 'rpm': fdm['propulsion/engine/propeller-rpm'],
                    'power_W': fdm['propulsion/engine/power-hp'] * 745.7}
            for key, val in vals.items():
                sums[key] = sums.get(key, 0.0) + val
            n += 1
    out = {key: round(val / n, 4) for key, val in sums.items()}
    out['ok'] = abs(out['climb_m_s']) < 0.05 and abs(out['speed_m_s'] - speed) < 0.1
    return out



# ---- multirotors ---------------------------------------------------------------------------------------------------

def load_multirotor(folder, dt):
    """The vehicle as simhost runs it: 1 ms steps, Adams-Bashforth 2, the engines running."""
    fdm = load(folder, dt)
    for k in ('rate/rotational', 'rate/translational', 'position/rotational', 'position/translational'):
        fdm['simulation/integrator/' + k] = 3
    return fdm


def set_motors(fdm, props, values):
    for prop, v in zip(props, values):
        fdm[prop] = min(1.0, max(0.0, v))


def spin_up(folder, props, throttles, dt, height_m=20.0, seconds=1.5):
    """Motors at `throttles` with the airframe held in place, then released at t = 0 of the next step."""
    fdm = load_multirotor(folder, dt)
    start(fdm, height_m, 0.0)
    fdm['propulsion/set-running'] = -1
    fdm['forces/hold-down'] = 1
    set_motors(fdm, props, throttles)
    run(fdm, seconds)
    fdm['forces/hold-down'] = 0
    return fdm


def total_thrust(fdm, n):
    return sum(fdm[f'propulsion/engine[{i}]/thrust-lbs'] for i in range(n)) * LBF


def hover_throttle(folder, props, dt):
    """Equal throttle on every motor whose steady static thrust is the weight (bisection, airframe held)."""
    lo, hi = 0.0, 1.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        fdm = spin_up(folder, props, [mid] * len(props), dt)
        if total_thrust(fdm, len(props)) < fdm['inertia/mass-slugs'] * 14.5939029 * 9.80665:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


RATES = ('velocities/p-rad_sec', 'velocities/q-rad_sec', 'velocities/r-rad_sec')


def motor_response(folder, props, hover, dt, du=0.05, seconds=0.1):
    """Angular and vertical acceleration per unit throttle of each motor, over `seconds` after a step of `du` from hover."""
    rows = []
    for i in range(len(props)):
        fdm = spin_up(folder, props, [hover] * len(props), dt)
        u = [hover] * len(props)
        u[i] += du
        set_motors(fdm, props, u)
        run(fdm, seconds)
        rows.append([fdm[r] / seconds / du for r in RATES] + [fdm['velocities/h-dot-fps'] * FT / seconds / du])
    return rows          # one row per motor: p', q', r' (rad/s2 per unit throttle), climb acceleration (m/s2 per unit)


def pinv(rows):
    import numpy as np
    return np.linalg.pinv(np.array(rows).T)


def fly_multirotor(folder, props, hover, b_inv, dt, climb=0.0, seconds=20.0, average=5.0, start_height=30.0):
    """Wings level, `climb` m/s held by a PI on the collective; the motors through the measured response's pseudo-inverse.
    Returns the averages of the last `average` seconds."""
    fdm = load_multirotor(folder, dt)
    start(fdm, start_height, 0.0)
    fdm['propulsion/set-running'] = -1
    fdm['forces/hold-down'] = 1
    set_motors(fdm, props, [hover] * len(props))
    run(fdm, 1.0)
    fdm['forces/hold-down'] = 0
    ci, u, sums, n = 0.0, [hover] * len(props), {}, 0
    steps = int(round(seconds / dt))
    for k in range(steps):
        p, q, r = (fdm[x] for x in RATES)
        phi, theta = fdm['attitude/phi-rad'], fdm['attitude/theta-rad']
        vz = fdm['velocities/h-dot-fps'] * FT
        # attitude 3 rad/s, rates 8 rad/s, yaw rate 2 rad/s; climb 2 rad/s with a slow integral
        pd = 8.0 * (-3.0 * phi - p)
        qd = 8.0 * (-3.0 * theta - q)
        rd = -2.0 * r
        ci = min(4.0, max(-4.0, ci + 1.0 * (climb - vz) * dt))
        cmd = [pd, qd, rd, 2.0 * (climb - vz) + ci]
        u = [hover + sum(float(b_inv[i][j]) * cmd[j] for j in range(4)) for i in range(len(props))]
        set_motors(fdm, props, u)
        if not fdm.run():
            return {'ok': False, 'error': f'stopped at {k * dt:.1f} s'}
        if k >= steps - int(round(average / dt)):
            vals = {'climb_m_s': vz, 'throttle_mean': sum(u) / len(u), 'throttle_spread': max(u) - min(u),
                    'thrust_N': total_thrust(fdm, len(props)), 'phi_deg': math.degrees(phi), 'theta_deg': math.degrees(theta),
                    'rpm': sum(fdm[f'propulsion/engine[{i}]/propeller-rpm'] for i in range(len(props))) / len(props),
                    'height_m': fdm['position/h-agl-ft'] * FT,
                    'drift_m_s': math.hypot(fdm['velocities/v-north-fps'], fdm['velocities/v-east-fps']) * FT}
            for key, val in vals.items():
                sums[key] = sums.get(key, 0.0) + val
            n += 1
    out = {key: round(val / n, 4) for key, val in sums.items()}
    out['ok'] = abs(out['climb_m_s'] - climb) < 0.05 and abs(out['phi_deg']) < 1.0 and abs(out['theta_deg']) < 1.0
    return out


def rate_damping(folder, props, hover, b_inv, dt, axis):
    """Open loop: a 0.1 s motor pulse on one axis, all motors back at hover, 0.4 s for the motors to settle, then the decay
    rate of that body rate fitted over 0.3 s (1/s, positive = damped). The velocities properties cannot be written."""
    import numpy as np
    k = {'roll': 0, 'pitch': 1, 'yaw': 2}[axis]
    fdm = spin_up(folder, props, [hover] * len(props), dt, height_m=100.0)
    pulse = 8.0                                        # rad/s2 for 0.1 s
    set_motors(fdm, props, [hover + float(b_inv[i][k]) * pulse for i in range(len(props))])
    run(fdm, 0.1)
    set_motors(fdm, props, [hover] * len(props))
    run(fdm, 0.4)
    t, w = [], []
    for n in range(int(round(0.3 / dt))):
        t.append(n * dt)
        w.append(fdm[RATES[k]])
        fdm.run()
    if min(abs(x) for x in w) < 1e-3:
        return {'rate_start_rad_s': round(w[0], 4), 'decay_per_s': None}
    return {'rate_start_rad_s': round(w[0], 4), 'decay_per_s': round(-float(np.polyfit(t, np.log(np.abs(w)), 1)[0]), 4)}


def motor_time_constant(folder, props, hover, dt):
    """Time for a motor's speed to make 63 % of its change after a 2 % throttle step from hover, airframe held."""
    fdm = spin_up(folder, props, [hover] * len(props), dt)
    fdm['forces/hold-down'] = 1
    w0 = fdm['propulsion/engine[0]/propeller-rpm']
    set_motors(fdm, props, [hover + 0.02] * len(props))
    w = []
    for _ in range(int(round(1.0 / dt))):
        fdm.run()
        w.append(fdm['propulsion/engine[0]/propeller-rpm'])
    target = w0 + 0.632 * (w[-1] - w0)
    return round(next(i for i, x in enumerate(w) if x >= target) * dt, 4)


def multirotor_checks(folder, toml, a, report):
    props = [m['property'] for m in sorted(toml['actuators'], key=lambda m: m['channel']) if m.get('kind') == 'motor']
    dt = 0.001
    fdm = load_multirotor(folder, dt)
    start(fdm, 1.0, 0.0)
    mass = fdm['inertia/mass-slugs'] * 14.5939029
    report['mass'] = {'mass_kg': round(mass, 3), 'weight_N': round(mass * 9.80665, 2),
                      'inertia_kg_m2': {k: round(fdm[f'inertia/{k}-slugs_ft2'] * SLUG_FT2, 5) for k in ['ixx', 'iyy', 'izz', 'ixz']}}
    report['motors'] = {'count': len(props), 'properties': props}
    # rest: dropped from 1 m with the motors stopped
    start(fdm, 1.0, 0.0)
    ok = run(fdm, 10.0)
    report['ground_rest'] = {'ran': ok, 'h_agl_m': round(fdm['position/h-agl-ft'] * FT, 4),
                             'h_dot_m_s': round(fdm['velocities/h-dot-fps'] * FT, 4), 'theta_deg': round(fdm['attitude/theta-deg'], 2),
                             'phi_deg': round(fdm['attitude/phi-deg'], 2), 'gear': gear(fdm)}
    hover = hover_throttle(folder, props, dt)
    fdm = spin_up(folder, props, [hover] * len(props), dt)
    t_hover = total_thrust(fdm, len(props))
    rpm = [round(fdm[f'propulsion/engine[{i}]/propeller-rpm'], 1) for i in range(len(props))]
    full = spin_up(folder, props, [1.0] * len(props), dt, seconds=3.0)
    report['hover'] = {'throttle': round(hover, 4), 'thrust_N': round(t_hover, 3), 'rpm_each': rpm,
                       'current_A_each': round(fdm['propulsion/engine[0]/current-amperes'], 2),
                       'power_W_total': round(sum(fdm[f'propulsion/engine[{i}]/power-hp'] for i in range(len(props))) * 745.7, 1),
                       'full_throttle_thrust_N': round(total_thrust(full, len(props)), 2),
                       'thrust_to_weight': round(total_thrust(full, len(props)) / (mass * 9.80665), 2)}
    resp = motor_response(folder, props, hover, dt)
    report['motor_response'] = [{'motor': i + 1, 'property': p, 'p_dot': round(r[0], 2), 'q_dot': round(r[1], 2),
                                 'r_dot': round(r[2], 3), 'climb_accel_m_s2': round(r[3], 2),
                                 'px4_signs': {'roll': 'right' if r[0] > 0 else 'left', 'pitch': 'up' if r[1] > 0 else 'down',
                                               'yaw': 'right' if r[2] > 0 else 'left'}} for i, (p, r) in enumerate(zip(props, resp))]
    b_inv = pinv(resp)
    # Same 30 s flights; the starting height puts the averaged last 5 s near 150 m, so air density does not mix in.
    report['flown_hover'] = fly_multirotor(folder, props, hover, b_inv, dt, seconds=30.0, start_height=150.0)
    report['climbs'] = [{'climb_command_m_s': c, **fly_multirotor(folder, props, hover, b_inv, dt, climb=c, seconds=30.0, start_height=150.0 - 27.5 * c)}
                        for c in a.climb_rates if c]
    report['hover']['motor_time_constant_s'] = motor_time_constant(folder, props, hover, dt)
    report['damping'] = {ax: rate_damping(folder, props, hover, b_inv, dt, ax) for ax in ('roll', 'pitch', 'yaw')}
    print(json.dumps(report, indent=1, default=lambda x: None if isinstance(x, float) and math.isnan(x) else x))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('folder')
    p.add_argument('--speeds', type=float, nargs='+', default=[12.0, 15.0, 18.0, 22.0], help='trim airspeeds, m/s')
    p.add_argument('--height', type=float, default=100.0, help='trim height above ground, m')
    p.add_argument('--dt', type=float, default=0.002)
    p.add_argument('--climb-rates', type=float, nargs='+', default=[3.0, 1.0, -1.0, -3.0], help='multirotor: climbs, m/s')
    a = p.parse_args()
    report = {'jsbsim': jsbsim.__version__, 'vehicle': str(a.folder)}
    toml_path = Path(a.folder) / 'vehicle.toml'
    toml = tomllib.loads(toml_path.read_text()) if toml_path.is_file() else {}
    kind = toml.get('vehicle', {}).get('type', 'fixed-wing')
    if kind not in ('fixed-wing', 'multirotor'):
        raise SystemExit(f'{toml_path} [vehicle] type {kind!r}: one of fixed-wing, multirotor')
    if kind == 'multirotor':
        return multirotor_checks(a.folder, toml, a, report)

    fdm = load(a.folder, a.dt)
    start(fdm, 1.0, 0.0)
    mass_kg = fdm['inertia/mass-slugs'] * 14.5939029
    report['mass'] = {'mass_kg': round(mass_kg, 3), 'weight_N': round(mass_kg * 9.80665, 2),
                      'cg_m': [round(fdm[f'inertia/cg-{c}-in'] * 0.0254, 3) for c in 'xyz'],
                      'inertia_kg_m2': {k: round(fdm[f'inertia/{k}-slugs_ft2'] * SLUG_FT2, 4) for k in ['ixx', 'iyy', 'izz', 'ixz']},
                      'wing_area_m2': round(fdm['metrics/Sw-sqft'] * FT * FT, 3), 'span_m': round(fdm['metrics/bw-ft'] * FT, 3),
                      'chord_m': round(fdm['metrics/cbarw-ft'] * FT, 3)}

    # Rest: dropped from 1 m with the engine idle and the brakes on, 10 s to settle.
    controls(fdm, brake=1.0)
    ok = run(fdm, 10.0)
    report['ground_rest'] = {'ran': ok, 'h_agl_m': round(fdm['position/h-agl-ft'] * FT, 4),
                             'h_dot_m_s': round(fdm['velocities/h-dot-fps'] * FT, 4), 'theta_deg': round(fdm['attitude/theta-deg'], 2),
                             'gear': gear(fdm)}

    # Static thrust: full throttle with the brakes on, 3 s.
    controls(fdm, throttle=1.0, brake=1.0)
    run(fdm, 3.0)
    thrust_N = fdm['propulsion/engine/thrust-lbs'] * LBF
    report['static_thrust'] = {'thrust_N': round(thrust_N, 2), 'thrust_to_weight': round(thrust_N / (mass_kg * 9.80665), 3),
                               'rpm': round(fdm['propulsion/engine/propeller-rpm'], 0),
                               'power_W': round(fdm['propulsion/engine/power-hp'] * 745.7, 1) if fdm.get_property_manager().hasNode('propulsion/engine/power-hp') else None}

    # Level flight at each speed. JSBSim's FGTrim is tried first; it fails for electric motors whose time constant is
    # shorter than about 0.25 s, because FGPropulsion::GetSteadyState marches the propeller in fixed 0.5 s steps.
    # The steady state is then found by flying: PI loops hold the airspeed (throttle) and zero climb rate (elevator)
    # for 40 s, and the last 5 s are averaged.
    trims = []
    for v in a.speeds:
        row = {'speed_m_s': v}
        fdm = load(a.folder, a.dt)
        start(fdm, a.height, v)
        controls(fdm, throttle=0.5)
        try:
            fdm['simulation/do_simple_trim'] = 1
            row['fgtrim'] = {'ok': True, 'alpha_deg': round(fdm['aero/alpha-deg'], 3), 'elevator_norm': round(fdm['fcs/elevator-cmd-norm'], 4),
                             'throttle_norm': round(fdm['fcs/throttle-cmd-norm'], 4)}
        except Exception as exc:  # noqa: BLE001  (JSBSim raises its own TrimFailureError)
            row['fgtrim'] = {'ok': False, 'error': str(exc).splitlines()[0][:120]}
        row['flown'] = fly_level(a.folder, v, a.height, a.dt)
        trims.append(row)
    report['level_trim'] = trims
    print(json.dumps(report, indent=1, default=lambda x: None if isinstance(x, float) and math.isnan(x) else x))


if __name__ == '__main__':
    main()
