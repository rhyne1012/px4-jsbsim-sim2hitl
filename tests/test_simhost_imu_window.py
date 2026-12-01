#!/usr/bin/env python3
"""simhost's IMU: the mean over its sample period on the ground, the last frame in the air, within its range.

    <python with pymavlink> tests/test_simhost_imu_window.py build/simhost/simhost vehicles <scratch dir>

A fake PX4 in lockstep. JSBSim's ground friction with Adams-Bashforth 2 leaves a vehicle at rest with a velocity that
changes sign every physics frame and does not decay. How large it is depends on how the vehicle touched down. An IMU that
reads one frame in four sees the same half of it every time.
  - At rest: Testbird dropped from 0, 6 and 16 cm. The accelerometer is gravity in the recorded attitude to 0.02 m/s2,
    the gyro 0 to 0.0003 rad/s, whatever the drop (with one frame in four: 0.23 m/s2 too much after the 6 cm drop).
  - Moving: from the recorded state at 2 s, the gyro and the accelerometer alone are integrated through a takeoff roll, a
    pull-up and a roll to 6 s (an inertial navigation without aiding). The end is the recorded attitude to 0.15 deg and
    the recorded velocity to 0.05 m/s: a window that keeps old frames, has the wrong length or mixes axes is not.
  - In the air: F450 stands on the ground, takes off and tumbles, in roll and in pitch. Every gyro reading is the recorded
    rate of the same instant (to 0.02 rad/s, the noise is 0.003): the mean would be 1.5 ms old, 0.2 rad/s and more here.
    The ground comes first on purpose: a mean that stays on after the first contact is a version that was dropped (a vehicle
    repository's unstable aircraft oscillated with it), and a start in the air would not see it.
  - Range: Testbird dropped 3 m (more than 16 g at the touchdown) and F450 in a tumble (more than 2000 deg/s):
    the readings stop at the limit with the right sign, and fit the 16 bits of PX4's simulated IMU. Without the limit a
    vehicle repository's aircraft (a 14 cm drop, 27 g) started with PX4's estimate upside down in 18 of 40 SITL starts.
"""
import csv
import math
import socket
import subprocess
import sys
import time
from pathlib import Path

from pymavlink.dialects.v20 import common as mav

PORT = 4597
G = 9.788   # at Testbird's start (latitude 22.9 deg, sea level); checked below against the resting z axis


SURFACES = ['4:fcs/throttle-cmd-norm:1', '5:fcs/aileron-cmd-norm:1', '6:fcs/rudder-cmd-norm:1', '7:fcs/elevator-cmd-norm:1']
MOTORS = [f'{i}:fcs/cmdEsc{m}_nd:1' for i, m in enumerate(('FR', 'AL', 'FL', 'AR'))]
ACC_LSB, GYRO_LSB = 9.80665 / 2048, math.radians(2000 / 32768)   # PX4's SimulatorMavlink.cpp


def fly(exe, vehicle, record, agl, seconds, controls=lambda t: [0.0] * 16, actuators=SURFACES):
    cmd = [exe, '--vehicle', vehicle, '--sitl-port', str(PORT), '--lockstep', '--duration', str(seconds), '--record', record,
           '--agl', str(agl)]
    for a in actuators:
        cmd += ['--actuator', a]
    proc = subprocess.Popen(cmd, stderr=subprocess.PIPE, text=True)
    sensors = []
    try:
        sock = None
        for _ in range(100):
            try:
                sock = socket.create_connection(('127.0.0.1', PORT), timeout=5)
                break
            except OSError:
                time.sleep(0.1)
        assert sock, 'simhost did not listen'
        link = mav.MAVLink(None, srcSystem=1, srcComponent=1)
        while True:
            data = sock.recv(65536)
            if not data:
                break
            for m in link.parse_buffer(data) or []:
                if m.get_type() == 'HIL_SENSOR':
                    t = m.time_usec / 1e6
                    sensors.append((t, m.xacc, m.yacc, m.zacc, m.xgyro, m.ygyro, m.zgyro))
                    sock.sendall(mav.MAVLink_hil_actuator_controls_message(m.time_usec, controls(t),
                                                                           mav.MAV_MODE_FLAG_SAFETY_ARMED, 1).pack(link))
    finally:
        _, err = proc.communicate(timeout=30)
    assert proc.returncode == 0, err
    with open(record) as f:
        rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(f)]
    return sensors, rows


def mean(rows, t0, t1):
    w = [r[1:] for r in rows if t0 < r[0] <= t1 + 1e-9]
    return [sum(c) / len(w) for c in zip(*w)]


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def dcm(roll, pitch, yaw):   # body to north-east-down
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return [[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
            [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
            [-sp, sr * cp, cr * cp]]


def rotation(w):   # Rodrigues
    n = math.sqrt(sum(x * x for x in w))
    s, c = (math.sin(n) / n, (1 - math.cos(n)) / n ** 2) if n > 1e-12 else (1.0, 0.5)
    K = [[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]]
    KK = mul(K, K)
    return [[(i == j) + s * K[i][j] + c * KK[i][j] for j in range(3)] for i in range(3)]


def main():
    exe, vehicles, scratch = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
    vehicle = str(vehicles / 'testbird')
    scratch.mkdir(parents=True, exist_ok=True)

    # at rest, 4 s after the touchdown: the mean of 4 s (1000 samples) leaves 0.002 m/s2 of the sensor noise
    for drop in (0.0, 0.06, 0.16):
        sensors, rows = fly(exe, vehicle, str(scratch / f'rest_{drop}.csv'), 0.19 + drop, 8.0)
        ax, ay, az, p, q, r = mean(sensors, 4.0, 8.0)
        last = rows[-1]
        assert last['on_ground'] > 0.5
        roll, pitch = math.radians(last['roll_deg']), math.radians(last['pitch_deg'])
        expected = (G * math.sin(pitch), -G * math.sin(roll) * math.cos(pitch), -G * math.cos(roll) * math.cos(pitch))
        error = [a - e for a, e in zip((ax, ay, az), expected)]
        print(f'at rest, dropped {drop * 100:.0f} cm: acceleration minus gravity ({error[0]:+.4f}, {error[1]:+.4f}, {error[2]:+.4f}) m/s2, '
              f'gyro ({p:+.5f}, {q:+.5f}, {r:+.5f}) rad/s')
        assert max(abs(e) for e in error) < 0.02, 'a vehicle at rest is told it accelerates'
        assert max(abs(x) for x in (p, q, r)) < 0.0003, 'a vehicle at rest is told it turns'

    # moving: inertial navigation from the recorded state at t0 to t1
    t0, t1 = 2.0, 6.0

    def controls(t):
        c = [0.0] * 16
        c[4] = 1.0 if t >= t0 else 0.0
        c[7] = -0.15 if t >= 3.5 else 0.0
        c[5] = 0.1 if t >= 4.5 else 0.0
        c[6] = -0.3 if t >= 4.5 else 0.0
        return c

    sensors, rows = fly(exe, vehicle, str(scratch / 'moving.csv'), 0.19, t1 + 0.2, controls)
    row = {round(r['t_s'], 3): r for r in rows}
    start, end = row[t0], row[t1]
    R = dcm(*(math.radians(start[k]) for k in ('roll_deg', 'pitch_deg', 'yaw_deg')))
    v = [start[k] for k in ('vn_m_s', 've_m_s', 'vd_m_s')]
    for (ta, *_), (tb, ax, ay, az, p, q, r) in zip(sensors, sensors[1:]):
        if not t0 - 1e-9 < ta < t1 - 1e-9:
            continue
        dt = tb - ta
        half = mul(R, rotation([x * dt / 2 for x in (p, q, r)]))   # the attitude in the middle of the sample
        f = [sum(half[i][j] * (ax, ay, az)[j] for j in range(3)) for i in range(3)]
        v = [v[0] + f[0] * dt, v[1] + f[1] * dt, v[2] + (f[2] + G) * dt]
        R = mul(R, rotation([x * dt for x in (p, q, r)]))
    E = dcm(*(math.radians(end[k]) for k in ('roll_deg', 'pitch_deg', 'yaw_deg')))
    angle = math.degrees(math.acos(min(1.0, max(-1.0, (sum(R[i][j] * E[i][j] for i in range(3) for j in range(3)) - 1.0) / 2.0))))
    dv = [a - end[k] for a, k in zip(v, ('vn_m_s', 've_m_s', 'vd_m_s'))]
    print(f'moving, {t0:.0f}-{t1:.0f} s: to roll {end["roll_deg"]:.1f}, pitch {end["pitch_deg"]:.1f}, yaw {end["yaw_deg"]:.1f} deg, '
          f'{math.hypot(end["vn_m_s"], end["ve_m_s"]):.1f} m/s, climbing {-end["vd_m_s"]:.1f} m/s; integrated IMU off by '
          f'{angle:.3f} deg, ({dv[0]:+.3f}, {dv[1]:+.3f}, {dv[2]:+.3f}) m/s')
    turned = abs((end['yaw_deg'] - start['yaw_deg'] + 180) % 360 - 180)
    assert abs(end['roll_deg']) > 10 and abs(end['pitch_deg']) > 5 and turned > 5, 'the vehicle did not move enough for this check'
    assert angle < 0.15 and max(abs(x) for x in dv) < 0.05

    # the range
    sensors, _ = fly(exe, vehicle, str(scratch / 'drop.csv'), 0.19 + 3.0, 3.0)
    z = [s[3] for s in sensors]
    print(f'dropped 3 m: z acceleration {min(z) / 9.80665:.3f} to {max(z) / 9.80665:.3f} g, {sum(x < -15.9 * 9.80665 for x in z)} samples at the limit')
    assert sum(x < -15.9 * 9.80665 for x in z) >= 2, 'the touchdown does not reach the limit: no check'
    assert max(z) < 5.0, 'a reading beyond the range has the wrong sign'
    flips = []
    for axis, name, tumble in ((0, 'roll', [0.0, 1.0, 1.0, 0.0]), (1, 'pitch', [1.0, 0.0, 1.0, 0.0])):
        def motors(t, tumble=tumble):
            return (tumble if t >= 2.0 else [0.8] * 4 if t >= 1.0 else [0.0] * 4) + [0.0] * 12

        run, rows = fly(exe, str(vehicles / 'F450'), str(scratch / f'tumble_{name}.csv'), 0.151, 3.0, motors, MOTORS)
        assert rows[40]['on_ground'] > 0.5, 'it does not start from the ground: no check'
        at = {round(r['t_s'], 3): [r['p_rad_s'], r['q_rad_s'], r['r_rad_s']] for r in rows
              if r['t_s'] > 1.9 and max(abs(r[k]) for k in ('p_rad_s', 'q_rad_s', 'r_rad_s')) < 30.0}
        assert all(r['agl_m'] > 1.0 for r in rows if r['t_s'] > 1.9), 'not in the air'
        late = max(abs(g - w) for s in run if round(s[0], 3) in at for g, w in zip(s[4:], at[round(s[0], 3)]))
        fast = max(abs(b[4 + axis] - a[4 + axis]) / 0.004 for a, b in zip(run, run[1:]) if abs(b[4 + axis]) < 30.0)
        print(f'F450 in the air after the ground, {name}: gyro against the rate of the same instant {late:.4f} rad/s, acceleration '
              f'up to {fast:.0f} rad/s2 ({len(at)} instants)')
        assert len(at) > 5 and fast > 60, 'the tumble is too slow: no check'
        assert late < 0.02, 'the gyro of a vehicle in the air is not the last frame'
        rate = [abs(s[4 + axis]) for s in run]
        print(f'F450 tumbling, {name}: up to {math.degrees(max(rate)):.1f} deg/s')
        assert max(rate) > math.radians(1998), 'the tumble does not reach the limit: no check'
        sign = [s[4 + axis] for s in run if abs(s[4 + axis]) > math.radians(1500)]
        assert all(x > 0 for x in sign) or all(x < 0 for x in sign), 'a reading beyond the range has the wrong sign'
        flips += run
    for t, *values in sensors + flips:
        for i, x in enumerate(values):
            assert abs(x) < (15.995 * 9.80665 if i < 3 else math.radians(1999.5)), f't {t}: {x} is beyond the range'
            assert -32768 <= int(x / (ACC_LSB if i < 3 else GYRO_LSB)) <= 32767, f't {t}: {x} does not fit PX4\'s simulated IMU'
    print('PASS')


if __name__ == '__main__':
    main()
