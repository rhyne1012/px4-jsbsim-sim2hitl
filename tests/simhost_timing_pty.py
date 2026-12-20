#!/usr/bin/env python3
"""simhost's real-time loop timed without a flight controller: simhost on a pty (its --serial path, which asks for
real-time scheduling), a fake flight controller that answers every HIL_SENSOR with HIL_ACTUATOR_CONTROLS (disarmed), and
every step's lateness from simhost's --lateness-log. A measurement, not a pass/fail test.

    <python with pymavlink> tests/simhost_timing_pty.py build/simhost/simhost vehicles/testbird OUT_DIR LABEL
                            [--duration 300] [--no-realtime]

--no-realtime: macOS: SIMHOST_NO_REALTIME=1 (simhost skips the time-constraint policy); Linux: prlimit --rtprio=0.
Writes OUT_DIR/LABEL.lateness.txt (simhost's, ms per step), OUT_DIR/LABEL.json (summary, statistics, load snapshots).

The pty is not a serial link and this is not HITL: it times simhost's loop (physics, sensors, the wait for the next
step) on this computer, with a pty instead of USB. A step is late by the time its HIL_SENSOR left after its slot.
The checks that do not depend on the statistics come first in the result: the log has one value per step after the
first, its largest equals the summary's max_lateness_ms, its count above one HIL period equals late_steps, and the
simulated time kept pace with the wall clock.
"""
import argparse
import json
import os
import platform
import pty
import select
import statistics
import subprocess
import sys
import threading
import time
import tty
from pathlib import Path

from pymavlink.dialects.v20 import common as mav

HIL_PERIOD_MS = 4.0


def snapshot(label):
    """The load at this moment: load averages, the busiest processes (top's second sample: a real CPU share), power."""
    s = {'at': label, 'utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())}
    try:
        s['uptime'] = subprocess.run(['uptime'], capture_output=True, text=True, timeout=10).stdout.strip()
        if sys.platform == 'darwin':
            top = subprocess.run(['top', '-l', '2', '-s', '1', '-n', '8', '-o', 'cpu', '-stats', 'pid,command,cpu'],
                                 capture_output=True, text=True, timeout=20).stdout
            block = top.split('PID')[-1].splitlines()[1:]
            s['top'] = [line.strip() for line in block if line.strip()][:8]
            lines = top.splitlines()
            s['cpu_usage'] = next((x for x in reversed(lines) if x.startswith('CPU usage')), None)
            s['power'] = subprocess.run(['pmset', '-g', 'batt'], capture_output=True, text=True, timeout=10).stdout.splitlines()[0]
        else:
            s['top'] = subprocess.run(['ps', '-eo', 'pid,comm,%cpu', '--sort=-%cpu'], capture_output=True, text=True,
                                      timeout=10).stdout.splitlines()[1:9]
    except Exception as exc:  # noqa: BLE001
        s['error'] = repr(exc)
    return s


def percentile(sorted_values, q):
    if not sorted_values:
        return None
    k = (len(sorted_values) - 1) * q
    lo = int(k)
    hi = min(lo + 1, len(sorted_values) - 1)
    return sorted_values[lo] + (sorted_values[hi] - sorted_values[lo]) * (k - lo)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('exe')
    p.add_argument('vehicle')
    p.add_argument('out_dir')
    p.add_argument('label')
    p.add_argument('--duration', type=float, default=300.0)
    p.add_argument('--no-realtime', action='store_true')
    a = p.parse_args()
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    lateness_file = out / f'{a.label}.lateness.txt'
    if lateness_file.exists():
        sys.exit(f'{lateness_file} exists: every run gets a label of its own')

    env = dict(os.environ)
    prefix = []
    if a.no_realtime:
        if sys.platform == 'darwin':
            env['SIMHOST_NO_REALTIME'] = '1'
        else:
            prefix = ['prlimit', '--rtprio=0', '--']

    snaps = [snapshot('before')]
    master, slave = pty.openpty()
    tty.setraw(slave)
    cmd = [*prefix, a.exe, '--vehicle', a.vehicle, '--serial', os.ttyname(slave), '--duration', str(a.duration),
           '--actuator', '4:fcs/throttle-cmd-norm:1', '--lateness-log', str(lateness_file)]
    wall0 = time.monotonic()
    proc = subprocess.Popen(cmd, stderr=subprocess.PIPE, stdout=subprocess.DEVNULL, text=True, env=env)
    err_lines = []
    reader = threading.Thread(target=lambda: err_lines.extend(proc.stderr), daemon=True)
    reader.start()
    mid = threading.Timer(a.duration / 2, lambda: snaps.append(snapshot('middle')))
    mid.daemon = True
    mid.start()

    link = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    link.robust_parsing = True
    sensors = gps = 0
    arrivals = []          # the fake FC's receive time of each HIL_SENSOR (ns): includes this reader's own wake-up
    while proc.poll() is None:
        if not select.select([master], [], [], 0.2)[0]:
            continue
        now = time.monotonic_ns()
        try:
            data = os.read(master, 65536)
        except OSError:
            break
        for m in link.parse_buffer(data) or []:
            kind = m.get_type()
            if kind == 'HIL_SENSOR':
                sensors += 1
                arrivals.append(now)
                reply = mav.MAVLink_hil_actuator_controls_message(m.time_usec, [0.0] * 16, 0, 1)
                os.write(master, reply.pack(link))
            elif kind == 'HIL_GPS':
                gps += 1
    proc.wait()
    reader.join(timeout=5)
    wall_s = time.monotonic() - wall0
    os.close(master)
    os.close(slave)
    snaps.append(snapshot('after'))

    err = ''.join(err_lines)
    summary_line = next((x for x in err.splitlines() if x.startswith('simhost-summary: ')), None)
    if proc.returncode != 0 or summary_line is None:
        sys.exit(f'simhost failed ({proc.returncode}):\n{err[-3000:]}')
    summary = json.loads(summary_line.split(': ', 1)[1])
    realtime_line = next((x for x in err.splitlines() if 'real-time priority' in x), None)
    values = [float(x) for x in lateness_file.read_text().split()]
    ordered = sorted(values)
    steps = round(summary['simulated_s'] / (HIL_PERIOD_MS / 1e3))
    over = sum(v > HIL_PERIOD_MS for v in values)

    gaps = [(b - c) / 1e6 for c, b in zip(arrivals, arrivals[1:])]
    t0 = arrivals[0] if arrivals else 0
    arrival_late = [(t - t0) / 1e6 - k * HIL_PERIOD_MS for k, t in enumerate(arrivals)]
    base = min(arrival_late) if arrival_late else 0.0
    arrival_late = sorted(x - base for x in arrival_late)

    result = {
        'checks': {
            'log_values': len(values), 'steps_after_the_first': steps - 1, 'log_count_matches': len(values) == steps - 1,
            'log_max_ms': ordered[-1] if ordered else None, 'summary_max_lateness_ms': summary['max_lateness_ms'],
            'log_max_matches_summary': bool(ordered) and abs(ordered[-1] - summary['max_lateness_ms']) <= 1e-3 * max(1.0, ordered[-1]),
            'log_over_4ms': over, 'summary_late_steps': summary['late_steps'], 'late_count_matches': over == summary['late_steps'],
            'simulated_s': summary['simulated_s'], 'wall_s': round(wall_s, 3),
            'hil_sensor_received': sensors, 'hil_gps_received': gps,
        },
        'label': a.label, 'realtime_requested': not a.no_realtime, 'realtime_line': realtime_line,
        'realtime_priority': summary['realtime_priority'],
        'lateness_ms': {
            'n': len(values), 'median': percentile(ordered, 0.5), 'p99': percentile(ordered, 0.99),
            'p99_9': percentile(ordered, 0.999), 'max': ordered[-1] if ordered else None,
            'mean': statistics.fmean(values) if values else None,
            'over_1ms': sum(v > 1.0 for v in values), 'over_2ms': sum(v > 2.0 for v in values), 'over_4ms': over,
        },
        'fake_fc_view_ms': {
            'note': 'receive times at the pty master; include the Python reader\'s own wake-up, so an upper bound',
            'interval_median': statistics.median(gaps) if gaps else None, 'interval_max': max(gaps) if gaps else None,
            'arrival_lateness_p99_9': percentile(arrival_late, 0.999), 'arrival_lateness_max': arrival_late[-1] if arrival_late else None,
        },
        'summary': summary, 'command': cmd, 'env_SIMHOST_NO_REALTIME': env.get('SIMHOST_NO_REALTIME'),
        'machine': {'platform': platform.platform(), 'machine': platform.machine(), 'python': platform.python_version()},
        'load': snaps, 'stderr_tail': err.splitlines()[-6:],
    }
    (out / f'{a.label}.json').write_text(json.dumps(result, indent=1) + '\n')
    print(json.dumps({k: result[k] for k in ('checks', 'label', 'realtime_line', 'lateness_ms', 'fake_fc_view_ms')}, indent=1))


if __name__ == '__main__':
    main()
