#!/usr/bin/env python3
"""simhost's real-time (HITL) path against a fake flight controller on a pty: an actuator stream that stops while armed is
measured, a healthy one is not flagged, an --actuator property the vehicle does not have is refused, and the loop asks
for the real-time priority the account allows (none under RLIMIT_RTPRIO 0).

    <python with pymavlink> tests/test_simhost_actuators.py build/simhost/simhost vehicles/testbird

The pty is not a serial link: this checks the bookkeeping, not HITL timing.
"""
import json
import os
import pty
import resource
import select
import subprocess
import sys
import tty

from pymavlink.dialects.v20 import common as mav


def fly(exe, vehicle, stop_after_s, prefix=()):
    """Armed at 70 % throttle for 4 s; the outputs stop at stop_after_s (None: never). simhost's summary."""
    master, slave = pty.openpty()
    tty.setraw(slave)
    proc = subprocess.Popen([*prefix, exe, '--vehicle', vehicle, '--serial', os.ttyname(slave), '--duration', '4',
                             '--actuator', '4:fcs/throttle-cmd-norm:1'], stderr=subprocess.PIPE, stdout=subprocess.DEVNULL, text=True)
    link = mav.MAVLink(None, srcSystem=1, srcComponent=1)
    link.robust_parsing = True
    while proc.poll() is None:
        if not select.select([master], [], [], 0.2)[0]:
            continue
        for m in link.parse_buffer(os.read(master, 65536)) or []:
            if m.get_type() == 'HIL_SENSOR' and (stop_after_s is None or m.time_usec <= stop_after_s * 1e6):
                out = mav.MAVLink_hil_actuator_controls_message(m.time_usec, [0.0] * 4 + [0.7] + [0.0] * 11,
                                                                mav.MAV_MODE_FLAG_SAFETY_ARMED, 1)
                os.write(master, out.pack(link))
    err = proc.communicate()[1]
    os.close(master)
    os.close(slave)
    assert proc.returncode == 0, err
    line = next(x for x in err.splitlines() if x.startswith('simhost-summary: '))
    return json.loads(line.split(': ', 1)[1])


def main():
    exe, vehicle = sys.argv[1], sys.argv[2]
    healthy, stopped = fly(exe, vehicle, None), fly(exe, vehicle, 2.0)
    print('healthy:', healthy['actuator_messages'], 'messages, longest gap', healthy['max_actuator_gap_ms'], 'ms')
    print('stopped after 2 s:', stopped['actuator_messages'], 'messages, longest gap', stopped['max_actuator_gap_ms'], 'ms')
    assert healthy['actuator_messages'] > 900 and healthy['max_actuator_gap_ms'] < 500
    assert 1500 < stopped['max_actuator_gap_ms'] < 2500
    soft = resource.getrlimit(resource.RLIMIT_RTPRIO)[0]
    allowed = 10 if soft == resource.RLIM_INFINITY else min(10, soft)
    denied = fly(exe, vehicle, None, prefix=['prlimit', '--rtprio=0', '--'])
    print('real-time priority:', healthy['realtime_priority'], f'(the account allows {allowed}); under RLIMIT_RTPRIO 0:',
          denied['realtime_priority'])
    if os.geteuid() != 0:   # root may take any priority, whatever the limit
        assert healthy['realtime_priority'] == allowed and denied['realtime_priority'] == 0
    r = subprocess.run([exe, '--vehicle', vehicle, '--sitl-udp', '45871:45872', '--duration', '1', '--actuator',
                        '4:fcs/throtle-cmd-norm:1'], capture_output=True, text=True, timeout=20)
    print('unknown actuator property:', r.stderr.strip().splitlines()[-1])
    assert r.returncode != 0 and 'fcs/throtle-cmd-norm' in r.stderr
    print('PASS')


if __name__ == '__main__':
    main()
