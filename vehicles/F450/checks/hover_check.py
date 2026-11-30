#!/usr/bin/env python3
"""Judge an F450 hover flight (the recipe's command script vehicles/F450/commands/hover_land.py) from its ULog.

    <python with pyulog> vehicles/F450/checks/hover_check.py <ulog> --out <check.json>

Limits, agreed on 2026-12-01 before the first F450 flight:
  - PX4 holds AUTO_LOITER (vehicle_status nav_state 4) without a break for at least 60 s; the last 60 s of it are judged:
      height within 1 m of the takeoff height (10 m above the ground where it armed, vehicle_local_position z in the
      first 0.5 s after the arming: PX4 logs from the arming, and the takeoff starts seconds later),
      horizontal position within 2 m of where the judged 60 s began (vehicle_local_position x, y);
  - no failsafe (vehicle_status failsafe) from the arming to the end.
The flight is also the agreed sequence, so these are judged too: from the arming to the hover only AUTO_TAKEOFF
(nav_state 17), then AUTO_LAND (nav_state 18), PX4 reports landed (vehicle_land_detected) and disarms itself
(disarming reason 6, landing; a forced disarm by the runner is another reason).
Writes {"verdict": PASS | FAIL | INSUFFICIENT_EVIDENCE, "problems", "missing", "info"}; a missing topic or interval is
INSUFFICIENT_EVIDENCE, never PASS. Exit 0 when a result was written.
"""
import argparse
import json

import numpy as np
from pyulog import ULog

LOITER, TAKEOFF, LAND, ARMED = 4, 17, 18, 2
DISARM_BY_LANDING = 6    # vehicle_status latest_disarming_reason: PX4's own land detection, not a command
HOVER_S, TAKEOFF_M, HEIGHT_BAND_M, HORIZONTAL_M = 60.0, 10.0, 1.0, 2.0


def topic(log, name):
    found = [d for d in log.data_list if d.name == name and d.multi_id == 0]
    return found[0].data if found else None


def judge(status, pos, land):
    """(verdict, problems, missing, info) of one flight; each argument is a topic's columns, or None when not logged."""
    problems, missing, info = [], [], {}
    for name, data in (('vehicle_status', status), ('vehicle_local_position', pos), ('vehicle_land_detected', land)):
        if data is None:
            missing.append(name)
    if not missing:
        t = np.asarray(status['timestamp']) * 1e-6
        nav, armed = np.asarray(status['nav_state']), np.asarray(status['arming_state']) == ARMED
        if not armed.any():
            problems.append('never armed')
        else:
            i_arm = int(np.flatnonzero(armed)[0])
            t_arm = float(t[i_arm])
            tp = np.asarray(pos['timestamp']) * 1e-6
            ground = np.asarray(pos['z'], float)[(tp >= t_arm - 0.1) & (tp <= t_arm + 0.5)]
            if not len(ground) or not np.isfinite(ground).all() or float(ground.max() - ground.min()) > 0.2:
                missing.append('local position at the arming')
            loiter = np.flatnonzero((nav == LOITER) & armed)
            if not len(loiter):
                problems.append('never in AUTO_LOITER')
            else:
                breaks = np.flatnonzero(np.diff(loiter) > 1)
                starts, ends = np.r_[loiter[0], loiter[breaks + 1]], np.r_[loiter[breaks], loiter[-1]]
                k = int(np.argmax(t[ends] - t[starts]))
                before = nav[i_arm:starts[k]]
                if not len(before) or not (before == TAKEOFF).all():
                    problems.append('the hover was not reached by AUTO_TAKEOFF alone (nav_state '
                                    f'{sorted(set(int(x) for x in before))} between the arming and the hover)')
                # status samples are sparse: the stretch lasts until the next sample of another state
                t1 = float(t[ends[k] + 1]) if ends[k] + 1 < len(t) else float(t[ends[k]])
                t0 = float(t[starts[k]])
                info['loiter_s'] = round(t1 - t0, 1)
                if t1 - t0 < HOVER_S:
                    problems.append(f'AUTO_LOITER {t1 - t0:.1f} s, less than {HOVER_S:.0f} s')
                window = (tp >= t1 - HOVER_S) & (tp <= t1)
                z, x, y = (np.asarray(pos[c], float)[window] for c in ('z', 'x', 'y'))
                if missing:
                    pass
                elif len(z) < 100 or not (np.isfinite(z).all() and np.isfinite(x).all() and np.isfinite(y).all()):
                    missing.append('local position samples in the judged 60 s')
                else:
                    height = float(np.median(ground)) - z
                    dev = float(np.max(np.abs(height - TAKEOFF_M)))
                    hor = float(np.max(np.hypot(x - x[0], y - y[0])))
                    info.update(height_mean_min_max_m=[round(float(height.mean()), 2), round(float(height.min()), 2),
                                                       round(float(height.max()), 2)], height_max_deviation_m=round(dev, 2),
                                horizontal_max_m=round(hor, 2))
                    if dev > HEIGHT_BAND_M:
                        problems.append(f'height left the +-{HEIGHT_BAND_M:.0f} m band: {dev:.2f} m from {TAKEOFF_M:.0f} m')
                    if hor > HORIZONTAL_M:
                        problems.append(f'horizontal position moved {hor:.2f} m, more than {HORIZONTAL_M:.0f} m')
            fs = np.asarray(status['failsafe'])[i_arm:].astype(bool)
            info['failsafe'] = bool(fs.any())
            if fs.any():
                problems.append(f'failsafe at {float(t[i_arm:][np.flatnonzero(fs)[0]] - t_arm):.1f} s after arming')
            if not ((nav == LAND) & armed)[i_arm:].any():
                problems.append('AUTO_LAND was not reached')
            after = ~armed[i_arm:]
            if not after.any():
                problems.append('PX4 did not disarm')
            else:
                t_end = float(t[i_arm:][np.flatnonzero(after)[0]])
                reason = int(np.asarray(status['latest_disarming_reason'])[i_arm:][np.flatnonzero(after)[0]])
                info['disarm_reason'] = reason
                if reason != DISARM_BY_LANDING:
                    problems.append(f'disarmed for reason {reason}, not by PX4 after the landing ({DISARM_BY_LANDING})')
                info['armed_s'] = round(t_end - t_arm, 1)
                near = np.asarray(land['timestamp']) * 1e-6 <= t_end + 0.5
                if not near.any():
                    missing.append('vehicle_land_detected before the disarm')
                elif not bool(np.asarray(land['landed'])[near][-1]):
                    problems.append('PX4 disarmed without reporting landed')
    return ('FAIL' if problems else 'INSUFFICIENT_EVIDENCE' if missing else 'PASS'), problems, missing, info


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('ulog')
    p.add_argument('--out', required=True)
    a = p.parse_args()
    log = ULog(a.ulog)
    verdict, problems, missing, info = judge(*(topic(log, n) for n in ('vehicle_status', 'vehicle_local_position',
                                                                       'vehicle_land_detected')))
    with open(a.out, 'w') as f:
        json.dump({'verdict': verdict, 'problems': problems, 'missing': missing, 'info': info}, f, indent=2)
    print(verdict, problems, missing, info)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
