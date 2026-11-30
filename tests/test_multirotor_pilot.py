#!/usr/bin/env python3
"""Offline checks of the multirotor pilot and the F450 command script: no PX4 or simhost.

    <python with pymavlink> -B tests/test_multirotor_pilot.py
"""
import argparse
import sys
import tempfile
import unittest
from pathlib import Path

TOOLKIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLKIT / 'tools'))
import pilot  # noqa: E402
from sequence import load_script  # noqa: E402

LOITER, LAND = (4, 3), (4, 6)


class Clock:
    simulated = True

    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now


class Link:
    def __init__(self):
        self.sent = []

    def send(self, message):
        self.sent.append(message)

    def receive(self):
        return []


def flight(folder, script=None, **overrides):
    a = argparse.Namespace(log_dir=Path(folder), altitude=10.0, rate=50.0, after_sequence=script, climb_bank=0.0,
                           after_stable_seconds=3.0, after_timeout=60.0, numbers={}, vehicle=str(TOOLKIT / 'vehicles' / 'F450'))
    vars(a).update(overrides)
    f = pilot.MultirotorTakeoff(a, Link(), Clock())
    f.log = argparse.Namespace(writerow=lambda row: None)
    f.start = 0.0
    return f


def telemetry(f, now, **kw):
    v = f.vehicle
    v.seen.update(HEARTBEAT=now, VFR_HUD=now, LOCAL_POSITION_NED=now, ATTITUDE=now)
    v.height, v.climb, v.pitch, v.roll = 0.0, 0.0, 0.0, 0.0
    v.vehicle_type = 2
    v.armed, v.mode, v.sub_mode = False, 4, 3
    for k, val in kw.items():
        setattr(v, k, val)


class Numbers(unittest.TestCase):
    def test_f450_reads_the_multirotor_numbers(self):
        args = argparse.Namespace(vehicle=str(TOOLKIT / 'vehicles' / 'F450'), altitude=None, rate=None,
                                  **{k: None for k in pilot.NUMBERS if k not in pilot.MULTIROTOR_NUMBERS})
        self.assertTrue(pilot.is_multirotor(args))
        self.assertEqual(pilot.pilot_numbers(args)[0], {'altitude': 10.0, 'rate': 50.0})

    def test_testbird_stays_a_fixed_wing(self):
        args = argparse.Namespace(vehicle=str(TOOLKIT / 'vehicles' / 'testbird'), **{k: None for k in pilot.NUMBERS},
                                  **{k: None for k in pilot.MULTIROTOR_NUMBERS if k not in pilot.NUMBERS})
        self.assertFalse(pilot.is_multirotor(args))
        self.assertEqual(set(pilot.pilot_numbers(args)[0]), set(pilot.NUMBERS))


class Check(unittest.TestCase):
    def run_check(self, params, **tel):
        with tempfile.TemporaryDirectory() as d:
            f = flight(d)
            f.state = 'check'
            f.vehicle.params = params
            telemetry(f, f.clock.now, **tel)
            f.step(f.clock.now, 0.02)
            return f

    def test_accepts(self):
        f = self.run_check({'SYS_HITL': 1, 'MIS_TAKEOFF_ALT': 10.0})
        self.assertEqual((f.state, f.streaming), ('mode', True))
        self.assertEqual(f.sticks, pilot.CENTRED)

    def test_refuses_another_takeoff_altitude(self):
        f = self.run_check({'SYS_HITL': 1, 'MIS_TAKEOFF_ALT': 2.5})
        self.assertEqual(f.state, 'released')
        self.assertIn('MIS_TAKEOFF_ALT', f.reason)

    def test_refuses_outside_hitl(self):
        self.assertEqual(self.run_check({'SYS_HITL': 0, 'MIS_TAKEOFF_ALT': 10.0}).state, 'released')

    def test_refuses_a_fixed_wing(self):
        f = self.run_check({'SYS_HITL': 1, 'MIS_TAKEOFF_ALT': 10.0}, vehicle_type=1)
        self.assertIn('not a multirotor', f.reason)

    def test_refuses_armed(self):
        f = self.run_check({'SYS_HITL': 1, 'MIS_TAKEOFF_ALT': 10.0}, armed=True)
        self.assertIn('not disarmed', f.reason)


class NaNAirspeed(unittest.TestCase):
    def test_telemetry_is_fresh_without_an_airspeed(self):
        with tempfile.TemporaryDirectory() as d:
            f = flight(d)
            telemetry(f, 50.0, cas=float('nan'))
            self.assertTrue(f.vehicle.fresh(50.0))


class HoverLand(unittest.TestCase):
    def land(self, mode_at_disarm, land_seen=True):
        with tempfile.TemporaryDirectory() as d:
            s = load_script(TOOLKIT / 'vehicles' / 'F450' / 'commands' / 'hover_land.py')
            f = flight(d, s)
            s.begin()
            telemetry(f, 100.0, armed=True, mode=4, sub_mode=3, height=10.0)
            s.tick(f, 100.0)
            s.tick(f, 200.0)                                     # past the hover: the landing begins
            self.assertEqual(s.phase, 'land')
            if land_seen:
                telemetry(f, 201.0, armed=True, mode=4, sub_mode=6)
                s.tick(f, 201.0)
            telemetry(f, 215.0, armed=False, mode=mode_at_disarm[0], sub_mode=mode_at_disarm[1])
            s.tick(f, 215.0)
            return s, f

    def test_px4_leaves_land_at_the_disarm(self):
        s, f = self.land(LOITER)
        self.assertEqual((s.state, f.reason), ('complete', pilot.COMPLETE))

    def test_disarm_in_land(self):
        self.assertEqual(self.land(LAND)[0].state, 'complete')

    def test_disarm_without_the_landing(self):
        self.assertEqual(self.land(LOITER, land_seen=False)[0].state, 'failed')

    def test_left_the_hover(self):
        with tempfile.TemporaryDirectory() as d:
            s = load_script(TOOLKIT / 'vehicles' / 'F450' / 'commands' / 'hover_land.py')
            f = flight(d, s)
            s.begin()
            telemetry(f, 100.0, armed=True, mode=4, sub_mode=2)
            s.tick(f, 100.0)
            self.assertEqual(s.state, 'failed')


if __name__ == '__main__':
    unittest.main()
