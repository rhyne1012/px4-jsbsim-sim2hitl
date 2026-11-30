#!/usr/bin/env python3
"""Offline checks of the multirotor pilot, the F450 command script and its flight check: no PX4 or simhost.

    <python with pymavlink> -B tests/test_multirotor_pilot.py
"""
import argparse
import copy
import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path

TOOLKIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLKIT / 'tools'))
import pilot  # noqa: E402
from sequence import CommandSequence, Mode, Wait, load_script  # noqa: E402

TAKEOFF, LOITER, LAND = (4, 2), (4, 3), (4, 6)
ARM = pilot.mav.MAV_CMD_COMPONENT_ARM_DISARM
SET_MODE = pilot.mav.MAV_CMD_DO_SET_MODE
FORCE = 21196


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


class CheckHeight(unittest.TestCase):
    def test_refuses_in_the_air(self):
        for height in (8.0, -8.0):
            with tempfile.TemporaryDirectory() as d:
                f = flight(d)
                f.state = 'check'
                f.vehicle.params = {'SYS_HITL': 1, 'MIS_TAKEOFF_ALT': 10.0}
                telemetry(f, f.clock.now, height=height)
                f.step(f.clock.now, 0.02)
                self.assertIn('not disarmed on the ground', f.reason)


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


class HoverLandFailures(unittest.TestCase):
    def script(self, folder, landing=True):
        s = load_script(TOOLKIT / 'vehicles' / 'F450' / 'commands' / 'hover_land.py')
        f = flight(folder, s)
        s.begin()
        telemetry(f, 100.0, armed=True, mode=4, sub_mode=3, height=10.0)
        s.tick(f, 100.0)
        if landing:
            s.tick(f, 200.0)
        return s, f

    def test_disarmed_in_the_hover(self):
        with tempfile.TemporaryDirectory() as d:
            s, f = self.script(d, landing=False)
            telemetry(f, 101.0, armed=False, mode=4, sub_mode=3)
            s.tick(f, 101.0)
            self.assertEqual(s.state, 'failed')

    def test_land_mode_refused(self):
        with tempfile.TemporaryDirectory() as d:
            s, f = self.script(d)
            for now in (201.0, 205.0, 209.0):
                telemetry(f, now, armed=True, mode=4, sub_mode=3)
                s.tick(f, now)
            self.assertEqual(s.state, 'failed')

    def test_another_mode_in_the_landing(self):
        with tempfile.TemporaryDirectory() as d:
            s, f = self.script(d)
            telemetry(f, 201.0, armed=True, mode=4, sub_mode=6)
            s.tick(f, 201.0)
            for now in (210.0, 211.0):
                telemetry(f, now, armed=True, mode=4, sub_mode=5)
                s.tick(f, now)
            self.assertEqual(s.state, 'failed')

    def test_landing_that_never_ends(self):
        with tempfile.TemporaryDirectory() as d:
            s, f = self.script(d)
            for now in (201.0, 230.0, 262.0):
                telemetry(f, now, armed=True, mode=4, sub_mode=6)
                s.tick(f, now)
            self.assertEqual(s.state, 'failed')


class Sim:
    """A flight stepped at 50 Hz with the telemetry a test sets; what the pilot sent since the last look."""

    def __init__(self, folder, state, script=None, **tel):
        self.f = flight(folder, script)
        self.f.streaming = True
        self.f.ground = 0.0
        self.tel = tel
        telemetry(self.f, self.f.clock.now, **tel)
        self.f.go(state)

    def run(self, seconds, fresh=True, until=None, **tel):
        self.tel.update(tel)
        self.f.link.sent.clear()
        for _ in range(int(round(seconds * 50))):
            self.f.clock.now += 0.02
            if fresh:
                telemetry(self.f, self.f.clock.now, **self.tel)
            self.f.step(self.f.clock.now, 0.02)
            if self.f.state == 'released' or (until and self.f.state == until):
                break
        return self.f

    def commands(self, command, *params):
        return [m for m in self.f.link.sent if m.get_type() == 'COMMAND_LONG' and m.command == command
                and [m.param1, m.param2, m.param3][:len(params)] == list(params)]

    def sticks(self):
        return [m for m in self.f.link.sent if m.get_type() == 'MANUAL_CONTROL']


class Case(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.folder = d.name

    def sim(self, state, script=None, **tel):
        return Sim(self.folder, state, script, **tel)


class Takeoff(Case):
    def test_parameters_never_read_back(self):
        for params in ({}, {'SYS_HITL': 1}, {'MIS_TAKEOFF_ALT': 10.0}):
            s = self.sim('check')
            s.f.streaming, s.f.vehicle.params = False, dict(params)
            s.run(7.5)
            self.assertEqual(s.f.state, 'check', params)
            self.assertEqual(s.run(1.0).state, 'released', params)

    def test_waits_for_the_prearm_checks(self):
        s = self.sim('mode', prearm_ok=False)
        s.run(5)
        self.assertEqual((s.f.state, s.commands(SET_MODE)), ('mode', []))
        s.run(2, prearm_ok=True)
        self.assertTrue(s.commands(SET_MODE, 1, *TAKEOFF))

    def test_sticks_are_established_before_the_mode(self):
        s = self.sim('mode', prearm_ok=True)
        s.run(0.9)
        self.assertEqual(s.commands(SET_MODE), [])
        self.assertTrue(s.sticks())
        self.assertTrue(all((m.x, m.y, m.z, m.r) == (0, 0, 500, 0) for m in s.sticks()))

    def test_mode_never_shown_gives_up(self):
        self.assertEqual(self.sim('mode', prearm_ok=False).run(75).state, 'released')

    def test_arms_only_in_auto_takeoff(self):
        s = self.sim('mode', prearm_ok=True)
        s.run(2)
        self.assertEqual(s.commands(ARM), [])
        s.run(2, mode=4, sub_mode=2)
        self.assertEqual(s.f.state, 'arm')
        self.assertTrue(s.commands(ARM, 1))

    def test_not_armed_is_abandoned(self):
        self.assertEqual(self.sim('arm', mode=4, sub_mode=2).run(12, until='abandon').state, 'abandon')

    def test_mode_lost_before_arming_is_abandoned(self):
        self.assertEqual(self.sim('arm', mode=4, sub_mode=3).run(1, until='abandon').state, 'abandon')

    def test_climb_ends_in_the_hover(self):
        s = self.sim('climb', armed=True, mode=4, sub_mode=2, height=5.0, climb=1.5)
        self.assertEqual(s.run(1).state, 'climb')
        self.assertEqual(s.run(1, height=10.0, climb=0.0).state, 'climb')            # still AUTO_TAKEOFF
        self.assertEqual(s.run(1, sub_mode=3, height=7.0).state, 'climb')            # not at the altitude
        self.assertEqual(s.run(1, height=10.0, climb=1.0).state, 'climb')            # still climbing
        self.assertEqual(s.run(1, climb=0.0, until='cruise').state, 'cruise')

    def test_takeoff_left_in_the_air_releases(self):
        s = self.sim('climb', armed=True, mode=4, sub_mode=2, height=5.0)
        s.run(0.1)
        f = s.run(1, sub_mode=5)
        self.assertEqual((f.state, s.commands(ARM)), ('released', []))

    def test_takeoff_left_on_the_ground_is_abandoned(self):
        s = self.sim('climb', armed=True, mode=4, sub_mode=5, height=0.0)
        self.assertEqual(s.run(1, until='abandon').state, 'abandon')

    def test_takeoff_that_never_leaves_the_ground_is_abandoned(self):
        s = self.sim('climb', armed=True, mode=4, sub_mode=2, height=0.0)
        self.assertEqual(s.run(62, until='abandon').state, 'abandon')


class Abandon(Case):
    """A stop or lost telemetry before the lift-off: the vehicle must end up disarmed."""

    def stop_in(self, state, **tel):
        s = self.sim(state, mode=4, sub_mode=2, **tel)
        s.run(0.1)
        s.f.stop = True
        return s

    def test_stop_while_arming(self):
        self.assertEqual(self.stop_in('arm').run(0.1, until='abandon').state, 'abandon')

    def test_stop_on_the_ground_after_the_arming(self):
        s = self.stop_in('climb', armed=True, height=0.0)
        s.run(0.1)
        self.assertEqual(s.f.state, 'abandon')
        self.assertTrue(s.commands(ARM, 0, FORCE), 'the first disarm goes out at once')

    def test_telemetry_lost_on_the_ground_keeps_asking(self):
        for state, armed in (('arm', False), ('climb', True)):
            s = self.sim(state, mode=4, sub_mode=2, armed=armed, height=0.0)
            s.run(0.1)
            s.run(5, fresh=False)
            self.assertEqual(s.f.state, 'abandon', state)
            self.assertGreaterEqual(len(s.commands(ARM, 0, FORCE)), 6, state)

    def test_stop_in_the_air_releases_without_a_disarm(self):
        s = self.sim('climb', mode=4, sub_mode=2, armed=True, height=3.0)
        s.run(0.1)
        s.f.stop = True
        s.run(1)
        self.assertEqual((s.f.state, s.f.reason, s.commands(ARM)), ('released', pilot.STOP, []))

    def test_telemetry_lost_in_the_air_releases(self):
        s = self.sim('cruise', mode=4, sub_mode=3, armed=True, height=10.0)
        s.run(0.1)
        s.run(5, fresh=False)
        self.assertEqual((s.f.state, s.f.reason), ('released', 'telemetry lost'))

    def test_the_disarm_is_forced_and_no_mode_is_asked_for(self):
        s = self.stop_in('climb', armed=True, height=0.0)
        s.run(3)
        self.assertEqual(s.f.state, 'abandon')
        self.assertEqual(s.commands(SET_MODE), [])                # PX4's land mode started on the ground tips it over
        self.assertGreaterEqual(len(s.commands(ARM, 0, FORCE)), 4)
        self.assertEqual(len(s.commands(ARM, 0)), len(s.commands(ARM, 0, FORCE)))
        self.assertGreater(len(s.sticks()), 100)                # the keep-alive goes on: no RC loss on top
        self.assertTrue(all((m.x, m.y, m.z, m.r) == (0, 0, 500, 0) for m in s.sticks()))

    def test_ends_when_a_heartbeat_shows_the_disarm(self):
        s = self.stop_in('climb', armed=True, height=0.0)
        s.run(2)
        f = s.run(1, armed=False)
        self.assertEqual((f.state, f.reason), ('released', pilot.STOP))

    def test_an_early_disarmed_heartbeat_proves_nothing(self):
        s = self.stop_in('arm', armed=False, height=0.0)     # the arm request may still be on its way
        s.run(1.4)
        self.assertEqual(s.f.state, 'abandon')
        self.assertTrue(s.commands(ARM, 0))
        self.assertEqual(s.run(1, armed=True).state, 'abandon')
        self.assertEqual(s.run(2, armed=False).state, 'released')

    def test_never_disarmed_is_not_a_clean_end(self):
        s = self.stop_in('climb', armed=True, height=0.0)
        f = s.run(40)
        self.assertEqual(f.state, 'released')
        self.assertNotIn(f.reason, (pilot.STOP, pilot.TAKEOVER, pilot.COMPLETE))     # run() then exits 2

    def test_the_ground_need_not_read_zero(self):
        for ground in (-3.0, 1.1, 4.0):
            for height, state in ((ground, 'abandon'), (ground + 0.4, 'abandon'), (ground + 0.6, 'released')):
                s = self.sim('mode', prearm_ok=False, height=ground)
                s.run(0.1)
                s.f.go('arm')
                s.run(0.1, mode=4, sub_mode=2)
                s.f.go('climb')
                s.run(0.1, armed=True, height=height)
                s.f.stop = True
                s.run(0.1)
                self.assertEqual(s.f.state, state, (ground, height))

    def test_the_ground_is_not_read_while_armed(self):
        s = self.sim('arm', mode=4, sub_mode=2, height=0.0)
        s.run(0.1)
        s.run(0.02, armed=True, height=5.0)
        self.assertEqual(s.f.ground, 0.0)

    def test_an_unknown_ground_counts_as_on_the_ground(self):
        s = self.sim('climb', armed=True, mode=4, sub_mode=2, height=0.0)
        s.f.ground = float('nan')
        s.f.stop = True
        s.run(0.1)
        self.assertEqual(s.f.state, 'abandon')

    def test_once_airborne_stays_airborne(self):
        s = self.sim('climb', armed=True, mode=4, sub_mode=2, height=2.0)
        s.run(0.1)
        s.run(0.1, height=0.1)
        s.f.stop = True
        s.run(0.1)
        self.assertEqual((s.f.state, s.commands(ARM)), ('released', []))

    def test_ground_station_takeover(self):
        s = self.sim('cruise', mode=4, sub_mode=3, armed=True, height=10.0, pilot=(0, 0, 500, 0))
        for z in (500, 900):
            s.f.vehicle.pilot = (0, 0, z, 0)
            s.tel['pilot'] = (0, 0, z, 0)
            s.f.vehicle.seen['pilot'] = s.f.clock.now
            s.run(0.1)
        self.assertEqual((s.f.state, s.f.reason), ('released', pilot.TAKEOVER))


class Scripts(Case):
    def cruise(self, script, seconds=4.0, **tel):
        s = self.sim('cruise', script, armed=True, mode=4, sub_mode=3, height=10.0, **tel)
        s.run(seconds)
        return s

    def test_starts_only_from_a_steady_hover(self):
        for bad in (dict(height=8.5), dict(climb=0.8), dict(roll=8.0), dict(pitch=-8.0), dict(mode=4, sub_mode=2)):
            script = CommandSequence('x', [Wait(1.0)], 'release')
            s = self.sim('cruise', script, **{**dict(armed=True, mode=4, sub_mode=3, height=10.0), **bad})
            s.run(5)
            self.assertEqual(script.state, 'waiting', bad)

    def test_needs_the_steady_time(self):
        script = CommandSequence('x', [Wait(1.0)], 'release')
        s = self.sim('cruise', script, armed=True, mode=4, sub_mode=3, height=10.0)
        s.run(2.8)
        self.assertEqual(script.state, 'waiting')
        s.run(0.5)
        self.assertEqual(script.state, 'running')

    def test_never_steady_fails(self):
        script = CommandSequence('x', [Wait(1.0)], 'release')
        s = self.cruise(script, 62, climb=0.8)
        self.assertEqual((script.state, s.f.state), ('failed', 'released'))

    def test_a_sequence_may_start_with_any_action(self):
        for actions in ([Wait(1.0)], [Mode(4, 3), Wait(1.0)], [Mode(4, 6)]):
            script = CommandSequence('x', actions, 'release')
            s = self.cruise(script, 3.5)
            self.assertIn(script.state, ('running', 'complete'), (actions, script.reason))

    def test_disarm_during_a_sequence_is_not_complete(self):
        for action in (Wait(5.0), Mode(4, 6, timeout=20.0)):
            script = CommandSequence('x', [action], 'release')
            s = self.cruise(script, 3.5)
            s.run(10, armed=False)
            self.assertEqual((script.state, s.f.state, s.f.reason), ('cancelled', 'released', 'PX4 disarmed'))

    def test_disarm_while_the_script_waits(self):
        script = CommandSequence('x', [Wait(5.0)], 'release')
        s = self.cruise(script, 1.0)
        s.run(1, armed=False)
        self.assertEqual((script.state, s.f.reason), ('cancelled', 'PX4 disarmed'))

    def test_disarm_before_a_landing_script_runs(self):
        script = load_script(TOOLKIT / 'vehicles' / 'F450' / 'commands' / 'hover_land.py')
        s = self.cruise(script, 1.0)
        self.assertEqual(script.state, 'waiting')
        s.run(1, armed=False)
        self.assertEqual((script.state, s.f.state, s.f.reason), ('cancelled', 'released', 'PX4 disarmed'))

    def test_disarm_in_the_climb_and_in_the_loiter(self):
        for state in ('climb', 'loiter'):
            s = self.sim(state, armed=True, mode=4, sub_mode=2, height=5.0)
            s.run(0.1)
            self.assertEqual(s.run(1, armed=False).reason, 'PX4 disarmed', state)

    def test_only_a_script_that_says_so_sees_the_disarm(self):
        s = load_script(TOOLKIT / 'vehicles' / 'F450' / 'commands' / 'hover_land.py')
        self.assertTrue(s.sees_disarm)
        sim = self.cruise(s, 3.5)
        self.assertEqual(s.state, 'running')
        sim.run(66)
        self.assertEqual(s.phase, 'land')
        self.assertTrue(sim.commands(SET_MODE, 1, *LAND))
        sim.run(1, sub_mode=6)
        f = sim.run(1, armed=False, sub_mode=3)
        self.assertEqual((s.state, f.reason), ('complete', pilot.COMPLETE))

    def test_hold_is_refused_before_the_flight(self):
        s = self.sim('check', CommandSequence('x', [Wait(1.0)], 'hold'))
        s.f.streaming = False
        s.f.vehicle.params = {'SYS_HITL': 1, 'MIS_TAKEOFF_ALT': 10.0}
        s.run(0.1)
        self.assertEqual(s.f.state, 'released')
        self.assertIn("'hold'", s.f.reason)

    def test_rc_input_is_refused(self):
        s = self.sim('check')
        s.f.streaming, s.f.rc_mode = False, True
        s.f.vehicle.params = {'SYS_HITL': 1, 'MIS_TAKEOFF_ALT': 10.0}
        s.run(0.1)
        self.assertIn('not supported', s.f.reason)

    def test_loiter_end_keeps_the_sticks_centred(self):
        script = CommandSequence('x', [Wait(1.0)], 'loiter')
        s = self.cruise(script, 5.0)
        self.assertEqual((script.state, s.f.state, s.f.sticks), ('complete', 'loiter', pilot.CENTRED))


class VehicleType(Case):
    def kind(self, text):
        (Path(self.folder) / 'vehicle.toml').write_text(text)
        return pilot.is_multirotor(argparse.Namespace(vehicle=self.folder))

    def test_names(self):
        self.assertTrue(self.kind('[vehicle]\ntype = "multirotor"\n'))
        self.assertFalse(self.kind('[vehicle]\ntype = "fixed-wing"\n'))
        self.assertFalse(self.kind('[vehicle]\nname = "x"\n'))

    def test_an_unknown_name_is_refused(self):
        with self.assertRaises(ValueError):
            self.kind('[vehicle]\ntype = "multirotr"\n')


class HoverCheck(unittest.TestCase):
    """vehicles/F450/checks/hover_check.py on made flights: 10 s takeoff, 68 s hover, 15 s landing."""

    @classmethod
    def setUpClass(cls):
        spec = importlib.util.spec_from_file_location('hover_check', TOOLKIT / 'vehicles' / 'F450' / 'checks' / 'hover_check.py')
        cls.check = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.check)

    def flight(self, hover_s=68.0):
        import numpy as np
        t_land, t_end = 10.0 + hover_s, 25.0 + hover_s
        t = np.arange(0.0, t_end + 2.0, 0.5)
        nav = np.where(t < 10.0, 17, np.where(t < t_land, 4, np.where(t < t_end, 18, 4)))
        status = dict(timestamp=t * 1e6, nav_state=nav, arming_state=np.where(t < t_end, 2, 1), failsafe=np.zeros(len(t), int),
                      latest_disarming_reason=np.where(t < t_end, 0, 6))
        tp = np.arange(0.0, t_end + 2.0, 0.01)
        h = np.interp(tp, [0.0, 4.0, 10.0, t_land, t_end - 2.0], [0.0, 0.0, 10.0, 10.0, 0.0])
        pos = dict(timestamp=tp * 1e6, x=np.zeros(len(tp)), y=np.zeros(len(tp)), z=-h)
        land = dict(timestamp=t * 1e6, landed=((t < 2.0) | (t >= t_end - 2.0)).astype(int))
        return copy.deepcopy((status, pos, land))

    def verdict(self, *f):
        return self.check.judge(*f)

    def test_a_good_flight(self):
        self.assertEqual(self.verdict(*self.flight())[:3], ('PASS', [], []))

    def fails(self, words, change, hover_s=68.0):
        s, p, l = self.flight(hover_s)
        change(s, p, l)
        verdict, problems, _, _ = self.verdict(s, p, l)
        self.assertEqual(verdict, 'FAIL')
        self.assertTrue(any(words in x for x in problems), problems)

    def at(self, data, t0, t1):
        return (data['timestamp'] >= t0 * 1e6) & (data['timestamp'] <= t1 * 1e6)

    def test_height(self):
        for dz in (-1.2, 1.2):
            self.fails('height left', lambda s, p, l: p['z'].__setitem__(self.at(p, 50, 50.5), -10.0 + dz))

    def test_horizontal(self):
        for c in 'xy':
            self.fails('horizontal', lambda s, p, l: p[c].__setitem__(self.at(p, 50, 50.5), 2.2))

    def test_short_hover(self):
        self.fails('less than 60 s', lambda s, p, l: None, hover_s=50.0)

    def test_interrupted_hover(self):
        self.fails('less than 60 s', lambda s, p, l: s['nav_state'].__setitem__(self.at(s, 40, 41), 2))

    def test_takeoff_by_another_mode(self):
        self.fails('AUTO_TAKEOFF', lambda s, p, l: s['nav_state'].__setitem__(self.at(s, 0, 9.5), 2))
        self.fails('AUTO_TAKEOFF', lambda s, p, l: s['nav_state'].__setitem__(self.at(s, 5, 6), 2))

    def test_failsafe(self):
        self.fails('failsafe', lambda s, p, l: s['failsafe'].__setitem__(self.at(s, 85, 86), 1))

    def test_no_landing(self):
        self.fails('AUTO_LAND', lambda s, p, l: s['nav_state'].__setitem__(s['nav_state'] == 18, 5))

    def test_forced_disarm(self):
        self.fails('disarmed for reason 4', lambda s, p, l: s['latest_disarming_reason'].__setitem__(s['latest_disarming_reason'] == 6, 4))

    def test_not_landed(self):
        self.fails('without reporting landed', lambda s, p, l: l['landed'].__setitem__(slice(None), 0))

    def test_never_disarmed(self):
        self.fails('did not disarm', lambda s, p, l: s['arming_state'].__setitem__(slice(None), 2))

    def test_the_loiter_after_the_disarm_is_no_hover(self):
        import numpy as np
        s, p, l = self.flight(hover_s=50.0)
        t = np.arange(78.0, 200.0, 0.5)
        for k, v in dict(nav_state=4, arming_state=1, failsafe=0, latest_disarming_reason=6).items():
            s[k] = np.r_[s[k], np.full(len(t), v)]
        s['timestamp'] = np.r_[s['timestamp'], t * 1e6]
        verdict, problems, _, _ = self.verdict(s, p, l)
        self.assertEqual(verdict, 'FAIL')
        self.assertTrue(any('less than 60 s' in x for x in problems), problems)

    def test_the_land_mode_after_the_disarm_is_no_landing(self):
        def change(s, p, l):
            s['nav_state'][s['nav_state'] == 18] = 5
            s['nav_state'][s['arming_state'] == 1] = 18
        self.fails('AUTO_LAND', change)

    def test_never_armed(self):
        self.fails('never armed', lambda s, p, l: s['arming_state'].__setitem__(slice(None), 1))

    def test_missing_evidence_is_not_a_pass(self):
        for i in range(3):
            f = list(self.flight())
            f[i] = None
            self.assertEqual(self.verdict(*f)[0], 'INSUFFICIENT_EVIDENCE')
        for t0, t1 in ((0.0, 0.6), (40.0, 41.0)):
            s, p, l = self.flight()
            p['z'][self.at(p, t0, t1)] = float('nan')
            self.assertEqual(self.verdict(s, p, l)[0], 'INSUFFICIENT_EVIDENCE')


if __name__ == '__main__':
    unittest.main()
