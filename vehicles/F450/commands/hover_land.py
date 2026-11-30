"""F450: after PX4's takeoff, hold the hover (AUTO_LOITER) for HOVER_S seconds, then PX4's land mode until PX4 disarms.

A reacting script (docs/pilot.md): it ends when PX4 has disarmed itself on the ground, which a sequence cannot wait for.
"""
HOVER_S = 65.0          # the check judges 60 s of it
LAND_TIMEOUT_S = 60.0
AUTO_LOITER, AUTO_LAND = (4, 3), (4, 6)


class HoverLand:
    finish = 'release'
    sees_disarm = True          # the pilot lets it watch PX4's disarm (docs/pilot.md, Multirotors)

    def __init__(self):
        self.phase = 'hover'
        self.since = None
        self.next_command = 0.0
        self.land_seen = False

    def begin(self):
        self.state = 'running'

    def cancel(self, reason):
        if self.state in ('waiting', 'running'):
            self.state, self.reason = 'cancelled', reason

    def fail(self, flight, reason):
        self.state, self.reason = 'failed', reason
        flight.release(reason)

    def tick(self, flight, now):
        v = flight.vehicle
        mode = (v.mode, v.sub_mode)
        if self.since is None:
            self.since = now
        if self.phase == 'hover':
            if not v.armed or mode != AUTO_LOITER:
                self.fail(flight, f'left the hover: armed {v.armed}, mode {mode}')
            elif now - self.since >= HOVER_S:
                self.phase, self.since, self.index = 'land', now, 1
            return
        self.land_seen = self.land_seen or mode == AUTO_LAND
        if not v.armed:                                          # PX4 landed and disarmed itself
            # At the disarm PX4 leaves AUTO_LAND for AUTO_LOITER by itself (seen in the first SITL flight, 2026-12-01:
            # nav_state 18 -> 4 in the same vehicle_status sample as the disarm), so either mode may show here.
            if not self.land_seen or mode not in (AUTO_LAND, AUTO_LOITER):
                self.fail(flight, f'disarmed outside the landing (mode {mode})')
            else:
                self.state = 'complete'
                flight.release('command script complete')        # pilot.COMPLETE: the pilot's exit 0
            return
        if mode != AUTO_LAND and now >= self.next_command and now - self.since < 8.0:
            self.next_command = now + 1.0
            flight.command(flight.mode_command_id, 1, *AUTO_LAND)
        elif mode not in (AUTO_LOITER, AUTO_LAND) or (mode != AUTO_LAND and now - self.since >= 8.0):
            self.fail(flight, f'the land mode was not entered or was left (mode {mode})')
        elif now - self.since > LAND_TIMEOUT_S:
            self.fail(flight, f'PX4 did not disarm within {LAND_TIMEOUT_S:.0f} s of the landing')


def make_script():
    return HoverLand()
