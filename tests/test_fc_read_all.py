#!/usr/bin/env python3
"""Offline checks of tools/fc.py FC.read_all: a read during which PX4's set of used parameters changes (a module that
starts late after a reboot marks a parameter used, so the count grows and the indices after it shift) is read again;
other incomplete reads are not. No flight controller is used: a fake answers the list, index and name requests from a
table of parameters, the way PX4 does (the used ones indexed in name order, the count with every message).

    <python with pymavlink> -B tests/test_fc_read_all.py
"""
import sys
import types
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import fc as F  # noqa: E402

mav = F.mav
NAMES = [f'P{i:02d}' for i in range(20)]
REAL32 = mav.MAV_PARAM_TYPE_REAL32


class FakePX4(F.FC):
    """Answers PARAM_REQUEST_LIST, PARAM_REQUEST_READ and AUTOPILOT_VERSION. `unused` start unused; `becomes_used`
    lists (read, n, name): after the n-th PARAM_VALUE sent since the read-th list request, `name` becomes used (as a
    starting module makes it). `value_changes` lists (read, n, name, value) the same way."""

    def __init__(self, unused=(), becomes_used=(), value_changes=()):
        super().__init__('/dev/null')
        self.target, self.m, self.mav = (1, 1), self, self
        self.values = {n: float(i) for i, n in enumerate(NAMES)}
        self.used = set(NAMES) - set(unused)
        self.becomes_used, self.value_changes = list(becomes_used), list(value_changes)
        self.queue, self.listing, self.sent, self.lists = [], None, 0, 0   # sent: since the last list request
        self.packer = mav.MAVLink(None, srcSystem=1, srcComponent=1)

    # -- what PX4 holds --
    def table(self):
        return sorted(self.used)

    def value_message(self, name):
        table = self.table()
        index = table.index(name) if name in self.used else 0xFFFF
        msg = mav.MAVLink_param_value_message(name.encode(), self.values[name], REAL32, len(table), index)
        msg.pack(self.packer)
        return msg

    def after_send(self):
        self.sent += 1
        for _, _, name in [e for e in self.becomes_used if e[:2] == (self.lists, self.sent)]:
            self.used.add(name)
        for _, _, name, value in [e for e in self.value_changes if e[:2] == (self.lists, self.sent)]:
            self.values[name] = value

    # -- requests --
    def command_long_send(self, *args):
        self.queue.append(types.SimpleNamespace(get_type=lambda: 'AUTOPILOT_VERSION'))

    def param_request_list_send(self, *target):
        self.listing, self.lists, self.sent = 0, self.lists + 1, 0

    def param_request_read_send(self, system, component, name, index):
        table = self.table()
        if index >= 0:
            if index < len(table):
                self.queue.append(self.value_message(table[index]))
        elif name.decode() in self.values:
            self.queue.append(self.value_message(name.decode()))

    # -- the link --
    def wait(self, match, timeout, any_source=False):
        end = F.time.monotonic() + timeout
        while True:
            if self.queue:
                msg = self.queue.pop(0)
            elif self.listing is not None and self.listing < len(self.table()):
                msg = self.value_message(self.table()[self.listing])   # PX4 lists up to the count it has now
                self.listing += 1
            else:
                self.listing = None
                if F.time.monotonic() >= end:
                    return None
                F.time.sleep(0.005)
                continue
            if msg.get_type() == 'PARAM_VALUE':
                self.after_send()
            if match(msg):
                return msg


class ReadAll(unittest.TestCase):
    def setUp(self):
        self.saved = F.version_of, F.PARAM_QUIET_S, F.PARAM_READ_SETTLE_S
        F.version_of = lambda msg: {'uid': 7}
        F.PARAM_QUIET_S, F.PARAM_READ_SETTLE_S = 0.05, 0.05

    def tearDown(self):
        F.version_of, F.PARAM_QUIET_S, F.PARAM_READ_SETTLE_S = self.saved

    def read(self, fc):
        return fc.read_all(NAMES)

    def test_a_stable_set_is_read_once(self):
        fc = FakePX4(unused=['P05'])
        rb = self.read(fc)
        self.assertTrue(rb['complete'])
        self.assertEqual((rb['reads'], rb['earlier_reads'], fc.lists), (1, [], 1))
        self.assertEqual(rb['param_count_used'], 19)
        self.assertEqual({p['name'] for p in rb['parameters']}, set(NAMES))   # P05 read by name, index -1

    def test_a_parameter_used_during_the_read_is_read_again(self):
        """The case of 2026-12-05: the count grew during the read and the indices after the new one shifted."""
        fc = FakePX4(unused=['P05'], becomes_used=[(1, 10, 'P05')])
        rb = self.read(fc)
        self.assertTrue(rb['complete'], rb['consistency'])
        self.assertEqual((rb['reads'], fc.lists), (2, 2))
        first = rb['earlier_reads'][0]
        self.assertIn('count changed', [p['problem'] for p in first['set_changed']])
        self.assertEqual(rb['param_count_used'], 20)
        self.assertEqual({p['name']: p['index'] for p in rb['parameters']}['P05'], 5)

    def test_the_same_read_without_the_second_is_incomplete(self):
        """What a single read gives in that case: the proof's INCOMPLETE of 2026-12-05."""
        fc = FakePX4(unused=['P05'], becomes_used=[(1, 10, 'P05')])
        rb = fc._read_all_once(NAMES)
        self.assertFalse(rb['complete'])
        self.assertIn('count changed', [p['problem'] for p in rb['consistency']])

    def test_a_set_that_keeps_changing_ends_after_the_last_read(self):
        fc = FakePX4(unused=['P03', 'P05', 'P07'], becomes_used=[(1, 10, 'P03'), (2, 10, 'P05'), (3, 10, 'P07')])
        rb = self.read(fc)
        self.assertEqual(rb['reads'], F.PARAM_READ_TRIES)
        self.assertEqual(len(rb['earlier_reads']), F.PARAM_READ_TRIES - 1)
        self.assertFalse(rb['complete'])   # reported as it is: the check says INCOMPLETE

    def test_a_value_changed_during_the_read_is_not_read_again(self):
        """Not a change of the set (e.g. QGC wrote a value): reported once, as before."""
        fc = FakePX4(value_changes=[(1, 1, 'P02', 42.0)])   # after P00, before P02 is listed
        fc.queue.append(fc.value_message('P02'))   # an answer with the old value comes first
        rb = self.read(fc)
        self.assertFalse(rb['complete'])
        self.assertEqual((rb['reads'], fc.lists), (1, 1))
        self.assertEqual([p['problem'] for p in rb['consistency']], ['value changed'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
