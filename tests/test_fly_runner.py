#!/usr/bin/env python3
"""Offline checks of tools/fly.py: a flight's PASS needs this run's own check result, and the runner never stops a
SITL FC instance it did not start. No PX4, simhost or flight controller is used.

    <python with pymavlink> -B tests/test_fly_runner.py
"""
import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest import mock

TOOLKIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLKIT / 'tools'))
import fly  # noqa: E402


def make_repo(root, check_code):
    """A vehicle repository with one recipe whose check is check_code (Python source)."""
    repo = root / 'repo'
    (repo / 'recipe' / 'firmware').mkdir(parents=True)
    (repo / 'sim2hitl.lock').write_text('{}')
    (repo / 'recipe' / 'firmware' / 'firmware.json').write_text(json.dumps({'embedded': {'board_id': 1}}))
    (repo / 'recipe' / 'params.json').write_text(json.dumps({'firmware_params': {'file': 'x'}, 'fc_owned': {'patterns': []}}))
    (repo / 'recipe' / 'hitl.json').write_text(json.dumps({'check': 'check.py'}))
    (repo / 'check.py').write_text(check_code)
    return repo


def args(repo, out, mode='sitl', instance=5):
    return argparse.Namespace(mode=mode, recipe=str(repo / 'recipe'), repo=str(repo), out=str(out), instance=instance,
                              vehicle='unused', config=[], at=[], link=None, baud=2000000, deploy='reuse',
                              reset_unmanaged=False, log_once=False, keep_state=False)


WRITE = "import json, sys\njson.dump({{'verdict': '{v}'}}, open(sys.argv[sys.argv.index('--out') + 1], 'w'))\n"


class CheckResult(unittest.TestCase):
    def verdict_of(self, check_code):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            repo = make_repo(root, check_code)
            run = fly.Run(args(repo, root / 'run'))
            ulog = root / 'run' / 'fc_log.ulg'
            ulog.write_bytes(b'')
            return run.check(ulog)

    def test_pass(self):
        r = self.verdict_of(WRITE.format(v='PASS'))
        self.assertEqual((r['verdict'], r['checker_exit']), ('PASS', 0))

    def test_no_result_is_an_error(self):
        r = self.verdict_of('import sys\nsys.exit(7)\n')
        self.assertEqual(r['verdict'], 'ERROR')

    def test_pass_with_a_failed_exit_is_an_error(self):
        r = self.verdict_of(WRITE.format(v='PASS') + 'sys.exit(7)\n')
        self.assertEqual(r['verdict'], 'ERROR')

    def test_fail_keeps_its_details(self):
        r = self.verdict_of(WRITE.format(v='FAIL') + 'sys.exit(1)\n')
        self.assertEqual((r['verdict'], r['checker_exit']), ('FAIL', 1))

    def test_an_earlier_result_cannot_be_reused(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            repo = make_repo(root, 'import sys\nsys.exit(7)\n')
            (root / 'run').mkdir()
            (root / 'run' / 'check.json').write_text(json.dumps({'verdict': 'PASS'}))
            with self.assertRaises(SystemExit):   # a used run folder is refused before anything runs
                fly.Run(args(repo, root / 'run'))


class Verdict(unittest.TestCase):
    GOOD = {'check': {'verdict': 'PASS', 'checker_exit': 0}, 'pilot_exit': 0, 'after_state': 'complete'}

    def test_pass(self):
        s = dict(self.GOOD, simhost_problems=fly.simhost_problems({'lockstep_waits_timed_out': 0, 'late_steps': 0}, 'sitl'))
        self.assertEqual(fly.verdict(s), 'PASS')

    def test_simhost_timing_fails_the_flight(self):
        for sim, mode in (({'lockstep_waits_timed_out': 1}, 'sitl'), ({'late_steps': 2, 'max_lateness_ms': 6.1}, 'hitl'),
                          (None, 'sitl'),
                          ({'late_steps': 0, 'max_actuator_gap_ms': 600.0}, 'hitl'),   # the FC's outputs stopped
                          ({'late_steps': 0}, 'hitl')):                                # a simhost that does not measure it
            s = dict(self.GOOD, simhost_problems=fly.simhost_problems(sim, mode))
            self.assertEqual(fly.verdict(s), 'FAIL', (sim, mode))


    def test_hitl_pass(self):
        s = dict(self.GOOD, simhost_problems=fly.simhost_problems({'late_steps': 0, 'max_actuator_gap_ms': 12.0}, 'hitl'))
        self.assertEqual(fly.verdict(s), 'PASS')


class Stopped(unittest.TestCase):
    """However a flight ends, the FC is still disarmed and recovered: a signal, a report nobody can read, a failing step."""
    def fly(self, in_the_air, mode='hitl', after=lambda run: None, pilot=None):
        """A HITL run without hardware: in_the_air(run) happens once the pilot flies. (what go() returned or raised, the
        closing steps that ran, the summary or None)"""
        before = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
        stdout = sys.stdout
        try:
            with tempfile.TemporaryDirectory() as d:
                root = Path(d)
                run = fly.Run(args(make_repo(root, ''), root / 'run', mode=mode))
                done = []
                run.keep_vehicle = lambda: {}
                run.prepare_hitl = lambda: {'identity': {}}
                run.start_simhost = lambda: None
                run.mavlink = lambda: object()
                run.start_pilot = lambda: in_the_air(run)
                if pilot is not None:
                    run.wait_pilot = lambda m: pilot
                run.force_disarm = lambda m: done.append('force disarm')
                run.recover_and_log = lambda: (done.append('recover'), None)
                after(run)
                try:
                    out = run.go()
                except OSError as e:
                    out = e
                summary = root / 'run' / 'summary.json'
                return out, done, json.loads(summary.read_text()) if summary.is_file() else None
        finally:
            sys.stdout = stdout
            for s, handler in before.items():
                signal.signal(s, handler)

    CLOSING = ['force disarm', 'recover']

    def test_a_signal(self):
        for number in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
            code, done, summary = self.fly(lambda run: os.kill(os.getpid(), number))
            self.assertEqual((code, done), (1, self.CLOSING), number)
            self.assertEqual((summary['interrupted'], summary['verdict']), (number.name, 'FAIL'))
            self.assertIn(number.name, summary['error'])

    def test_a_signal_with_nobody_reading_stdout(self):   # a closed terminal or pipe
        def gone(run):
            r, w = os.pipe()
            os.close(r)
            sys.stdout = os.fdopen(w, 'w')
            os.kill(os.getpid(), signal.SIGHUP)
        code, done, summary = self.fly(gone)
        self.assertEqual((code, done), (1, self.CLOSING))
        self.assertEqual((summary['interrupted'], summary['verdict']), ('SIGHUP', 'FAIL'))

    def test_a_run_folder_that_cannot_be_written(self):   # a full disk
        def full(run):
            run.out = run.out / 'missing'
            raise RuntimeError('in the air')
        _, done, _ = self.fly(full)
        self.assertEqual(done, self.CLOSING)

    def test_stopping_simhost_fails(self):
        def after(run):
            def stop():
                raise OSError('cannot stop')
            run.stop = stop
        _, done, summary = self.fly(lambda run: None, after=after, pilot=0)
        self.assertEqual(done, self.CLOSING)
        self.assertIn('cannot stop', summary['error_after'])

    def test_a_signal_after_the_pilot_ended_is_no_pass(self):
        def after(run):
            run.check = lambda ulog: {'verdict': 'PASS', 'checker_exit': 0}
            (run.out / 'pilot').mkdir()
            (run.out / 'pilot' / 'status.json').write_text('{"after_state": "complete"}')
            (run.out / 'simhost.log').write_text('simhost-summary: {"late_steps": 0, "max_actuator_gap_ms": 10.0}\n')
        _, _, summary = self.fly(lambda run: None, after=after, pilot=0)
        self.assertEqual(summary['verdict'], 'PASS')   # the same flight without the signal
        _, done, summary = self.fly(lambda run: os.kill(os.getpid(), signal.SIGTERM), after=after, pilot=0)
        self.assertEqual((done, summary['interrupted'], summary['verdict']), (self.CLOSING, 'SIGTERM', 'FAIL'))

    def test_a_signal_to_the_group_does_not_reach_the_tools(self):   # Ctrl-C while the deploy writes
        code = """
import os, signal, sys, time
from pathlib import Path
sys.path[:0] = sys.argv[1:3]
import fly, test_fly_runner as t
root = Path(sys.argv[3])
run = fly.Run(t.args(t.make_repo(root, ''), root / 'run', mode='hitl'))
signal.signal(signal.SIGINT, run.on_signal)
tool = "import os, time; open(os.environ['MARK'], 'w').close(); time.sleep(1); print('finished')"
r = run.sh([sys.executable, '-c', tool], check=False)
print('rc', r.returncode, r.stdout.strip(), run.interrupted)
"""
        with tempfile.TemporaryDirectory() as d:
            mark = Path(d) / 'mark'
            p = subprocess.Popen([sys.executable, '-B', '-c', code, str(TOOLKIT / 'tools'), str(TOOLKIT / 'tests'), d],
                                 stdout=subprocess.PIPE, text=True, start_new_session=True, env=dict(os.environ, MARK=str(mark)))
            wait_until(mark.exists)
            os.killpg(p.pid, signal.SIGINT)
            self.assertEqual(p.communicate(timeout=20)[0].splitlines()[-1], 'rc 0 finished SIGINT')

    def test_simhost_and_the_pilot_end_with_a_killed_runner(self):
        code = """
import subprocess, sys, time
sys.path.insert(0, sys.argv[1])
import fly
p = subprocess.Popen(['sleep', '60'], start_new_session=True, preexec_fn=fly.end_with_runner)
print(p.pid, flush=True)
time.sleep(60)
"""
        p = subprocess.Popen([sys.executable, '-B', '-c', code, str(TOOLKIT / 'tools')], stdout=subprocess.PIPE, text=True)
        child = int(p.stdout.readline())
        p.kill()
        p.wait()
        p.stdout.close()
        wait_until(lambda: not running(child))
        self.assertFalse(running(child))


def running(pid):
    try:
        return Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[0] != 'Z'
    except OSError:
        return False


def wait_until(condition, seconds=10):
    end = time.monotonic() + seconds
    while not condition() and time.monotonic() < end:
        time.sleep(0.02)


@unittest.skipUnless(shutil.which('cmake'), 'cmake is not installed')
class ForceDisarmAnswer(unittest.TestCase):
    """The relay passes every peer's traffic to every peer: only the FC's answer to the runner's own command counts."""
    ARM = fly.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM

    class Ack:
        def __init__(self, src, target, result=0, command=None):
            self.src, self.target_system, self.target_component = src, *target
            self.command, self.result = command or ForceDisarmAnswer.ARM, result

        def get_srcSystem(self):
            return self.src[0]

        def get_srcComponent(self):
            return self.src[1]

    def disarm(self, acks):
        """force_disarm against a link that answers with acks, in order. (its result, commands sent)"""
        sent = []

        class Port:
            def recv(self, n):
                raise BlockingIOError

        class Mav:
            def command_long_send(self, *a):
                sent.append(a)

        queue = list(acks)
        link = mock.Mock(target_system=1, target_component=1, source_system=254, source_component=191, port=Port(),
                         mav=Mav())
        link.recv_match = lambda **kw: queue.pop(0) if queue else None
        with tempfile.TemporaryDirectory() as d:
            run = fly.Run(args(make_repo(Path(d), ''), Path(d) / 'run', mode='hitl'))
            return run.force_disarm(link), len(sent)

    def test_the_answer_to_the_pilot_is_not_taken(self):
        result, sent = self.disarm([self.Ack((1, 1), (255, 0), result=4), self.Ack((1, 1), (254, 191), result=0)])
        self.assertEqual((result, sent), (0, 1))   # the runner's own answer, without sending the command again

    def test_an_answer_from_another_component_is_not_taken(self):
        result, _ = self.disarm([self.Ack((255, 190), (254, 191), result=4), self.Ack((1, 1), (254, 191), result=0)])
        self.assertEqual(result, 0)

    def test_an_answer_without_a_receiver_is_taken(self):   # MAVLink 1, or an FC that leaves the fields empty
        self.assertEqual(self.disarm([self.Ack((1, 1), (0, 0), result=0)]), (0, 1))

    def test_no_answer_to_the_runner(self):
        result, sent = self.disarm([self.Ack((1, 1), (255, 0))] * 3)
        self.assertEqual((result, sent), (None, 5))


class SimhostBuild(unittest.TestCase):
    """What flies is what is checked out: simhost is built when its sources changed, and only then."""
    def test_build(self):
        with tempfile.TemporaryDirectory() as d:
            src, build = Path(d) / 'src', Path(d) / 'build'
            src.mkdir()
            lists = src / 'CMakeLists.txt'
            lists.write_text('cmake_minimum_required(VERSION 3.16)\nproject(t NONE)\n'
                             'add_custom_command(OUTPUT ${CMAKE_BINARY_DIR}/simhost COMMAND ${CMAKE_COMMAND} -E copy '
                             '${CMAKE_SOURCE_DIR}/main.cpp ${CMAKE_BINARY_DIR}/simhost DEPENDS ${CMAKE_SOURCE_DIR}/main.cpp)\n'
                             'add_custom_target(all_of_it ALL DEPENDS ${CMAKE_BINARY_DIR}/simhost)\n')
            (src / 'main.cpp').write_text('old')
            subprocess.run(['cmake', '-S', str(src), '-B', str(build)], check=True, capture_output=True)
            simhost = build / 'simhost'
            with mock.patch.object(fly, 'SIMHOST', simhost):
                self.assertIsNone(fly.build_simhost())
                time.sleep(0.05)
                (src / 'main.cpp').write_text('new')
                self.assertIsNone(fly.build_simhost())
                self.assertEqual(simhost.read_text(), 'new')
                lists.write_text(lists.read_text() + '# a comment\n')    # nothing to compile: never a refusal
                (src / 'main.cpp.orig').write_text('an editor backup')
                self.assertIsNone(fly.build_simhost())
                (src / 'main.cpp').unlink()
                self.assertTrue(fly.build_simhost())                      # cannot be built: a reason, so no flight


class SitlInstance(unittest.TestCase):
    def test_a_running_instance_is_refused_and_not_stopped(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            repo = make_repo(root, '')
            run = fly.Run(args(repo, root / 'run'))
            calls = []

            def sh(cmd, **_):
                calls.append([str(c) for c in cmd])
                return subprocess.CompletedProcess(cmd, 1, '', 'SITL FC instance 5 is running (supervisor 123): stop it first')
            run.sh = sh
            with self.assertRaises(RuntimeError):
                run.prepare_sitl()
            self.assertFalse(run.started_sitl)
            self.assertFalse(any('stop' in c for c in calls), calls)
            self.assertIn('--fresh', calls[0])

    def test_no_earlier_log_after_a_failed_start(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            repo = make_repo(root, '')
            run = fly.Run(args(repo, root / 'run'))
            old = root / 'old.ulg'
            old.write_bytes(b'an earlier flight')
            run.sh = lambda cmd, **_: subprocess.CompletedProcess(cmd, 1, '', 'sitl_fc start: refused')
            run.sitl_logs = lambda: {old}
            with self.assertRaises(RuntimeError):
                run.prepare_sitl()
            self.assertIsNone(run.sitl_log())   # the earlier log is not taken for this run
            self.assertFalse((root / 'run' / 'fc_log.ulg').exists())


class HitlAfterDeploy(unittest.TestCase):
    def test_an_image_built_by_the_deploy_is_the_one_checked(self):
        """deploy --flash may build first (a new firmware.json): the FC check must compare with that, not the old one."""
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            repo = make_repo(root, '')
            info = repo / 'recipe' / 'firmware' / 'firmware.json'
            git = 'a' * 40
            info.write_text(json.dumps({'embedded': {'board_id': 1, 'git_hash': git},
                                        'outputs': {'firmware': {'sha256': 'old'}}}))
            run = fly.Run(args(repo, root / 'run', mode='hitl', instance=None))
            run.a.link, run.a.deploy = 'fake', 'flash'
            boards = root / 'boards'
            boards.mkdir()

            def sh(cmd, **_):   # the deploy builds (a new image) and flashes it, as tools/deploy.py --flash does
                info.write_text(json.dumps({'embedded': {'board_id': 1, 'git_hash': git},
                                            'outputs': {'firmware': {'sha256': 'new'}}}))
                (boards / '7.json').write_text(json.dumps({'uid': 7, 'image_sha256': 'new'}))
                return subprocess.CompletedProcess(cmd, 0, json.dumps({'verdict': 'PASS'}) + '\n', '')

            class FakeFC:
                def __init__(self, *_): pass
                def connect(self): return self
                def identity(self): return {'uid': 7, 'armed': False, 'git_hash_prefix': git[:10], 'board_version': 1}
                def get(self, name): return 1
                def logs(self): return {}
                def close(self): pass
            run.sh = sh
            saved = fly.FC, fly.BOARDS
            fly.FC, fly.BOARDS = FakeFC, boards
            try:
                ready = run.prepare_hitl()
            finally:
                fly.FC, fly.BOARDS = saved
            self.assertEqual(ready['board_record']['image_sha256'], 'new')


if __name__ == '__main__':
    unittest.main(verbosity=2)
