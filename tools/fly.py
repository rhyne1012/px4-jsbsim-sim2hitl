#!/usr/bin/env python3
"""Fly a deploy recipe of a vehicle repository: SITL (the recipe's SITL FC, lockstep) or HITL (the flight controller).

    <python with pymavlink> tools/fly.py sitl <recipe> --vehicle <vehicle folder> [--config C.toml]... --instance N
    <python with pymavlink> tools/fly.py hitl <recipe> --vehicle <vehicle folder> [--config C.toml]... \
        --link /dev/serial/by-id/<the FC> [--deploy reuse|flash|none]

The recipe's hitl.json says what to fly (docs/recipes.md): "after" (the command script), "check" (the program that
judges the flight's ULog), "climb_bank", "flight_timeout" (seconds of flight: wall time in HITL, simulated time
in SITL; 900 by default, plus 300 for the takeoff). The vehicle folder is simhost's (its vehicle.toml carries the
pilot's [pilot] numbers). Steps:

  0. The inputs are kept: the vehicle folder and the configuration files are copied into the run folder (what flew),
     and when the vehicle repository or the toolkit has uncommitted changes, their diff and the untracked files are
     saved there as well. Each run needs its own empty run folder.
  1. The FC.
     SITL: tools/sitl_fc.py start (the recipe's parameters, boot file and logger topics are written at every start),
     from a fresh instance folder unless --keep-state, so PX4's clock starts with simhost's and no earlier run's
     stored parameters carry over. An instance that is running belongs to someone else: the runner refuses it, and
     it stops only the instance it started.
     HITL: tools/deploy.py (--deploy reuse: the FC must already run the recipe's image, proven by the board record of
     its last flash; every parameter is read and checked, what differs is written, the FC rebooted and checked
     again). Then the FC is read on its own port: identity as the recipe's, the board record naming the recipe's
     image, disarmed, SYS_HITL 1, and the newest log before the flight.
  2. simhost: SITL on the instance's UDP links in lockstep with the simulated clock and the pilot's gate; HITL on the
     serial port in real time. Its MAVLink relay (SITL 14600+2N, HITL 14591) serves the pilot (14601+2N, HITL 14593)
     and this runner.
  3. The pilot (tools/pilot.py takeoff) with the command script. When the script reports complete or failed in the
     pilot's status.json, the pilot is told to stop; while simhost still runs, a force disarm (PX4 logs the disarm; a
     lockstep PX4 without sensor data would stand still); SITL: simhost runs on until PX4's logger has closed the log
     (it has not grown for 1 s while simulated time went on, at most 15 s); then simhost stops.
  4. HITL: the standard recover on the serial port (disarm, reboot, SYS_HITL 1 again), then the newest log, which must
     be newer than the newest before the flight. SITL: only a log file that appeared after simhost started counts.
  5. The check on that ULog: <python> -B <repo>/<check> <ulog> --out <check.json>, which writes {"verdict": ...}.

SIGINT, SIGTERM and SIGHUP, sent to the runner or to its process group (Ctrl-C, a closed terminal), do not end it: it
notes them, and the flight stops at the next look and goes on to the force disarm, steps 4 and 5 and the summary, with
the verdict FAIL. What it starts runs in sessions of its own, so a deploy that is writing is let finish (a signal sent to
the deploy itself still ends it; its board record then says unconfirmed). Reports that cannot be written (nobody reads
stdout any more, a full disk) are dropped and stop nothing. A killed runner (SIGKILL) does none of this: the flight
controller stays as it is, and simhost and the pilot end too (the pilot about 10 s later in lockstep).

simhost is built before the flight when its sources changed (cmake decides; nothing to do otherwise).

PASS needs a check result written by this run with verdict PASS and the check's exit 0, the pilot's exit 0 and the
script's after_state complete. simhost's own summary (simulated time, lockstep waits that timed out and when the first
one did, late steps, the real-time priority it got, the longest gap in the FC's actuator outputs while armed) is in
summary.json "simhost". Everything lands in --out (default
~/.cache/px4-jsbsim-sim2hitl/v2/runs/<UTC>_<sitl|hitl>_<repo>_<recipe>/): events.json, summary.json, simhost.csv,
the pilot's folder, the FC log and the check.
"""
import argparse
import ctypes
import fcntl
import hashlib
import json
import os
import re
import shutil
import signal
import struct
import subprocess
import sys
import time
import tomllib
from pathlib import Path

TOOLKIT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TOOLKIT / 'tools'))
from pymavlink import mavutil  # noqa: E402
from deploy import BOARDS  # noqa: E402
from fc import FC, FORCE_DISARM  # noqa: E402
from recipe import Recipe  # noqa: E402
from simhost_args import simhost_vehicle_args  # noqa: E402
from paths import cache  # noqa: E402

CACHE = cache()
SIMHOST = TOOLKIT / 'build' / 'simhost' / 'simhost'
# HITL: the longest time without actuator outputs while armed (PX4 sends them at 200 Hz). A longer gap means the physics
# flew on frozen outputs. Only a lost stream, not a quality limit: proposed, a person sets it.
ACTUATOR_GAP_LIMIT_MS = 500.0
# How often the flight loop looks at the pilot, simhost and the clock (wall time; in lockstep at 25x real time 0.5 s of
# simulated time). It used to wake for every message of the relay, some 3000 a second in lockstep.
TICK_S = 0.02


def ports(mode, instance):
    """(relay, pilot) UDP ports: HITL 14591/14593; SITL 14600+2N/14601+2N, so SITL instances can fly side by side."""
    return (14591, 14593) if mode == 'hitl' else (14600 + 2 * instance, 14601 + 2 * instance)


def git_state(path):
    head = subprocess.run(['git', '-C', str(path), 'rev-parse', 'HEAD'], capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(['git', '-C', str(path), 'status', '--porcelain'], capture_output=True, text=True).stdout.strip()
    return {'commit': head or None, 'dirty': bool(dirty)}


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


UNTRACKED_COPY_MAX = 256 * 1024   # untracked files up to this size are copied into the run folder; larger: hash only


def keep_changes(path, out, name):
    """The state of a git checkout, and its uncommitted changes kept in the run folder: the diff of the tracked files
    (<name>_changes.patch) and the untracked files (<name>_untracked/, small ones copied, every one hashed)."""
    state = git_state(path)
    if not state['dirty']:
        return state
    diff = subprocess.run(['git', '-C', str(path), 'diff', 'HEAD', '--binary'], capture_output=True).stdout
    (out / f'{name}_changes.patch').write_bytes(diff)
    listed = subprocess.run(['git', '-C', str(path), 'ls-files', '--others', '--exclude-standard', '-z'],
                            capture_output=True).stdout.split(b'\0')
    untracked = []
    for rel in filter(None, listed):
        rel = rel.decode(errors='replace')
        f = Path(path) / rel
        if not f.is_file():
            continue
        entry = {'path': rel, 'size': f.stat().st_size, 'sha256': sha256(f)}
        if entry['size'] <= UNTRACKED_COPY_MAX:
            dst = out / f'{name}_untracked' / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(f, dst)
            entry['copied'] = True
        untracked.append(entry)
    state.update(changes=f'{name}_changes.patch', changes_sha256=hashlib.sha256(diff).hexdigest(), untracked=untracked)
    return state


def simhost_problems(sim, mode):
    """A flight is evidence only if simhost kept time: in lockstep (SITL) no wait may have timed out, in real time
    (HITL) no step may have been late and the FC's actuator outputs may not have stopped while armed."""
    if sim is None:
        return ['no simhost summary']
    out = [f'{sim["lockstep_waits_timed_out"]} lockstep waits timed out'] if sim.get('lockstep_waits_timed_out') else []
    if mode == 'hitl' and sim.get('late_steps'):
        out.append(f'{sim["late_steps"]} late steps (max lateness {sim.get("max_lateness_ms")} ms)')
    if mode == 'hitl':
        gap = sim.get('max_actuator_gap_ms')
        if gap is None:
            out.append('simhost reports no actuator gap: build it again')
        elif gap > ACTUATOR_GAP_LIMIT_MS:
            out.append(f'no actuator outputs from the FC for {gap:.0f} ms while armed (limit {ACTUATOR_GAP_LIMIT_MS:.0f} ms)')
    return out


def verdict(summary):
    ok = (not summary.get('simhost_problems') and summary['check'].get('verdict') == 'PASS'
          and summary['check'].get('checker_exit') == 0 and summary.get('pilot_exit') == 0
          and summary.get('after_state') == 'complete' and 'error' not in summary and 'error_after' not in summary
          and not summary.get('interrupted'))
    return 'PASS' if ok else 'FAIL'


def build_simhost():
    """Bring simhost up to date with its sources, so that what flies is what is checked out. The build itself decides what
    is current: file times alone cannot (a file that is not compiled). Why it failed, or None."""
    with open(SIMHOST.parent / 'fly.lock', 'w') as lock:   # runs side by side: one build at a time
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            r = subprocess.run(['cmake', '--build', str(SIMHOST.parent)], capture_output=True, text=True)
        except OSError as e:
            return str(e)
    return None if r.returncode == 0 else (r.stdout + r.stderr).strip()[-600:]


LIBC = ctypes.CDLL(None)


def discard(m):
    """Drop, unread, what the relay has sent the runner: the flight loop reads none of it, and parsing every message cost
    the runner about as much CPU as simhost. A datagram holds whole messages, so nothing half-read is left behind."""
    while True:
        try:
            if not m.port.recv(65536):
                return
        except OSError:   # nothing left (BlockingIOError), or the relay has gone away
            return


def answers_runner(m, ack):
    """A COMMAND_ACK the FC sent to this runner. The relay passes every peer's traffic to every peer, so an answer to the
    pilot's or a ground station's command reaches the runner too. It must come from the FC, and when it names its
    receiver (MAVLink 2's target fields, which PX4 fills with the command's sender) that must be the runner."""
    if (ack.get_srcSystem(), ack.get_srcComponent()) != (m.target_system, m.target_component):
        return False
    target = (getattr(ack, 'target_system', 0), getattr(ack, 'target_component', 0))
    return target == (0, 0) or target == (m.source_system, m.source_component)


def end_with_runner():
    """In simhost and the pilot before they start: SIGTERM when the runner is gone (prctl PR_SET_PDEATHSIG, Linux). In
    sessions of their own they would outlive a killed runner and fly on with nobody watching."""
    LIBC.prctl(1, signal.SIGTERM)


class Run:
    def __init__(self, a):
        self.a = a
        self.recipe = Recipe(a.recipe, a.repo)
        self.repo = self.recipe.repo
        self.hitl = self.recipe.hitl
        stamp = time.strftime('%Y%m%d-%H%M%S', time.gmtime())
        self.out = Path(a.out) if a.out else CACHE / 'runs' / f'{stamp}_{a.mode}_{self.repo.name}_{self.recipe.name}'
        if self.out.exists() and any(self.out.iterdir()):
            raise SystemExit(f'{self.out} is not empty: every run needs a folder of its own (nothing of an earlier run '
                             'may be taken for this one)')
        self.out.mkdir(parents=True, exist_ok=True)
        self.started_sitl = False
        self.relay, self.pilot_port = ports(a.mode, a.instance)
        self.events, self.procs = [], {}
        self.t0 = time.monotonic()
        self.py = sys.executable
        self.newest_before = None
        self.logs_seen = set()
        self.interrupted = None   # the signal that asked the runner to stop
        self.simhost_sha256 = None

    def on_signal(self, number, _frame):
        self.interrupted = self.interrupted or signal.Signals(number).name

    def stop_if_asked(self):
        if self.interrupted:
            raise RuntimeError(f'stopped by {self.interrupted}')

    def event(self, what, **data):
        """Report an event. It never raises: a report that cannot be written (the terminal or the reader of stdout is gone,
        the disk is full) must not keep the force disarm or the recover from running."""
        row = {'wall_s': round(time.monotonic() - self.t0, 2), 'event': what, **data}
        self.events.append(row)
        try:
            print(json.dumps(row, default=str), flush=True)
        except (OSError, ValueError):
            sys.stdout = open(os.devnull, 'w')   # also for what the libraries print
        try:
            (self.out / 'events.json').write_text(json.dumps(self.events, indent=1, default=str) + '\n')
        except OSError:
            pass

    def sh(self, cmd, timeout=1800, check=True, log=None):
        self.event('run', cmd=' '.join(map(str, cmd)))
        r = subprocess.run(list(map(str, cmd)), capture_output=True, text=True, timeout=timeout, start_new_session=True)
        if log:
            with open(self.out / log, 'a') as f:
                f.write(r.stdout + r.stderr)
        if check and r.returncode:
            raise RuntimeError(f'{Path(str(cmd[2] if len(cmd) > 2 else cmd[0])).name}: exit {r.returncode}: '
                               f'{(r.stdout + r.stderr).strip()[-600:]}')
        return r

    def last_json(self, r):
        lines = [x for x in r.stdout.splitlines() if x.startswith('{')]
        return json.loads(lines[-1]) if lines else {'exit_code': r.returncode, 'output': (r.stdout + r.stderr)[-400:]}

    def script(self):
        """The command script of hitl.json "after": a path in the repository, or a name in its commands folder
        (sim2hitl.lock "commands", default commands/)."""
        after = self.hitl.get('after')
        if not after:
            return None
        if after.endswith('.py'):
            return self.repo / after
        lock = self.repo / 'sim2hitl.lock'
        folder = (json.loads(lock.read_text()).get('commands') if lock.is_file() else None) or 'commands'
        path = self.repo / folder / f'{after}.py'
        if not path.is_file():
            raise RuntimeError(f'command script {after}: no {path}')
        return path

    # -- 1. the FC -----------------------------------------------------------------------------------------------------
    def sitl_fc(self, *words, check=True):
        r = self.sh([self.py, '-B', TOOLKIT / 'tools' / 'sitl_fc.py', *words], timeout=600, check=check, log='sitl_fc.log')
        return self.last_json(r)

    def sitl_logs(self):
        return set((CACHE / 'sitl_fc' / 'instances' / str(self.a.instance) / 'log').glob('*/*.ulg'))

    def prepare_sitl(self):
        """Start the recipe's SITL FC on the instance; never stop one this run did not start (a running instance
        belongs to someone else and makes sitl_fc.py start refuse)."""
        start = ['start', '--recipe', self.recipe.dir, '--repo', self.repo, '--instance', self.a.instance,
                 *([] if self.a.keep_state else ['--fresh'])]
        r = self.sh([self.py, '-B', TOOLKIT / 'tools' / 'sitl_fc.py', *start], timeout=600, check=False, log='sitl_fc.log')
        if r.returncode and ('no SITL FC build' in r.stderr + r.stdout or 'is stale' in r.stderr + r.stdout):
            self.event('sitl fc build', **self.sitl_fc('build', '--recipe', self.recipe.dir, '--repo', self.repo))
            r = self.sh([self.py, '-B', TOOLKIT / 'tools' / 'sitl_fc.py', *start], timeout=600, check=False, log='sitl_fc.log')
        if r.returncode:
            raise RuntimeError(f'sitl_fc start: {(r.stdout + r.stderr).strip()[-600:]}')
        self.started_sitl = True
        started = self.last_json(r)
        self.event('sitl fc started', **{k: v for k, v in started.items() if k != 'simhost'})
        self.logs_seen = self.sitl_logs()
        folder = Path(started.get('folder', CACHE / 'sitl_fc' / 'instances' / str(self.a.instance)))
        fc = {'instance': self.a.instance, 'fresh': not self.a.keep_state, 'git_hash': started.get('git_hash')}
        info = folder / 'sitl_fc.json'
        if info.is_file():
            build_json = json.loads(info.read_text()).get('build')
            if build_json and Path(build_json).is_file():
                b = json.loads(Path(build_json).read_text())
                fc.update(git_hash=b['px4']['git_hash'], binary_sha256=b['binary']['sha256'],
                          parameters_sha256=b['parameters']['sha256'], patches=b['patches'],
                          modules={name: hashlib.sha256(json.dumps(files, sort_keys=True).encode()).hexdigest()
                                   for name, files in b['modules'].items()})
        for name in ('rcS', 'recipe/params.json'):
            if (folder / name).is_file():
                fc[name.replace('/', '_') + '_sha256'] = sha256(folder / name)
        return fc

    def prepare_hitl(self):
        if self.recipe.params.get('role') == 'flight':
            raise RuntimeError('a flight recipe: tools/fly.py flies simulated flights only (HITL), never a real one')
        if self.a.deploy != 'none':
            r = self.sh([self.py, '-B', TOOLKIT / 'tools' / 'deploy.py', self.recipe.dir, '--repo', self.repo,
                         '--link', self.a.link, '--' + self.a.deploy, *(['--reset-unmanaged'] if self.a.reset_unmanaged else [])],
                        timeout=3600, check=False, log='deploy.log')
            result = self.last_json(r)
            self.event('deploy', **result)
            if result.get('verdict') != 'PASS':
                raise RuntimeError(f'deploy {result.get("verdict")}: {result.get("error")}')
        else:   # nothing is written, but the FC must still hold the recipe: deploy's read-only plan
            r = self.sh([self.py, '-B', TOOLKIT / 'tools' / 'deploy.py', self.recipe.dir, '--repo', self.repo,
                         '--link', self.a.link], timeout=1800, check=False, log='deploy.log')
            result = self.last_json(r)
            plan = {}
            if result.get('report') and Path(result['report']).is_file():
                plan = next((s for s in json.loads(Path(result['report']).read_text())['steps'] if s['step'] == 'plan'), {})
            sd_differ = [p for p, v in (plan.get('sd') or {}).items() if v.get('fc') != v.get('recipe')]
            problems = ([] if plan.get('check_verdict') == 'PASS' else [f'parameters {plan.get("check_verdict")}'])
            problems += [f'not reusable: {x}' for x in plan.get('reuse_problems') or []]
            problems += [f'SD file {p} differs' for p in sd_differ]
            self.event('deploy', verdict='PASS' if not problems else 'FAIL', mode='none (plan only)',
                       report=result.get('report'), problems=problems)
            if not problems and result.get('verdict') != 'PLAN':
                problems.append(f'deploy plan {result.get("verdict")}: {result.get("error")}')
            if problems:
                raise RuntimeError('--deploy none, but the FC does not hold the recipe: ' + '; '.join(problems))
        self.recipe = Recipe(self.recipe.dir, self.repo)   # the deploy may have built the image: firmware.json is new
        fc = FC(self.a.link).connect()
        try:
            ident = fc.identity()
            hitl = fc.get('SYS_HITL')
            logs = fc.logs()
            self.newest_before = max(logs) if logs else -1
        finally:
            fc.close()
        e = self.recipe.firmware_info.get('embedded') or {}
        problems = []
        image = ((self.recipe.firmware_info.get('outputs') or {}).get('firmware') or {}).get('sha256')
        board = BOARDS / f'{ident.get("uid")}.json'
        record = json.loads(board.read_text()) if board.is_file() else {}
        if record.get('image_sha256') != image:   # the identity does not tell modules apart: the flash record does
            problems.append(f'board {ident.get("uid")} is not recorded as running this recipe\'s image '
                            f'(last flash: {record.get("recipe")} {str(record.get("image_sha256"))[:12]}); deploy with --flash')
        if ident.get('armed') is not False:
            problems.append('armed')
        if hitl != 1:
            problems.append(f'SYS_HITL {hitl}')
        if ident.get('git_hash_prefix') != e.get('git_hash', '')[:10] or \
                ident.get('board_version') != self.recipe.expected_board_version():
            problems.append(f'firmware {ident.get("git_hash_prefix")} board {ident.get("board_version")} is not the recipe\'s')
        self.event('fc before the flight', identity=ident, sys_hitl=hitl, newest_log=self.newest_before, problems=problems)
        if problems:
            raise RuntimeError('the FC is not ready: ' + '; '.join(problems))
        return {'identity': ident, 'sys_hitl': hitl, 'newest_log_before': self.newest_before, 'board_record': record}

    # -- 2. simhost ----------------------------------------------------------------------------------------------------
    def keep_vehicle(self):
        """Copy the vehicle folder and the configuration files into the run folder and fly the copies: what flew is kept
        with the run, and a vehicle folder made again by another run meanwhile cannot change this one."""
        source = Path(self.a.vehicle).resolve()
        self.vehicle = self.out / 'vehicle' / source.name
        shutil.copytree(source, self.vehicle)
        self.configs = []
        for i, c in enumerate(self.a.config):
            dst = self.out / 'configs' / f'{i}_{Path(c).name}'
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(c, dst)
            self.configs.append(dst)
        xml = next((p for p in sorted(self.vehicle.glob('*.xml'))), None)
        info = {'source': str(source), 'copy': str(self.vehicle), 'xml_sha256': sha256(xml) if xml else None,
                'configs': [{'source': str(Path(c).resolve()), 'sha256': sha256(d)} for c, d in zip(self.a.config, self.configs)]}
        self.event('vehicle', **info)
        return info

    def start_simhost(self):
        vehicle = self.vehicle
        toml = tomllib.loads((vehicle / 'vehicle.toml').read_text())
        sim = [str(SIMHOST), '--vehicle', str(vehicle), '--relay-port', str(self.relay), '--record', str(self.out / 'simhost.csv')]
        env = dict(os.environ)
        if self.a.mode == 'sitl':
            n = self.a.instance
            self.simclock, self.pilot_sync = self.out / 'simclock', self.out / 'pilotsync'
            sim += ['--sitl-udp', f'{4560 + n}:{24740 + n}', '--mavlink-udp', f'{24540 + n}:{24640 + n}', '--lockstep',
                    '--simclock', str(self.simclock), '--pilot-sync', str(self.pilot_sync)]
        else:
            sim += ['--serial', self.a.link, '--baud', str(self.a.baud)]
        sim += simhost_vehicle_args(toml, [str(c) for c in self.configs], self.a.at)
        self.simhost_sha256 = sha256(SIMHOST)
        self.procs['simhost'] = subprocess.Popen(sim, stdout=subprocess.DEVNULL, stderr=open(self.out / 'simhost.log', 'w'),
                                                 env=env, start_new_session=True, preexec_fn=end_with_runner)
        self.event('simhost started', cmd=' '.join(sim))

    def mavlink(self):
        m = mavutil.mavlink_connection(f'udpout:127.0.0.1:{self.relay}', source_system=254, source_component=191)
        for _ in range(60):
            self.stop_if_asked()
            if self.procs['simhost'].poll() is not None:
                raise RuntimeError('simhost stopped: ' + (self.out / 'simhost.log').read_text()[-400:])
            m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            hb = m.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if hb is not None and hb.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
                m.target_system, m.target_component = hb.get_srcSystem(), hb.get_srcComponent()
                self.event('fc heartbeat through the relay', base_mode=hb.base_mode, system_status=hb.system_status)
                return m
        raise RuntimeError('no heartbeat from the FC through the relay')

    # -- 3. the pilot --------------------------------------------------------------------------------------------------
    def start_pilot(self):
        cmd = [self.py, '-B', str(TOOLKIT / 'tools' / 'pilot.py'), 'takeoff', '--vehicle', str(self.vehicle),
               '--relay-port', str(self.relay), '--listen-port', str(self.pilot_port), '--log-dir', str(self.out / 'pilot')]
        script = self.script()
        if script:
            cmd += ['--after', str(script)]
        if self.hitl.get('climb_bank'):
            cmd += ['--climb-bank', str(self.hitl['climb_bank'])]
        env = dict(os.environ)
        if self.a.mode == 'sitl':
            env.update(SIM2HITL_SIMCLOCK=str(self.simclock), SIM2HITL_PILOTSYNC=str(self.pilot_sync))
        self.procs['pilot'] = subprocess.Popen(cmd, env=env, stdout=open(self.out / 'pilot.log', 'w'), stderr=subprocess.STDOUT,
                                               start_new_session=True, preexec_fn=end_with_runner)
        self.event('pilot started', cmd=' '.join(cmd))

    def sim_seconds(self):
        """SITL: simhost's simulated time (its --simclock file: simulated ns, monotonic ns), or None."""
        try:
            return struct.unpack('<QQ', self.simclock.read_bytes()[:16])[0] / 1e9
        except (OSError, struct.error):
            return None

    def wait_pilot(self, m):
        # flight_timeout is flight time: wall seconds in HITL, simulated seconds in SITL (lockstep runs many times faster
        # than real time; a wall-clock limit there let a stuck flight run for hours of simulated time). A wall-clock
        # limit stays in SITL as a backstop.
        limit = float(self.hitl.get('flight_timeout', 900)) + 300
        wall_limit = limit if self.a.mode == 'hitl' else 4 * limit
        end, last, stopping = time.monotonic() + wall_limit, 0.0, False
        status = self.out / 'pilot' / 'status.json'
        timeout = limit
        while time.monotonic() < end:
            self.stop_if_asked()
            if self.a.mode == 'sitl' and (self.sim_seconds() or 0) > limit:
                break
            rc = self.procs['pilot'].poll()
            if not stopping and status.exists():
                try:
                    after = json.loads(status.read_text()).get('after_state')
                except (json.JSONDecodeError, OSError):
                    after = None
                if after in ('complete', 'failed'):   # the script ended; the pilot holds the sticks until told to stop
                    self.event('command script ended', after_state=after)
                    (self.out / 'pilot' / 'stop').touch()
                    stopping = True
            if rc is not None:
                tail = (self.out / 'pilot.log').read_text().strip().splitlines()[-1:]
                self.event('pilot ended', exit_code=rc, last=tail)
                return rc
            if self.procs['simhost'].poll() is not None:
                raise RuntimeError('simhost stopped during the flight')
            if time.monotonic() - last > 1.0:
                m.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last = time.monotonic()
            discard(m)
            time.sleep(TICK_S)
        self.event('flight timed out', seconds=timeout, clock='wall' if self.a.mode == 'hitl' else 'simulated',
                   simulated_s=self.sim_seconds() if self.a.mode == 'sitl' else None)
        (self.out / 'pilot').mkdir(exist_ok=True)
        (self.out / 'pilot' / 'stop').touch()
        try:
            return self.procs['pilot'].wait(timeout=30)
        except subprocess.TimeoutExpired:
            self.procs['pilot'].kill()
            return None

    def force_disarm(self, m):
        discard(m)   # only an answer to this command counts: what came before it is dropped
        for _ in range(5):
            m.mav.command_long_send(m.target_system, m.target_component, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                    0, FORCE_DISARM, 0, 0, 0, 0, 0)
            end = time.monotonic() + 2
            while (left := end - time.monotonic()) > 0:
                ack = m.recv_match(type='COMMAND_ACK', blocking=True, timeout=left)
                if ack is None:
                    break
                if ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM and answers_runner(m, ack):
                    self.event('force disarm', result=ack.result)
                    return ack.result
        self.event('force disarm', result=None)
        return None

    def let_sitl_log_close(self, m, settle=1.0, wall_limit=15.0):
        """SITL: keep simhost running after the disarm until PX4's logger has closed this run's log: its newest new log
        has not grown for `settle` wall seconds while simulated time went on by `settle` seconds or more. The logger
        notices the disarm on PX4's clock, which in lockstep stands still once simhost stops; stopping simhost right
        after the disarm's answer could leave the log cut off mid-message (2026-12-22: a truncated ULog, the check
        INCOMPLETE, on a flight that had completed). Gives up after `wall_limit` wall seconds; the check still decides."""
        new = sorted(self.sitl_logs() - self.logs_seen, key=lambda p: p.stat().st_mtime)
        if not new:
            return None
        log, t0, sim0 = new[-1], time.monotonic(), self.sim_seconds() or 0.0
        size, since = -1, t0
        while time.monotonic() - t0 < wall_limit and self.procs['simhost'].poll() is None:
            now = time.monotonic()
            try:
                grown = log.stat().st_size
            except OSError:
                grown = size
            if grown != size:
                size, since = grown, now
            sim = (self.sim_seconds() or 0.0) - sim0
            if now - since >= settle and sim >= settle:
                self.event('sitl log closed', size=size, waited_wall_s=round(now - t0, 2),
                           waited_simulated_s=round(sim, 2))
                return True
            discard(m)
            time.sleep(TICK_S)
        self.event('sitl log closed', problem='still growing or simulated time stood still', size=size,
                   waited_wall_s=round(time.monotonic() - t0, 2),
                   waited_simulated_s=round((self.sim_seconds() or 0.0) - sim0, 2))
        return False

    def stop(self):
        for name in ('pilot', 'simhost'):
            p = self.procs.get(name)
            if p and p.poll() is None:
                p.send_signal(signal.SIGTERM)
                try:
                    p.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    p.kill()
        log = self.out / 'simhost.log'
        if log.exists():
            tail = [x for x in log.read_text().splitlines() if 'stopped at' in x]
            self.event('simhost stopped', summary=tail[-1] if tail else None)

    # -- 4. the FC log -------------------------------------------------------------------------------------------------
    def recover_and_log(self):
        """HITL: the standard recover, then the newest log, newer than the newest before the flight."""
        steps = []   # what the FC link did (commands, reboot, reconnect): kept also when the recover fails
        fc = FC(self.a.link, log=steps).connect()
        try:
            try:
                recover = fc.recover(force_disarm=True, expect_hitl=1)
            except Exception as e:
                self.event('recover failed', error=f'{type(e).__name__}: {e}', steps=steps)
                raise
            self.event('recover', **{k: v for k, v in recover.items() if k != 'after_reboot'}, steps=steps)
            logs = fc.logs()
            newest = max(logs) if logs else None
            if newest is None or self.newest_before is None or newest <= self.newest_before:
                self.event('ulog', problem=f'no log newer than {self.newest_before} (newest {newest})')
                return recover, None
            got = fc.log_download(newest, self.out / 'fc_log.ulg', twice=not self.a.log_once)
            self.event('ulog', **got, newest_before=self.newest_before)
            return recover, self.out / 'fc_log.ulg'
        finally:
            fc.close()

    def sitl_log(self):
        if not self.started_sitl:   # the logs seen before the start were never noted: none of them is this run's
            self.event('ulog', problem='the SITL FC did not start: there is no log of this run')
            return None
        new = sorted(self.sitl_logs() - self.logs_seen, key=lambda p: p.stat().st_mtime)
        if not new:
            self.event('ulog', problem='no new FC log: the flight wrote none (not armed?)')
            return None
        dst = self.out / 'fc_log.ulg'
        dst.write_bytes(new[-1].read_bytes())
        self.event('ulog', source=str(new[-1]), size=dst.stat().st_size, sha256=sha256(dst), new_logs=len(new))
        return dst

    # -- 5. the check --------------------------------------------------------------------------------------------------
    def check(self, ulog):
        script = self.hitl.get('check')
        if not script or ulog is None:
            return {'verdict': 'NOT_RUN', 'why': 'no check in hitl.json' if not script else 'no ULog of this flight'}
        out = self.out / 'check.json'
        if out.exists():   # the run folder starts empty; anything here is not this run's result
            raise RuntimeError(f'{out} exists before the check ran')
        r = self.sh([self.py, '-B', self.repo / script, ulog, '--out', out], timeout=900, check=False, log='check.log')
        if not out.exists():
            result = {'verdict': 'ERROR', 'why': 'the check wrote no result'}
        else:
            try:
                result = json.loads(out.read_text())
            except json.JSONDecodeError as e:
                result = {'verdict': 'ERROR', 'why': f'the check wrote no valid JSON: {e}'}
        result['checker_exit'] = r.returncode
        if r.returncode and result.get('verdict') == 'PASS':   # a FAIL with a nonzero exit keeps its details
            result['verdict'] = 'ERROR'
            result['why'] = f'the check reported PASS but exited {r.returncode}'
        self.event('check', script=script, verdict=result.get('verdict'), exit_code=r.returncode)
        return result

    def go(self):
        summary = {'mode': self.a.mode, 'recipe': self.recipe.name, 'repo': str(self.repo), 'hitl_json': self.hitl,
                   'vehicle': str(Path(self.a.vehicle).resolve()), 'configs': self.a.config, 'events_at': self.a.at,
                   'versions': {'repo': keep_changes(self.repo, self.out, 'repo'),
                                'toolkit': keep_changes(TOOLKIT, self.out, 'toolkit')}}
        m = None
        for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):   # noted, never an end without the recover
            if signal.getsignal(s) is not signal.SIG_IGN:   # nohup, a background job: stays ignored
                signal.signal(s, self.on_signal)
        try:
            summary['vehicle_kept'] = self.keep_vehicle()
            summary['fc'] = self.prepare_sitl() if self.a.mode == 'sitl' else self.prepare_hitl()
            self.stop_if_asked()
            self.start_simhost()
            m = self.mavlink()
            self.start_pilot()
            summary['pilot_exit'] = self.wait_pilot(m)
            summary['force_disarm'] = self.force_disarm(m)   # while simhost runs: PX4 logs it, lockstep keeps going
            if self.a.mode == 'sitl':
                summary['log_closed'] = self.let_sitl_log_close(m)
        except BaseException as e:  # noqa: BLE001  (every failure ends in the summary; the closing steps are owed)
            summary['error'] = f'{type(e).__name__}: {e}'
            self.event('error', error=summary['error'])
            if m is not None:
                try:
                    self.force_disarm(m)
                except Exception:  # noqa: BLE001
                    pass
        try:
            self.stop()
        except Exception as e:  # noqa: BLE001  (the recover is owed all the same)
            summary['error_after'] = f'{type(e).__name__}: {e}'
            self.event('error', error=summary['error_after'])
        ulog = None
        try:
            if self.a.mode == 'hitl':
                if 'fc' in summary:   # the FC was read before the flight; a recover and the log are owed
                    summary['recover'], ulog = self.recover_and_log()
            else:
                ulog = self.sitl_log()
        except Exception as e:  # noqa: BLE001
            summary['error_after'] = f'{type(e).__name__}: {e}'
            self.event('error', error=summary['error_after'])
        try:
            if self.started_sitl:   # only the instance this run started
                self.sitl_fc('stop', '--instance', self.a.instance, check=False)
        except Exception as e:  # noqa: BLE001
            summary['error_after'] = f'{type(e).__name__}: {e}'
            self.event('error', error=summary['error_after'])
        summary['check'] = self.check(ulog)
        status = self.out / 'pilot' / 'status.json'
        summary['pilot_status'] = json.loads(status.read_text()) if status.exists() else None
        summary['after_state'] = (summary['pilot_status'] or {}).get('after_state')
        lines = (self.out / 'simhost.log').read_text().splitlines() if (self.out / 'simhost.log').exists() else []
        tail = [x for x in lines if 'stopped at' in x]
        summary['simhost_line'] = tail[-1] if tail else None
        found = [x.split('simhost-summary: ', 1)[1] for x in lines if x.startswith('simhost-summary: ')]
        summary['simhost'] = json.loads(found[-1]) if found else None
        summary['simhost_problems'] = simhost_problems(summary['simhost'], self.a.mode)
        summary['interrupted'] = self.interrupted
        summary['versions']['simhost_sha256'] = self.simhost_sha256
        summary['verdict'] = verdict(summary)
        (self.out / 'summary.json').write_text(json.dumps(summary, indent=1, default=str) + '\n')
        self.event('done', verdict=summary['verdict'], out=str(self.out))
        return 0 if summary['verdict'] == 'PASS' else 1


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['sitl', 'hitl'])
    p.add_argument('recipe')
    p.add_argument('--vehicle', required=True, help="simhost's vehicle folder (vehicle.toml with a [pilot] table)")
    p.add_argument('--config', action='append', default=[], help='a model configuration file ([set] property = value)')
    p.add_argument('--at', action='append', default=[], metavar='T:PROPERTY=VALUE', help='a scenario event for simhost')
    p.add_argument('--repo', help='the vehicle repository (default: found from the recipe)')
    p.add_argument('--instance', type=int, help='SITL: the FC instance (required; numbers are per task, see the vehicle repository)')
    p.add_argument('--keep-state', action='store_true', help='SITL: keep the instance folder of earlier runs (stored '
                   'parameters, dataman); by default each run starts from a fresh one')
    p.add_argument('--link', help='HITL: the FC serial device')
    p.add_argument('--baud', type=int, default=2000000)
    p.add_argument('--deploy', choices=['reuse', 'flash', 'none'], default='reuse', help='HITL: tools/deploy.py first')
    p.add_argument('--reset-unmanaged', action='store_true', help='HITL: passed to tools/deploy.py')
    p.add_argument('--log-once', action='store_true', help='HITL: download the log once (no second read to compare)')
    p.add_argument('--out')
    a = p.parse_args()
    if a.mode == 'hitl' and not a.link:
        p.error('hitl needs --link')
    if a.mode == 'sitl' and a.instance is None:
        p.error('sitl needs --instance (instance numbers belong to tasks; there is no default)')
    if a.instance is None:
        a.instance = 0   # HITL: only the relay port numbering uses it
    if not SIMHOST.is_file():
        sys.exit(f'{SIMHOST} missing: build simhost first (docs/architecture.md)')
    problem = build_simhost()
    if problem:
        sys.exit(f'{SIMHOST} could not be brought up to date with its sources: {problem}')
    sys.exit(Run(a).go())


if __name__ == '__main__':
    main()
