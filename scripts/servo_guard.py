#!/usr/bin/env python3
"""Cut joint torque when a servo overheats or stalls against an obstacle.

robotd sets every servo's own over-temperature limit to 120 °C and never acts on
the temperatures it reads, so a joint pushing against the floor or a table can
cook itself for minutes while the robot "holds" its pose. This guard watches the
robotd state stream and calls `robot.emergencyRelax` (the verified torque cut)
when either rule holds for long enough (an upright robot is first sat down
with `robot.rest`; a lying one, or one a rest did not fix, gets the cut):

* hot:   a servo at or above `trip_c` for `hot_s` seconds;
* stall: while robotd holds a pose with no policy driving (`held`), a servo
  with |load| >= `stall_load_pct`, tracking error >= `stall_error_rad` and not
  moving, for `stall_s` seconds.

It also rests an undriven robot: a policy holding it up (standing or sitting)
with no twist asked and no change of policy for `idle_rest_s` seconds gets a
quack `idle_warn_s` before, then `robot.rest`. Standing or sitting still heats
the legs and neck to 70 °C within minutes; only torque off cools them.
`idle_rest_s` = 0 turns this off.

Optional overrides live in /etc/robot/servo-guard.json, e.g.
{"trip_c": 80, "stall_s": 20}. Python 3.8 compatible (the robot's interpreter).
"""

from __future__ import annotations

import argparse
import json
import logging
import socket
import time
from pathlib import Path

SOCKET_PATH = '/run/robotd.sock'
CONFIG_PATH = Path('/etc/robot/servo-guard.json')
MAX_LINE_BYTES = 1 << 20

# ponytail: thresholds come from one incident (neck stalled at 5-7 % load,
# 0.10-0.14 rad error, 91 °C) and resting telemetry (0-2 % load, ~0 rad error).
# They are the calibration knobs: tune in /etc/robot/servo-guard.json after
# watching `--dry-run` logs while the robot walks and stands.
DEFAULTS = {
    'warn_c': 70.0,
    'trip_c': 80.0,
    'hot_s': 10.0,
    'stall_load_pct': 4.0,
    'stall_error_rad': 0.08,
    'stall_s': 20.0,
    'rearm_s': 30.0,
    'hz': 5,
    'idle_rest_s': 180.0,
    'idle_warn_s': 10.0,
}
# Keys that may be 0 to switch their feature off.
MAY_BE_ZERO = {'idle_rest_s'}

JOINT_NAMES = (
    'left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle',
    'neck_pitch', 'head_pitch', 'head_yaw', 'head_roll', 'mouth',
    'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle',
)


def load_settings(path=CONFIG_PATH):
    settings = dict(DEFAULTS)
    try:
        overrides = json.loads(Path(path).read_text())
    except FileNotFoundError:
        return settings
    if not isinstance(overrides, dict) or set(overrides) - set(DEFAULTS):
        raise ValueError('unknown or malformed keys in %s' % path)
    for key, value in overrides.items():
        if type(value) not in (int, float) or value < 0 or (value == 0 and key not in MAY_BE_ZERO):
            raise ValueError('%s must be a positive number' % key)
        settings[key] = float(value)
    if not settings['warn_c'] < settings['trip_c'] <= 110:
        raise ValueError('need warn_c < trip_c <= 110')
    return settings


def joint_name(index):
    return JOINT_NAMES[index] if index < len(JOINT_NAMES) else 'joint%d' % index


class Guard:
    """Pure decision logic: feed it robot.state frames, it says when to cut torque."""

    def __init__(self, settings):
        self.s = settings
        self.hot_since = {}
        self.stall_since = {}
        self.warned = set()
        self.last_trip = None

    def update(self, state, now):
        """Return a trip reason string, or None. Logs warnings as a side effect."""
        servos = state.get('servo_status') or []
        joints = state.get('joints') or []
        targets = state.get('targets') or []
        holding = state.get('policy') == 'held'
        reason = None
        for i, servo in enumerate(servos):
            name = joint_name(i)
            temp = servo.get('temperature')
            if isinstance(temp, (int, float)):
                if temp >= self.s['warn_c'] and i not in self.warned:
                    logging.warning('%s is hot: %.0f °C', name, temp)
                    self.warned.add(i)
                elif temp < self.s['warn_c'] - 5:
                    self.warned.discard(i)
                if temp >= self.s['trip_c']:
                    since = self.hot_since.setdefault(i, now)
                    if now - since >= self.s['hot_s']:
                        reason = reason or '%s at %.0f °C for %.0f s' % (name, temp, now - since)
                else:
                    self.hot_since.pop(i, None)

            load = servo.get('load_percent')
            error = (abs(targets[i] - joints[i])
                     if i < len(targets) and i < len(joints) else 0.0)
            # Stalls count only while robotd holds a pose with no policy driving
            # (`held`): a standing or walking policy tracks under load by design
            # (knees sit ~0.18 rad off target at 4-9 % load). The mouth grips by
            # design too. Heat still guards every joint in every mode.
            stalled = (holding and name != 'mouth'
                       and isinstance(load, (int, float))
                       and abs(load) >= self.s['stall_load_pct']
                       and error >= self.s['stall_error_rad']
                       and not servo.get('moving'))
            if stalled:
                since = self.stall_since.setdefault(i, now)
                if now - since >= self.s['stall_s']:
                    reason = reason or '%s stalled (load %.1f %%, error %.2f rad) for %.0f s' % (
                        name, load, error, now - since)
            else:
                self.stall_since.pop(i, None)

        if reason is None:
            return None
        if self.last_trip is not None and now - self.last_trip < self.s['rearm_s']:
            return None
        return reason

    def tripped(self, now):
        """Call once the torque cut is confirmed. A joint still hot afterwards
        must stay hot for another full window before the next trip."""
        self.last_trip = now
        self.hot_since.clear()
        self.stall_since.clear()


class IdleRest:
    """Says 'warn', then 'rest', once a policy has held the robot up undriven long enough."""

    def __init__(self, settings):
        self.s = settings
        self.since = None
        self.warned = False
        self.policy = None

    def update(self, state, now):
        policy = state.get('policy')
        requested = (state.get('move') or {}).get('requested') or []
        # ponytail: the twist and the policy name are the only driving signals read;
        # head-only or button input that changes neither does not count as driving.
        driving = policy != self.policy or any(abs(v) > 1e-3 for v in requested)
        self.policy = policy
        if not self.s['idle_rest_s'] or policy in (None, 'held') or driving:
            self.since, self.warned = None, False
            return None
        if self.since is None:
            self.since = now
        idle = now - self.since
        if idle >= self.s['idle_rest_s']:
            self.since, self.warned = None, False
            return 'rest'
        if not self.warned and idle >= self.s['idle_rest_s'] - self.s['idle_warn_s']:
            self.warned = True
            return 'warn'
        return None


def upright(state):
    # Trunk frame, z up: standing is gravity z = -1 (duck-control/src/fall.rs).
    # The seated rest pose reads x = -1 and upside down reads z = +1: neither is upright.
    gravity = (state.get('safety') or {}).get('gravity') or []
    return len(gravity) == 3 and gravity[2] <= -0.8


def rpc(method, params=None, timeout=30.0, path=SOCKET_PATH):
    request = dict(jsonrpc='2.0', id=1, method=method)
    if params is not None:
        request['params'] = params
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
        conn.settimeout(timeout)
        conn.connect(path)
        conn.sendall((json.dumps(request) + '\n').encode())
        buffer = bytearray()
        while True:
            data = conn.recv(65536)
            if not data:
                raise ConnectionError('robotd closed the connection')
            buffer.extend(data)
            while b'\n' in buffer:
                line, _, rest = bytes(buffer).partition(b'\n')
                buffer = bytearray(rest)
                message = json.loads(line)
                if message.get('id') == 1:
                    if message.get('error') is not None:
                        raise RuntimeError(str(message['error']))
                    return message.get('result')


def frames(hz, path=SOCKET_PATH):
    """Yield robot.state params forever; raises on disconnect or 3 s silence."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as conn:
        conn.settimeout(3)
        conn.connect(path)
        request = dict(jsonrpc='2.0', id=1, method='robot.subscribe', params=dict(hz=int(hz)))
        conn.sendall((json.dumps(request) + '\n').encode())
        buffer = bytearray()
        while True:
            data = conn.recv(65536)
            if not data:
                raise ConnectionError('robotd closed the subscription')
            buffer.extend(data)
            if len(buffer) > MAX_LINE_BYTES:
                raise ValueError('robotd frame too large')
            while b'\n' in buffer:
                line, _, rest = bytes(buffer).partition(b'\n')
                buffer = bytearray(rest)
                message = json.loads(line)
                if message.get('error') is not None:
                    raise RuntimeError('subscribe refused: %s' % message['error'])
                if message.get('method') == 'robot.state':
                    yield message.get('params') or {}


def accepted(result):
    return isinstance(result, dict) and result.get('accepted') is True


def cut_torque(reason, state, dry_run, rested_recently, call=None):
    """Sit an upright robot down (robot.rest); otherwise, or if that is refused or
    already failed to help, cut torque on the spot. Returns True once robotd
    accepted one of them. robotd answers refusals as {"accepted": false}."""
    call = call or rpc
    plan = ['robot.emergencyRelax', 'robot.relax']
    if upright(state) and not rested_recently:
        plan.insert(0, 'robot.rest')
    if dry_run:
        logging.warning('DRY RUN, would call %s: %s', plan[0], reason)
        return True
    logging.error('servo protection (%s): %s', plan[0], reason)
    for method in plan:
        try:
            result = call(method, timeout=30 if method == 'robot.emergencyRelax' else 5)
        except (OSError, RuntimeError, ValueError) as error:
            result = {'error': str(error)}
        if accepted(result):
            logging.warning('%s accepted', method)
            return method
        logging.error('%s not accepted: %s', method, json.dumps(result, ensure_ascii=False))
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--config', type=Path, default=CONFIG_PATH)
    parser.add_argument('--socket', default=SOCKET_PATH)
    parser.add_argument('--dry-run', action='store_true', help='log trips without cutting torque')
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format='%(levelname)s %(message)s')
    settings = load_settings(args.config)
    logging.info('servo guard %s: %s', 'dry run' if args.dry_run else 'armed',
                 json.dumps(settings, sort_keys=True))
    guard = Guard(settings)
    idler = IdleRest(settings)
    rested_at = None
    while True:
        try:
            for state in frames(settings['hz'], args.socket):
                now = time.monotonic()
                idle = idler.update(state, now)
                if idle and args.dry_run:
                    logging.warning('DRY RUN, idle: would %s', idle)
                elif idle == 'warn':
                    try:
                        rpc('robot.sound', {'tag': 'inquire'}, timeout=2, path=args.socket)
                    except (OSError, RuntimeError, ValueError):
                        pass
                elif idle == 'rest':
                    try:
                        result = rpc('robot.rest', timeout=5, path=args.socket)
                    except (OSError, RuntimeError, ValueError) as error:
                        result = {'error': str(error)}
                    logging.warning('idle %.0f s: robot.rest %s', settings['idle_rest_s'],
                                    'accepted' if accepted(result) else json.dumps(result, ensure_ascii=False))
                    break  # resubscribe: frames queued during the call are stale
                reason = guard.update(state, now)
                if not reason:
                    continue
                # A rest that did not clear the fault within two windows escalates.
                rested_recently = rested_at is not None and now - rested_at < 2 * settings['rearm_s']
                method = cut_torque(reason, state, args.dry_run, rested_recently)
                if method:
                    guard.tripped(now)
                    if method == 'robot.rest':
                        rested_at = now
                    break  # resubscribe: frames queued during the call are stale
                time.sleep(1)  # refused: retry on a fresh frame, no re-arm wait
        except (OSError, ValueError, RuntimeError) as error:
            logging.warning('robotd stream lost (%s); retrying in 2 s', error)
            time.sleep(2)


if __name__ == '__main__':
    raise SystemExit(main())
