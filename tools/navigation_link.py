"""Existing RoboCtrl navigation UDP protocol, inside the robot's net namespace.

Navigation claims control independently. Manual RC takeover has native priority.
MPPI emits world-frame m/s; current LIO attitude + real yaw encoder convert it
to the native gimbal-frame (right, forward) velocity contract.
"""
import hashlib
import math
import select
import socket
import struct
import threading
import time

from scipy.spatial.transform import Rotation


def command_packet(world_velocity, body_yaw, relative_yaw):
    x, y = world_velocity
    if not all(math.isfinite(v) for v in [x, y, body_yaw, relative_yaw]) or math.hypot(x, y) > 3:
        raise ValueError('invalid navigation velocity')
    forward = math.cos(body_yaw)*x+math.sin(body_yaw)*y
    right = math.sin(body_yaw)*x-math.cos(body_yaw)*y
    # Inverse of RoboCtrl's existing gimbal_to_chassis rotation.
    c, s = math.cos(relative_yaw), math.sin(relative_yaw)
    return struct.pack('<Bff', 0x37, c*right-s*forward, s*right+c*forward)


class NavigationLink:
    def __init__(self, config, mount_rotation, can_socket=None):
        self.config = config
        self.mount = Rotation.from_rotvec(mount_rotation).inv()
        self.peer = ('127.0.0.1', int(config['control_port']))
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.socket.bind(('127.0.0.1', int(config['navigation_port'])))
        self.socket.setblocking(False)
        try:
            self.can = can_socket or socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            if can_socket is None:
                self.can.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                                    struct.pack('=II', config['yaw_feedback_id'], 0xC00007FF))
                self.can.bind((config['feedback_bus'],))
            self.can.setblocking(False)
        except Exception:
            self.socket.close()
            raise
        self.lock = threading.Lock()
        self.command = None
        self.identity = None
        self.source_at = 0.
        self.source_sequence = None
        self.claim_id = 0
        self.navigation_mode = False
        self.mode_generation = 0
        self.control_at = 0.
        self.control_source = 0
        self.robot_state = 0
        self.echo_claim = 0
        self.status_at = 0.
        self.encoder_at = 0.
        self.relative_yaw = 0.
        self.failure = None
        self.closing = threading.Event()
        self.thread = threading.Thread(target=self._run, name='native-navigation-link', daemon=True)
        self.thread.start()

    def update(self, frame, plan, navigation_mode=None):
        now = time.monotonic()
        identity = (tuple(frame.get('generation', [])), frame.get('source_epoch'), frame.get('resets'))
        sequence = (frame.get('sequence'), frame.get('time_ns'))
        with self.lock:
            if identity != self.identity:
                self.identity, self.command, self.source_sequence = identity, None, None
            if sequence != self.source_sequence:
                self.source_sequence, self.source_at = sequence, now
            valid = (frame.get('state') == 'tracking' and plan.get('state') in ['following_route', 'approaching']
                     and tuple(plan.get('generation', [])) == identity[0]
                     and plan.get('source_epoch') == identity[1] and plan.get('resets') == identity[2]
                     and 0 <= frame['time_ns']-plan.get('time_ns', 0) <= 300_000_000)
            active = (frame.get('state') == 'tracking' and plan.get('mission_id')
                      and plan.get('state') in ['planning', 'following_route', 'approaching', 'reached', 'approached', 'blocked', 'waiting_for_observation', 'recovering'])
            if navigation_mode is not None:
                active = bool(navigation_mode)
            if navigation_mode is not None:
                if active and not self.navigation_mode:
                    self.mode_generation += 1
                    self.claim_id = (time.monotonic_ns() + self.mode_generation) & ((1 << 64)-1) or 1
                elif not active:
                    self.claim_id = 0
                self.navigation_mode = active
            else:
                self.claim_id = (int.from_bytes(hashlib.blake2b(str(plan.get('mission_id') or 'navigation-mode').encode(), digest_size=8).digest(), 'little') or 1) if active else 0
            if valid:
                body = Rotation.from_quat(frame['orientation_xyzw'])*self.mount
                matrix = body.as_matrix()
                yaw = math.atan2(matrix[1, 0], matrix[0, 0])
                self.command = (plan['command_world'][:2], yaw, now)
            else:
                self.command = None
            control_fresh = now-self.control_at < .2
            granted = control_fresh and self.echo_claim == self.claim_id and self.claim_id != 0 and self.control_source == 2
            return {'state': 'failed' if self.failure else 'online' if now-self.status_at < .2 and now-self.encoder_at < .1 else 'waiting',
                    'transport': 'roboctrl_navigation_udp', 'reason': self.failure,
                    'navigation_mode': 'navigation' if self.claim_id else 'non_navigation',
                    'control_source': ['none', 'remote', 'navigation'][self.control_source] if control_fresh else 'unknown',
                    'robot_state': ['no_force', 'initializing', 'running', 'searching', 'idle', 'not_follow'][self.robot_state] if control_fresh else 'unknown',
                    'command_enabled': bool(self.command and granted and self.robot_state in (2, 3, 5))}


    def _run(self):
        next_send = 0.
        try:
            while not self.closing.is_set():
                readable, _, _ = select.select([self.socket, self.can], [], [], .02)
                for stream in readable:
                    for _ in range(128):
                        try:
                            if stream is self.socket:
                                data, peer = stream.recvfrom(64)
                                if peer == self.peer and len(data) == 11 and data[0] == 0x38:
                                    source, state, claim = struct.unpack_from('<BBQ', data, 1)
                                    if source <= 2 and state <= 5:
                                        with self.lock:
                                            self.control_source, self.robot_state, self.echo_claim = source, state, claim
                                            self.control_at = time.monotonic()
                                elif peer == self.peer and len(data) == 10 and data[0] == 0x37:
                                    yaw, hp, started = struct.unpack_from('<ffB', data, 1)
                                    if math.isfinite(yaw) and math.isfinite(hp) and 0 <= hp <= 1 and started in (0, 1):
                                        with self.lock: self.status_at = time.monotonic()
                            else:
                                data = stream.recv(16)
                                if len(data) == 16 and data[4] >= 2:
                                    raw = struct.unpack_from('>H', data, 8)[0]
                                    if raw < self.config['encoder_counts']:
                                        relative = raw*2*math.pi/self.config['encoder_counts']/self.config.get('motor_ratio', 1)-self.config['yaw_zero_rad']
                                        with self.lock:
                                            self.relative_yaw, self.encoder_at = relative, time.monotonic()
                        except BlockingIOError:
                            break
                now = time.monotonic()
                if now < next_send:
                    continue
                next_send = now + .02
                with self.lock:
                    command = self.command
                    ready = self.claim_id and command and now-command[2] < .3 and now-self.source_at < .3 and now-self.status_at < .2 and now-self.encoder_at < .1
                    relative = self.relative_yaw
                    # Authority is an explicit mode. Stale data zeros velocity,
                    # never causes a release/reclaim initialization cycle.
                    claim_id = self.claim_id
                self.socket.sendto(struct.pack('<BQ', 0x38, claim_id), self.peer)
                packet = command_packet(command[0], command[1], relative) if ready else struct.pack('<Bff', 0x37, 0., 0.)
                self.socket.sendto(packet, self.peer)
        except (OSError, ValueError, KeyError) as error:
            with self.lock:
                self.failure = type(error).__name__
        finally:
            try:
                self.socket.sendto(struct.pack('<BQ', 0x38, 0), self.peer)
                self.socket.sendto(struct.pack('<Bff', 0x37, 0., 0.), self.peer)
            except OSError: pass

    def close(self):
        self.closing.set()
        self.thread.join(timeout=1)
        self.socket.close()
        self.can.close()
