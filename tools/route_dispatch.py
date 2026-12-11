"""One latest task slot; planning never blocks LIO ingestion or denoising."""
import json
import os
from pathlib import Path
import queue
import select
import subprocess
import sys
import threading
import time
from collections import deque
import numpy as np
from route_execution import command_is_clear


class RouteDispatch:
    def __init__(self, path, controller='mppi', model=None, mount_rotation=(0., 0., 0.)):
        if controller != 'mppi':
            raise ValueError('reinforcement learning is disabled; use mppi')
        self.controller, self.model, self.mount_rotation = controller, model, mount_rotation
        self.idle_config = None
        self.path = Path(path)
        self.pending = queue.Queue(maxsize=1)
        self.lock = threading.Lock()
        self.completed = None
        self.motion_identity = None
        self.last_pose = None
        self.last_source_time = None
        self.velocity = np.zeros(2)
        self.last_command = np.zeros(2)
        self.last_policy_turn_rate = 0.
        self.last_policy_command = np.zeros(3)
        self.period = .1
        self.plan_delays = deque(maxlen=10)
        self.process = None
        self.closing = threading.Event()
        self.thread = threading.Thread(target=self._run, name='local-route-planner', daemon=True)
        self.thread.start()

    def mission(self):
        try:
            with self.path.open('rb') as file:
                data = file.read(65537)
            if len(data) > 65536:
                return None
            value = json.loads(data)
            return value if value.get('enabled') else None
        except (OSError, ValueError, TypeError):
            return None

    def update(self, frame):
        mission = self.mission()
        identity = (frame.get('generation'), frame.get('source_epoch'), frame.get('resets', 0))
        if not mission:
            self.last_command.fill(0)
            self.last_policy_turn_rate = 0.
            self.last_policy_command.fill(0)
            with self.lock:
                self.completed = None
            return {'state': 'idle', 'command_world': [0., 0., 0.], 'trajectory': [],
                    **({'config': self.idle_config} if self.idle_config is not None else {}),
                    'sampling': 'sac_mecanum_pretrained' if self.controller == 'sac' else None}
        if frame.get('state') != 'tracking' or identity != (mission['generation'], mission['source_epoch'], mission['resets']):
            with self.lock:
                self.completed = None
            self.last_command.fill(0)
            self.last_policy_turn_rate = 0.
            self.last_policy_command.fill(0)
            return {'state': 'localization_lost', 'mission_id': mission['id'], 'command_world': [0., 0., 0.], 'trajectory': []}
        if identity != self.motion_identity:
            self.motion_identity = identity
            self.last_pose = self.last_source_time = None
            self.velocity = np.zeros(2)
            self.plan_delays.clear()
            self.last_command.fill(0)
            self.last_policy_command.fill(0)
            self.last_policy_turn_rate = 0.
        position = np.asarray(frame['position_m'][:2], dtype=float)
        if self.last_source_time is not None:
            period = (frame['time_ns']-self.last_source_time)*1e-9
            if 0 < period <= .5:
                self.velocity = (position-self.last_pose)/period
                self.period = period
        self.last_pose, self.last_source_time = position, frame['time_ns']
        with self.lock:
            completed = self.completed
        if completed:
            previous = completed[0]
            if (previous.get('generation'), previous.get('source_epoch'), previous.get('resets', 0)) == identity:
                age = (frame['time_ns']-previous.get('time_ns', frame['time_ns']))*1e-9
                if 0 <= age <= .5:
                    self.plan_delays.append(age)
        task = {'mission': mission, 'frame': {k: frame.get(k) for k in [
            'state', 'generation', 'source_epoch', 'resets', 'sequence', 'time_ns', 'position_m', 'orientation_xyzw', 'grid', 'support_grid']}}
        if 'denoise' in frame:
            task['frame']['denoise'] = frame['denoise']
        if 'current_obstacle_grid' in frame:
            task['frame']['current_obstacle_grid'] = frame['current_obstacle_grid']
        task['frame']['prediction_delay_s'] = min(.3, float(np.median(self.plan_delays))) if self.plan_delays else self.period
        task['frame']['measured_velocity_world'] = self.velocity.tolist()
        task['frame']['applied_command_world'] = self.last_command.tolist()
        task['frame']['applied_policy_turn_rate'] = self.last_policy_turn_rate
        task['frame']['applied_policy_command'] = self.last_policy_command.tolist()
        try:
            self.pending.get_nowait()
        except queue.Empty:
            pass
        try:
            self.pending.put_nowait(task)
        except queue.Full:
            pass
        with self.lock:
            if self.completed:
                result, done = self.completed
                if (result.get('mission_id') == mission['id'] and result.get('generation') == identity[0]
                        and result.get('config_revision', 0) == mission.get('config_revision', 0)
                        and result.get('source_epoch') == identity[1] and result.get('resets') == identity[2]
                        and 0 <= frame['time_ns']-result.get('time_ns', 0) <= 300_000_000
                        and time.monotonic()-done < .3):
                    if result.get('state') in ('following_route', 'approaching') and not command_is_clear(
                            frame, result.get('config') or mission['config'], result['command_world'][:2], self.velocity, self.period):
                        self.last_command.fill(0)
                        self.last_policy_turn_rate = 0.
                        self.last_policy_command.fill(0)
                        return {**result, 'state': 'recovering', 'reason': 'latest_observation_rejects_command',
                                'command_world': [0., 0., 0.], 'trajectory': []}
                    self.last_command = np.asarray(result['command_world'][:2], dtype=float)
                    self.last_policy_turn_rate = result.get('policy_turn_rate', 0.)
                    self.last_policy_command = np.asarray(result.get('policy_command_body', [0., 0., 0.]), dtype=float)
                    return result
        self.last_command.fill(0)
        self.last_policy_turn_rate = 0.
        self.last_policy_command.fill(0)
        return {'state': 'planning', 'mission_id': mission['id'], 'command_world': [0., 0., 0.], 'trajectory': [],
                'sampling': 'sac_mecanum_pretrained' if self.controller == 'sac' else None}

    def _stop(self):
        if self.process:
            self.process.terminate()
            try:
                self.process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
            self.process.stdin.close()
            self.process.stdout.close()
            self.process = None

    def _run(self):
        try:
            while not self.closing.is_set():
                try:
                    task = self.pending.get(timeout=.1)
                except queue.Empty:
                    continue
                try:
                    cold = self.process is None
                    if cold:
                        command = [sys.executable, str(Path(__file__).with_name('route_worker.py')), '--controller', self.controller]
                        if self.model is not None:
                            command += ['--sac-model', str(self.model)]
                        command += ['--mount-rotation', *map(str, self.mount_rotation)]
                        self.process = subprocess.Popen(command,
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0,
                            env=dict(os.environ, OPENBLAS_NUM_THREADS='2', OMP_NUM_THREADS='2'))
                        os.set_blocking(self.process.stdin.fileno(), False)
                    payload = json.dumps(task, separators=(',', ':')).encode()+b'\n'
                    if len(payload) > 4*1024*1024:
                        raise ValueError('planner capacity')
                    deadline = time.monotonic()+(5 if cold else 2)
                    remaining = memoryview(payload)
                    while remaining:
                        timeout = deadline-time.monotonic()
                        if timeout <= 0 or not select.select([], [self.process.stdin], [], timeout)[1]:
                            raise TimeoutError('planner input timeout')
                        try:
                            remaining = remaining[os.write(self.process.stdin.fileno(), remaining):]
                        except BlockingIOError:
                            pass
                    data = bytearray()
                    while not data.endswith(b'\n'):
                        timeout = deadline-time.monotonic()
                        if timeout <= 0 or not select.select([self.process.stdout], [], [], timeout)[0]:
                            raise TimeoutError('planner output timeout')
                        chunk = os.read(self.process.stdout.fileno(), 65536)
                        if not chunk:
                            raise ValueError('planner worker exited')
                        data.extend(chunk)
                        if len(data) > 256*1024:
                            raise ValueError('planner output capacity')
                    result = json.loads(data)
                    with self.lock:
                        self.completed = (result, time.monotonic())
                except (OSError, ValueError, TypeError):
                    self._stop()
                    with self.lock:
                        self.completed = None
        finally:
            self._stop()

    def close(self):
        self.closing.set()
        self.thread.join(timeout=8)
