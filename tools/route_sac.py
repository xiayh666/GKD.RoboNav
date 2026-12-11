"""Frozen holonomic SAC actor adapted to Arena's translation-only control link.

The policy's omega rotates a virtual sensor/control frame, never a physical
actuator. All observations and translations use that same frame. No ROS or Torch
at runtime; no MPPI or other controller silently substitutes for this policy.
"""
import hashlib
import json
import math
from pathlib import Path
import time

import numpy as np
from scipy.spatial.transform import Rotation

from route_mppi import Config, Planner, grid_array

DEFAULT_MODEL = Path(__file__).resolve().parents[1] / 'models/sac-mecanum/actor.npz'
SAMPLING = 'sac_mecanum_pretrained'


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class Policy:
    def __init__(self, path=DEFAULT_MODEL):
        path = Path(path)
        manifest = json.loads(path.with_name('manifest.json').read_text())
        self.sha256 = hashlib.sha256(path.read_bytes()).hexdigest()
        if self.sha256 != manifest['actor_sha256'] or manifest['algorithm'] != 'SAC':
            raise ValueError('SAC actor checksum or algorithm mismatch')
        self.action_scale = np.asarray(manifest['action_scale'], dtype=float)
        if (self.action_scale.shape != (3,) or not np.isfinite(self.action_scale).all()
                or np.any(self.action_scale <= 0) or np.any(self.action_scale > 10)):
            raise ValueError('invalid SAC action scale')
        self.layers = []
        with np.load(path, allow_pickle=False) as archive:
            for name, shape in [('actor.latent_pi.0', (256, 16)),
                                ('actor.latent_pi.2', (256, 256)), ('actor.mu', (3, 256))]:
                weight, bias = archive[name+'.weight'], archive[name+'.bias']
                if weight.shape != shape or bias.shape != (shape[0],) or not np.isfinite(weight).all() or not np.isfinite(bias).all():
                    raise ValueError('invalid SAC actor tensor')
                self.layers.append((weight.copy(), bias.copy()))

    def predict(self, observation):
        values = np.asarray(observation, dtype=np.float32)
        if values.shape != (16,) or not np.isfinite(values).all():
            raise ValueError('SAC requires 16 finite observations')
        for i, (weight, bias) in enumerate(self.layers):
            values = weight @ values + bias
            if i < 2:
                values = np.maximum(values, 0)
        return np.tanh(values) * self.action_scale


def obstacle_grids(frame):
    """Use the same authoritative denoise/session freshness as the live planner."""
    pair = (frame.get('denoise') or {}).get('result')
    keys = ('generation', 'source_epoch', 'resets')
    if ((frame.get('denoise') or {}).get('state') != 'ready' or not pair
            or any(pair.get(k, 0) != frame.get(k, 0) for k in keys)
            or not 0 <= frame['time_ns'] - pair['time_ns'] <= 300_000_000
            or pair['sequence'] > frame['sequence']):
        return None
    grids = [pair['grid']]
    if frame.get('grid') and pair['sequence'] < frame['sequence']:
        grids.append(frame['grid'])
    return grids


def lidar_sectors(grids, pose, yaw):
    """Virtual 360-ray planar scan, then exactly ten 36-degree sector minima.

    The original scanner is 6cm behind the policy-frame origin. Unknown/outside
    cells are absent observations, not fabricated occupied ground.
    """
    ranges = np.full(360, 10.)
    angles = -math.pi + np.arange(360) * (2*math.pi/360) + yaw
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    scanner = np.asarray(pose) + rotation(yaw) @ np.array([-.06, 0.])
    for grid in grids:
        values = grid_array(grid)
        # Bounded to roughly 290k ray positions at the smallest supported cells.
        distances = np.arange(.1, 10. + grid['resolution']*.25, grid['resolution']*.5)
        positions = scanner + directions[:, None, :] * distances[None, :, None]
        indices = np.floor((positions - grid['origin']) / grid['resolution']).astype(int)
        x, y = indices[..., 0], indices[..., 1]
        inside = (x >= 0) & (x < grid['width']) & (y >= 0) & (y < grid['height'])
        hit = inside & (values[np.clip(y, 0, grid['height']-1), np.clip(x, 0, grid['width']-1)] == 100)
        ranges = np.minimum(ranges, np.min(np.where(hit, distances[None, :], 10.), axis=1))
    return ranges.reshape(10, 36).min(axis=1)


class SACPlanner(Planner):
    def __init__(self, config=None, model=DEFAULT_MODEL, mount_rotation=(0., 0., 0.), policy=None):
        self.config = config or Config()
        self.config.validate()
        self.policy = policy if policy is not None else Policy(model)
        self.mount = Rotation.from_rotvec(mount_rotation).inv()
        self.reset()

    def reset(self):
        self.identity = None
        self.segment = 0
        self.waypoint_index = 0
        self.route_progress = 0.
        self.temporary_point = self.temporary_progress = None
        self.temporary_completed = False
        self.last_time_ns = None
        self.last_result = None
        self.virtual_yaw = None

    def reconfigure(self, config):
        config.validate()
        self.config = config
        # Preserve route progress and the virtual frame, invalidate same-frame cache.
        self.last_result = None
        return self

    def plan(self, frame, mission):
        started = time.monotonic()
        c = self.config
        result = {'sampling': SAMPLING, 'mission_id': mission['id'],
                  'generation': frame.get('generation'), 'source_epoch': frame.get('source_epoch'),
                  'resets': frame.get('resets', 0), 'sequence': frame.get('sequence'), 'time_ns': frame.get('time_ns'),
                  'config': vars(c).copy(), 'config_revision': mission.get('config_revision', 0),
                  'state': 'waiting_for_observation', 'reason': 'waiting_for_fresh_denoised_obstacles',
                  'route': mission['route'], 'command_world': [0., 0., 0.], 'trajectory': [],
                  'sample_trajectories': [], 'local_path': [], 'path_source': 'route',
                  'policy_turn_rate': 0., 'policy_command_body': [0., 0., 0.],
                  'policy_model_sha256': self.policy.sha256}

        def finish():
            result['compute_ms'] = (time.monotonic()-started)*1000
            self.last_result = dict(result)
            return result

        identity = tuple(frame.get('generation', [])), frame.get('source_epoch'), frame.get('resets', 0), mission['id']
        expected = tuple(mission['generation']), mission['source_epoch'], mission['resets']
        if frame.get('state') != 'tracking' or identity[:3] != expected:
            self.reset()
            result.update(state='localization_lost', reason='session_changed_or_not_tracking')
            return finish()
        if self.identity != identity:
            self.reset()
            self.identity = identity
        if frame['time_ns'] == self.last_time_ns and self.last_result is not None:
            return dict(self.last_result)
        pose = np.asarray(frame['position_m'][:2], dtype=float)
        route = np.asarray(mission['route'], dtype=float)
        if pose.shape != (2,) or route.ndim != 2 or route.shape[1] != 2 or not 2 <= len(route) <= 256 or not np.isfinite(pose).all() or not np.isfinite(route).all():
            raise ValueError('invalid SAC route/pose')
        elapsed = .12 if self.last_time_ns is None else (frame['time_ns']-self.last_time_ns)*1e-9
        previous_yaw = self.virtual_yaw
        if self.virtual_yaw is None:
            body = Rotation.from_quat(frame['orientation_xyzw']) * self.mount
            self.virtual_yaw = math.atan2(body.as_matrix()[1, 0], body.as_matrix()[0, 0])
        elif 0 < elapsed <= .5:
            self.virtual_yaw += float(frame.get('applied_policy_turn_rate', 0.))*elapsed
            self.virtual_yaw = math.remainder(self.virtual_yaw, 2*math.pi)
        else:
            # Withdraw on a regressing/stalled clock instead of integrating stale motion.
            self.reset()
            result.update(state='recovering', reason='sac_clock_discontinuity')
            return finish()
        self.last_time_ns = frame['time_ns']
        elapsed = min(.2, max(.01, elapsed))
        # Fixed authored waypoints are consumed in order, never projected or
        # replaced by rolling lookahead targets. Include the first authored point.
        while self.waypoint_index < len(route)-1 and np.linalg.norm(route[self.waypoint_index]-pose) <= c.tolerance:
            self.waypoint_index += 1
        goal = route[self.waypoint_index].copy()
        goal_distance = float(np.linalg.norm(goal-pose))
        final_waypoint = self.waypoint_index == len(route)-1
        remaining = goal_distance + float(np.linalg.norm(np.diff(route[self.waypoint_index:], axis=0), axis=1).sum())
        result.update(goal=route[-1].tolist(), local_goal=goal.tolist(), effective_goal=goal.tolist(),
                      controller_goal=goal.tolist(), remaining_distance=remaining, waypoint_index=self.waypoint_index,
                      local_path=[pose.tolist(), goal.tolist()], policy_virtual_yaw=self.virtual_yaw)
        velocity = np.asarray(frame.get('measured_velocity_world', [0., 0.]), dtype=float)
        applied = np.asarray(frame.get('applied_command_world', [0., 0.]), dtype=float)
        if velocity.shape != (2,) or applied.shape != (2,) or not np.isfinite(velocity).all() or not np.isfinite(applied).all():
            raise ValueError('invalid SAC velocity feedback')
        if final_waypoint and goal_distance <= c.tolerance:
            if np.linalg.norm(velocity) <= .1 and np.linalg.norm(applied) <= c.acceleration*elapsed:
                result.update(state='reached', reason='goal_tolerance_met')
            else:
                result.update(state='following_route', reason='braking_for_goal')
            return finish()
        grids = obstacle_grids(frame)
        if grids is None:
            return finish()
        turn = rotation(self.virtual_yaw)
        delta = turn.T @ (goal-pose)
        # Upstream _obs uses prev_action/last_cmd verbatim in its publication
        # frame. It is not an odometry velocity to rotate into the current frame.
        previous = frame.get('applied_policy_command')
        if previous is None:
            # Compatibility for direct callers; live dispatch supplies the exact
            # publication-frame command, including holds and rejected commands.
            previous_body = rotation(self.virtual_yaw if previous_yaw is None else previous_yaw).T @ applied
            previous = [*previous_body, frame.get('applied_policy_turn_rate', 0.)]
        previous = np.asarray(previous, dtype=float)
        if previous.shape != (3,) or not np.isfinite(previous).all():
            raise ValueError('invalid SAC previous published command')
        observation = np.r_[lidar_sectors(grids, pose, self.virtual_yaw),
                            min(10., np.linalg.norm(delta)), math.atan2(delta[1], delta[0]),
                            previous, np.linalg.norm(previous[:2])]
        action = self.policy.predict(observation)
        if action.shape != (3,) or not np.isfinite(action).all():
            raise ValueError('invalid SAC policy output')
        result.update(policy_observation=observation.tolist(), policy_action=action.tolist())
        desired = turn @ action[:2]
        # Manifest defines the learned action units; the mission can only cap them.
        policy_limit = np.linalg.norm(getattr(self.policy, 'action_scale', [.75, .75, 1.5])[:2])
        desired = self._limit(desired, min(c.max_speed, policy_limit))
        desired = self._limit(desired, min(c.max_speed, math.sqrt(2*c.acceleration*max(0., goal_distance-c.tolerance*.5))))
        command = applied + self._limit(desired-applied, c.acceleration*elapsed)
        command = self._limit(command, c.max_speed)
        # Obstacle avoidance belongs to the learned policy. Do not override its
        # action with a second geometric/braking controller after inference.
        # This display is a short held-command prediction, not an imagined SAC trajectory.
        points = []
        predicted = pose.copy()
        predicted_velocity = velocity.copy()
        for _ in range(12):
            before = predicted_velocity.copy()
            predicted_velocity += self._limit(command-predicted_velocity, c.acceleration*.1)
            predicted += (before+predicted_velocity)*.05
            points.append(predicted.copy())
        deviations = self._path_distance(np.asarray(points), route)
        if c.corridor_enabled and np.any(deviations > c.corridor*.5):
            result.update(state='recovering', reason='sac_command_outside_corridor')
            return finish()
        result.update(state='following_route', reason='sac_policy_ready', command_world=[*command.tolist(), 0.],
                      trajectory=np.asarray(points).tolist(), policy_turn_rate=float(action[2]),
                      policy_command_body=[*(turn.T @ command).tolist(), float(action[2])])
        return finish()
