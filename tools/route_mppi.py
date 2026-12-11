"""Route-guided local MPPI. Inputs distinguish observed support from absent hits.

No global reachability search, ROS dependency, host hardware or actuator access.
Velocities are world-frame metres/second; execution is a separate contract.
"""
from dataclasses import dataclass
import math
import heapq
import time

from route_dynamics import motion_step, stopping_displacement
from route_observations import current_grid

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.linalg import solve_triangular
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import shortest_path


@dataclass
class Config:
    samples: int = 512
    steps: int = 28
    dt: float = .1
    temperature: float = .3
    noise: float = .6
    noise_correlation_s: float = .7
    noise_forward_scale: float = .35
    noise_lateral_scale: float = .25
    blocked_confirmation_s: float = 1.5
    max_speed: float = .8
    acceleration: float = 1.
    pointcloud_ignore_radius: float = 0.
    pointcloud_density_radius: float = .15
    pointcloud_min_neighbors: int = 0
    radius: float = .38
    margin: float = .08
    tolerance: float = .18
    lookahead: float = 1.5
    corridor: float = 2.
    corridor_enabled: bool = True
    goal_weight: float = 12.
    running_goal_weight: float = 2.
    path_weight: float = 3.
    terminal_velocity_weight: float = 2.
    smoothness_weight: float = .08
    effort_weight: float = .05
    obstacle_weight: float = .08

    def validate(self):
        if (not 64 <= self.samples <= 2048 or not 8 <= self.steps <= 64
                or type(self.corridor_enabled) is not bool
                or not .025 <= self.dt <= .2
                or not isinstance(self.samples, int) or not isinstance(self.steps, int)
                or any(not math.isfinite(v) or (v < 0 if k.endswith('_weight') or k in ('margin', 'pointcloud_ignore_radius', 'pointcloud_min_neighbors') else v <= 0) for k, v in vars(self).items() if k != 'corridor_enabled')
                or any(v > 1000 for k, v in vars(self).items() if k.endswith('_weight'))
                or not .01 <= self.pointcloud_density_radius <= 2
                or type(self.pointcloud_min_neighbors) is not int or not 0 <= self.pointcloud_min_neighbors <= 100
                or self.pointcloud_ignore_radius > 2 or self.max_speed > 3 or self.radius > 2 or self.corridor > 10):
            raise ValueError('invalid MPPI configuration')


def grid_array(grid):
    w, h, res = grid['width'], grid['height'], grid['resolution']
    if (not isinstance(w, int) or not isinstance(h, int) or min(w, h) < 1
            or w*h > 250000 or not .025 <= res <= 1
            or len(grid['data']) != w*h
            or not np.isfinite(grid['origin']).all()):
        raise ValueError('invalid local grid')
    data = np.asarray(grid['data'], dtype=np.int16).reshape(h, w)
    if not np.isin(data, [-1, 0, 100]).all():
        raise ValueError('invalid grid labels')
    return data


class Planner:
    def __init__(self, config=None, seed=0):
        self.config = config or Config()
        self.config.validate()
        times = np.arange(self.config.steps)*self.config.dt
        covariance = np.exp(-.5*((times[:, None]-times[None, :])/self.config.noise_correlation_s)**2)+np.eye(self.config.steps)*.01
        self.noise_factor = np.linalg.cholesky(covariance)
        self.rng = np.random.default_rng(seed)
        self.reset()

    def reconfigure(self, config):
        """Replace numerical settings without restarting the navigation mission."""
        updated = Planner(config)
        for name in ('velocity', 'segment', 'route_progress', 'temporary_point',
                     'temporary_progress', 'temporary_completed', 'selected', 'identity',
                     'last_pose', 'last_time_ns', 'control_period', 'stall_since',
                     'best_remaining', 'filtered_velocity', 'rng'):
            setattr(updated, name, getattr(self, name))
        old_times = np.arange(self.config.steps)*self.config.dt
        new_times = np.arange(config.steps)*config.dt
        updated.nominal = np.stack([np.interp(new_times, old_times, self.nominal[:, axis], right=0.) for axis in range(2)], axis=1)
        updated.nominal = self._limit(updated.nominal, config.max_speed)
        return updated

    def reset(self):
        self.nominal = np.zeros((self.config.steps, 2))
        self.velocity = np.zeros(2)
        self.segment = 0
        self.route_progress = 0.
        self.temporary_point = None
        self.temporary_progress = None
        self.temporary_completed = False
        self.selected = None
        self.identity = None
        self.last_pose = None
        self.last_time_ns = None
        self.control_period = self.config.dt
        self.last_result = None
        self.stall_since = None
        self.corridor_mask = None
        self.approach_goal = None
        self.approach_min_speed = 0.
        self.best_remaining = math.inf
        self.filtered_velocity = np.zeros(2)
        self.astar_path = None

    def _astar(self, safe, start, goal, clearance, origin, res, pose, target,
               max_expansions=40000, time_budget_s=.04):
        """Bounded local A*: footprint-hard, preferred margin soft, no corner cuts."""
        h, w = safe.shape
        sx, sy = map(int, start)
        gx, gy = map(int, goal)
        if not (0 <= sx < w and 0 <= sy < h and safe[sy, sx]):
            return None, 'invalid_start'
        if not (0 <= gx < w and 0 <= gy < h and safe[gy, gx]):
            return None, 'no_local_path'
        if (sx, sy) == (gx, gy):
            return np.array([pose, target]), 'path_found'
        distance = np.full((h, w), np.inf)
        parent = np.full((h, w), -1, dtype=np.int32)
        distance[sy, sx] = 0.
        penalty = self._clearance_cost(clearance)
        queue = [(math.hypot(gx-sx, gy-sy)*res, 0., sy*w+sx)]
        expanded = 0
        deadline = time.monotonic()+time_budget_s
        while queue:
            _, cost, cursor = heapq.heappop(queue)
            y, x = divmod(cursor, w)
            if cost != distance[y, x]:
                continue
            if (x, y) == (gx, gy):
                points = []
                while cursor != sy*w+sx:
                    py, px = divmod(cursor, w)
                    points.append(origin+(np.array([px, py])+.5)*res)
                    cursor = int(parent[py, px])
                points.append(np.asarray(pose))
                points = np.array(points[::-1])
                points[-1] = target
                # Only remove collinear vertices; a geometric shortcut could
                # undo the margin preference A* deliberately planned around.
                keep = [0]
                for i in range(1, len(points)-1):
                    a, b = points[i]-points[keep[-1]], points[i+1]-points[i]
                    if abs(a[0]*b[1]-a[1]*b[0]) > 1e-10 or np.dot(a, b) <= 0:
                        keep.append(i)
                keep.append(len(points)-1)
                return points[keep], 'path_found'
            expanded += 1
            if expanded > max_expansions or (expanded % 64 == 0 and time.monotonic() > deadline):
                return None, 'search_limit'
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)):
                nx, ny = x+dx, y+dy
                if not (0 <= nx < w and 0 <= ny < h and safe[ny, nx]):
                    continue
                if dx and dy and not (safe[y, nx] and safe[ny, x]):
                    continue
                step = math.hypot(dx, dy)*res
                proposed = cost+step*(1.+.5*(penalty[y, x]+penalty[ny, nx]))
                if proposed >= distance[ny, nx]:
                    continue
                distance[ny, nx] = proposed
                parent[ny, nx] = cursor
                heapq.heappush(queue, (proposed+math.hypot(gx-nx, gy-ny)*res, proposed, ny*w+nx))
        return None, 'no_local_path'

    @staticmethod
    def _path_is_safe(path, safe, origin, res):
        h, w = safe.shape
        for a, b in zip(path[:-1], path[1:]):
            points = np.linspace(a, b, max(2, math.ceil(np.linalg.norm(b-a)/(res*.35))+1))
            indices = np.floor((points-origin)/res).astype(int)
            if not ((indices[:, 0] >= 0)&(indices[:, 0] < w)&(indices[:, 1] >= 0)&(indices[:, 1] < h)).all():
                return False
            if not safe[indices[:, 1], indices[:, 0]].all():
                return False
        return True

    def _cached_astar(self, pose, target, safe, origin, res, horizon):
        path = self.astar_path
        if path is None or len(path) < 2 or np.linalg.norm(path[-1]-target) > horizon:
            self.astar_path = None
            return None
        delta = np.diff(path, axis=0)
        t = np.clip(np.sum((pose-path[:-1])*delta, axis=1)/np.maximum(np.sum(delta**2, axis=1), 1e-12), 0., 1.)
        projections = path[:-1]+t[:, None]*delta
        closest = int(np.argmin(np.linalg.norm(projections-pose, axis=1)))
        updated = np.vstack((pose, projections[closest], path[closest+1:], target))
        updated = updated[np.r_[True, np.linalg.norm(np.diff(updated, axis=0), axis=1) > 1e-7]]
        if len(updated) < 2 or not self._path_is_safe(updated, safe, origin, res):
            self.astar_path = None
            return None
        return updated

    @staticmethod
    def _reachable(free, start):
        h, w = free.shape
        distance = np.full((h, w), -1, dtype=np.int32)
        parent = np.full((h, w), -1, dtype=np.int32)
        x, y = start
        if not (0 <= x < w and 0 <= y < h and free[y, x]):
            return distance, parent
        # Build the same eight-neighbour graph with vectorized edges, then run
        # its shortest-path search in SciPy rather than visiting ~40k cells in
        # Python on every observation. Diagonals still require both side cells.
        rows, columns = [], []
        indices = np.arange(h*w).reshape(h, w)
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, 1), (1, -1), (-1, -1)):
            ys = slice(max(0, -dy), min(h, h-dy))
            xs = slice(max(0, -dx), min(w, w-dx))
            yd = slice(max(0, dy), min(h, h+dy))
            xd = slice(max(0, dx), min(w, w+dx))
            allowed = free[ys, xs] & free[yd, xd]
            if dx and dy:
                allowed &= free[ys, xd] & free[yd, xs]
            rows.append(indices[ys, xs][allowed])
            columns.append(indices[yd, xd][allowed])
        rows, columns = np.concatenate(rows), np.concatenate(columns)
        graph = csr_matrix((np.ones(len(rows)), (rows, columns)), shape=(h*w, h*w))
        length, previous = shortest_path(graph, method='D', directed=True, indices=y*w+x,
                                         unweighted=True, return_predecessors=True)
        reached = np.isfinite(length)
        distance.ravel()[reached] = length[reached].astype(np.int32)
        parent.ravel()[previous >= 0] = previous[previous >= 0]
        return distance, parent

    def _target(self, route, pose, lookahead=None):
        horizon = self.config.lookahead if lookahead is None else lookahead
        capture = min(max(.35, self.config.tolerance+.1), horizon*.6)
        lengths = np.linalg.norm(np.diff(route, axis=0), axis=1)
        arc = np.concatenate(([0.], np.cumsum(lengths)))
        # Completion is observational only. It must not teleport the robot's
        # route progress or change the direction used to select the next point.
        self.temporary_completed = bool(self.temporary_point is not None
                                        and np.linalg.norm(pose-self.temporary_point) <= capture)
        # Advance only through the current segment; self-intersections cannot jump progress.
        while self.segment < len(route)-2:
            a, b = route[self.segment:self.segment+2]
            delta = b-a
            if np.linalg.norm(delta) < 1e-9:
                self.segment += 1
                continue
            t = np.dot(pose-a, delta)/max(np.dot(delta, delta), 1e-12)
            lateral = np.linalg.norm(pose-(a+np.clip(t, 0, 1)*delta))
            next_delta = route[self.segment+2]-b
            next_t = np.dot(pose-b, next_delta)/max(np.dot(next_delta, next_delta), 1e-12)
            next_lateral = np.linalg.norm(pose-(b+np.clip(next_t, 0, 1)*next_delta))
            physically_on_next = (t > 0 and next_t > 0 and next_lateral <= capture
                                  and next_lateral+1e-6 < lateral)
            if not physically_on_next and (t < 1 or (self.config.corridor_enabled and lateral > self.config.corridor/2)):
                break
            self.segment += 1
        a, b = route[self.segment:self.segment+2]
        delta = b-a
        t = np.clip(np.dot(pose-a, delta)/max(np.dot(delta, delta), 1e-12), 0, 1)
        self.route_progress = max(self.route_progress, float(arc[self.segment]+t*lengths[self.segment]))
        remaining = arc[-1]-self.route_progress
        if remaining <= 1e-9:
            return route[-1].copy()
        end = self.route_progress+min(remaining, horizon)
        index = min(np.searchsorted(arc, end, side='right')-1, len(lengths)-1)
        fraction = (end-arc[index])/max(lengths[index], 1e-12)
        self.temporary_point = route[index]+fraction*(route[index+1]-route[index])
        self.temporary_progress = float(end)
        return self.temporary_point.copy()

    @staticmethod
    def _limit(vectors, limit):
        length = np.linalg.norm(vectors, axis=-1, keepdims=True)
        return vectors*np.minimum(1., limit/np.maximum(length, 1e-12))

    def _shift(self, elapsed):
        # Warm start follows elapsed simulation time, not planner call count.
        t = np.arange(self.config.steps, dtype=float)
        shift = elapsed/self.config.dt
        self.nominal = np.stack([np.interp(t+shift, t, self.nominal[:, axis],
                                          right=0.) for axis in range(2)], axis=1)

    def _rollout(self, controls, pose, initial_velocity, origin, res, clearance):
        c = self.config
        count = len(controls)
        positions = np.zeros((count, c.steps, 2))
        applied = np.zeros_like(controls)
        p = np.broadcast_to(pose, (count, 2)).copy()
        velocity = np.broadcast_to(initial_velocity, (count, 2)).copy()
        command = np.broadcast_to(self.velocity, (count, 2)).copy()
        safe = np.ones(count, dtype=bool)
        minimum = np.full(count, np.inf)
        h, w = clearance.shape
        # Measured speed may exceed the configured target limit. Predict its braking,
        # but never turn that observed state into an out-of-bounds command.
        substeps = max(1, math.ceil(max(c.max_speed, np.linalg.norm(initial_velocity))*max(c.dt, getattr(self, 'prediction_delay_s', 0.))/(res*.4)))
        sampling_budget_exceeded = substeps > 128
        substeps = min(substeps, 128)
        def check_position():
            nonlocal safe, minimum
            index = np.floor((p-origin)/res).astype(int)
            inside = (index[:,0]>=0)&(index[:,1]>=0)&(index[:,0]<w)&(index[:,1]<h)
            d = clearance[np.clip(index[:,1],0,h-1),np.clip(index[:,0],0,w-1)]
            permitted = np.ones(count,dtype=bool) if self.corridor_mask is None else self.corridor_mask[np.clip(index[:,1],0,h-1),np.clip(index[:,0],0,w-1)]
            safe &= inside & (d >= c.radius) & permitted
            minimum = np.minimum(minimum,d)
        check_position()
        if sampling_budget_exceeded:
            safe[:] = False
            return positions, applied, safe, minimum
        def advance(target, duration=None, constant=False):
            nonlocal p, velocity
            interval = (c.dt if duration is None else duration)/substeps
            for _ in range(substeps):
                if constant:
                    p += velocity*interval
                else:
                    delta, velocity = motion_step(velocity,target,c.acceleration,interval)
                    p += delta
                check_position()
        # Plans are executed after acquisition/solve/publication, not at the
        # timestamp of their source pose. Sweep the measured motion during that
        # delay before applying candidate controls; margin remains a soft cost.
        delay = getattr(self, 'prediction_delay_s', 0.)
        if delay > 0:
            advance(velocity, delay, constant=True)
        for step in range(c.steps):
            desired = self._limit(controls[:, step], c.max_speed)
            if self.approach_goal is not None:
                goal, radius = self.approach_goal
                remaining = np.maximum(0., np.linalg.norm(p-goal, axis=1)-radius*.5)
                bound = np.minimum(c.max_speed, np.minimum(np.sqrt(2*c.acceleration*remaining),
                                   c.max_speed*remaining/max(.4, c.max_speed)))
                bound = np.maximum(bound, self.approach_min_speed)
                desired = self._limit(desired, bound[:, None])
            command += self._limit(desired-command, c.acceleration*(self.control_period if step == 0 else c.dt))
            command = self._limit(command, c.max_speed)
            applied[:, step] = command
            advance(command)
            positions[:, step] = p
        # Check an actual braking tail from each terminal state. A narrow region
        # visited earlier does not require the terminal speed's stopping distance.
        stop = stopping_displacement(velocity,c.acceleration)
        end = p+stop
        possible = np.isfinite(end).all(axis=1) & (end[:,0]>=origin[0]) & (end[:,1]>=origin[1]) & (end[:,0]<origin[0]+w*res) & (end[:,1]<origin[1]+h*res)
        safe &= possible
        lengths = np.linalg.norm(np.where(possible[:,None],stop,0.),axis=1)
        needed = max(1,math.ceil(float(lengths.max())/(res*.4)))
        if needed > 20000:
            safe[:] = False
            return positions, applied, safe, minimum
        delta = np.where(possible[:,None],stop/needed,0.)
        for _ in range(needed):
            p += delta
            check_position()
        return positions, applied, safe, minimum

    def _reference(self, path, goal_radius=0., stop_at_end=True, speed_limit=None, extrapolate=True):
        arc = np.concatenate(([0.], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))))
        times = np.arange(self.config.steps+1)*self.config.dt
        max_speed = self.config.max_speed if speed_limit is None else min(self.config.max_speed, speed_limit)
        distance = np.minimum(arc[-1], times*max_speed)
        if goal_radius > 0 and stop_at_end:
            distance = np.zeros(self.config.steps+1)
            for step in range(self.config.steps):
                remaining = max(0., arc[-1]-distance[step]-goal_radius*.5)
                speed = min(max_speed,
                            math.sqrt(2*self.config.acceleration*remaining),
                            max_speed*remaining/max(.4, max_speed))
                distance[step+1] = min(arc[-1], distance[step]+speed*self.config.dt)
        points = np.stack([np.interp(distance, arc, path[:, axis]) for axis in range(2)], axis=1)
        if not stop_at_end and extrapolate:
            # A rolling guide is a pass-through point. Extrapolation is only a
            # proposal; all predicted motion still goes through collision checks.
            distance = times*max_speed
            points = np.stack([np.interp(distance, arc, path[:, axis]) for axis in range(2)], axis=1)
            direction = path[-1]-path[-2] if len(path) > 1 else np.zeros(2)
            direction = direction/max(np.linalg.norm(direction), 1e-12)
            points += np.maximum(0., distance-arc[-1])[:, None]*direction
        return np.diff(points, axis=0)/self.config.dt

    @staticmethod
    def _path_distance(positions, path):
        """Distance to continuous segments, independent of vertex spacing."""
        distance = np.full(positions.shape[:-1], np.inf)
        for a, b in zip(path[:-1], path[1:]):
            delta = b-a
            t = np.clip(np.sum((positions-a)*delta, axis=-1)/max(np.dot(delta, delta), 1e-12), 0., 1.)
            distance = np.minimum(distance, np.linalg.norm(positions-a-t[..., None]*delta, axis=-1))
        return np.linalg.norm(positions-path[0], axis=-1) if len(path) == 1 else distance

    @staticmethod
    def _ordered_path_cost(positions, path, pose):
        """Continuous arc projection with a displacement-bounded search window.

        Crossings cannot jump to distant segments; reverse progress and excess
        travel are penalized relative to the ordered local guide, including A*.
        """
        lengths=np.linalg.norm(np.diff(path,axis=0),axis=1)
        arc=np.concatenate(([0.],np.cumsum(lengths)))
        count=positions.shape[0]
        progress=np.zeros(count)
        reverse=np.zeros(count)
        travel=np.zeros(count)
        previous=np.broadcast_to(pose,(count,2))
        for point in positions.transpose(1,0,2):
            step=np.linalg.norm(point-previous,axis=1)
            reach=2*step+.05
            lower=np.maximum(0.,progress-reach)
            upper=np.minimum(arc[-1],progress+reach)
            best=np.full(count,np.inf); selected=progress.copy()
            for j,(a,b) in enumerate(zip(path[:-1],path[1:])):
                if lengths[j]<1e-12: continue
                lo=np.maximum(lower,arc[j]); hi=np.minimum(upper,arc[j+1])
                projection=arc[j]+np.sum((point-a)*(b-a),axis=1)/lengths[j]
                value=np.minimum(np.maximum(projection,lo),hi)
                candidate=a+(value-arc[j])[:,None]*(b-a)/lengths[j]
                error=np.sum((candidate-point)**2,axis=1)
                choose=(lo<=hi)&(error<best)
                best=np.where(choose,error,best);selected=np.where(choose,value,selected)
            reverse+=np.maximum(0.,progress-selected)
            progress=selected;travel+=step;previous=point
        return reverse**2+np.maximum(0.,travel-progress)**2

    @staticmethod
    def _goal_error(positions, goal, radius):
        return np.maximum(0., np.linalg.norm(positions-goal, axis=-1)-radius)

    def _clearance_cost(self, clearance):
        # Actual footprint is a hard constraint. Margin is only a preferred
        # path clearance: entering this band increases cost, never vetoes motion.
        c = self.config
        gap = clearance-c.radius
        deficit = np.maximum(0., c.margin-gap)/max(c.margin, .01)
        return c.obstacle_weight*(1./np.maximum(gap, .02)+deficit**2/.02)

    def _sample_noise(self, reference, exploration_scale=1.):
        # A full-rank smooth Gaussian in route tangent/normal coordinates. This
        # changes the actual proposal, not just the trajectories we draw.
        c = self.config
        length = np.linalg.norm(reference, axis=1)
        tangent = np.zeros_like(reference)
        direction = np.array([1., 0.])
        for t in range(c.steps):
            if length[t] > 1e-9: direction = reference[t]/length[t]
            tangent[t] = direction
        normal = np.stack((-tangent[:, 1], tangent[:, 0]), axis=1)
        sigma = np.array([min(c.noise, c.max_speed*c.noise_forward_scale), min(c.noise, c.max_speed*c.noise_lateral_scale)])*exploration_scale
        white = self.rng.normal(size=(c.samples, c.steps, 2))
        local = np.einsum('ij,njk->nik', self.noise_factor, white)*sigma
        noise = local[:, :, :1]*tangent+local[:, :, 1:]*normal
        # The prior is the route-following reference, rather than a zero-speed
        # distribution. Q is centered on the warm start; P on this reference.
        shifted = self.nominal-reference
        nominal_local = np.stack((np.sum(shifted*tangent, axis=1),
                                  np.sum(shifted*normal, axis=1)), axis=1)/sigma
        whitened_nominal = solve_triangular(self.noise_factor, nominal_local, lower=True)
        correction = c.temperature*np.sum(whitened_nominal[None]*white, axis=(1, 2))
        return noise, correction

    def _shortcut(self, path, origin, res, clearance):
        result = [path[0]]
        current = 0
        h, w = clearance.shape
        while current < len(path)-1:
            for end in range(len(path)-1, current, -1):
                count = max(2, int(math.ceil(np.linalg.norm(path[end]-path[current])/(res*.4)))+1)
                points = np.linspace(path[current], path[end], count)
                index = np.floor((points-origin)/res).astype(int)
                inside = (index[:, 0] >= 0)&(index[:, 1] >= 0)&(index[:, 0] < w)&(index[:, 1] < h)
                if (inside.all() and (clearance[index[:, 1], index[:, 0]] >= self.config.radius).all()
                        and (self.corridor_mask is None or self.corridor_mask[index[:, 1], index[:, 0]].all())):
                    break
            result.append(path[end]);current=end
        return np.asarray(result)

    def plan(self, frame, mission):
        started = time.monotonic()
        c = self.config
        self.prediction_delay_s = min(.3, max(0., float(frame.get('prediction_delay_s', 0.))))
        identity = (tuple(frame.get('generation', [])), frame.get('resets', 0), frame.get('source_epoch', 0), mission['id'])
        expected = (tuple(mission['generation']), mission['resets'], mission['source_epoch'])
        if identity[:3] != expected or frame.get('state') != 'tracking':
            self.reset()
            return {'state': 'localization_lost', 'command_world': [0., 0., 0.], 'trajectory': [], 'reason': 'session_changed_or_not_tracking'}
        if self.identity != identity:
            self.reset()
            self.identity = identity
        if frame.get('applied_command_world') is not None:
            applied_command = np.asarray(frame['applied_command_world'], dtype=float)
            if applied_command.shape != (2,) or not np.isfinite(applied_command).all():
                raise ValueError('invalid applied command')
            self.velocity = applied_command.copy()
        route = np.asarray(mission['route'], dtype=float)
        if route.ndim != 2 or route.shape[1] != 2 or not 2 <= len(route) <= 256 or not np.isfinite(route).all():
            raise ValueError('route must contain 2..256 finite XY points')
        pose = np.asarray(frame['position_m'][:2], dtype=float)
        if not np.isfinite(pose).all():
            raise ValueError('invalid pose')
        if self.last_time_ns == frame['time_ns'] and self.last_result is not None:
            return dict(self.last_result)
        measured_velocity = np.zeros(2)
        elapsed = c.dt
        if self.last_time_ns is not None:
            elapsed = (frame['time_ns']-self.last_time_ns)*1e-9
            if elapsed <= 0 or elapsed > 1:
                self.nominal.fill(0)
                self.velocity.fill(0)
                elapsed = c.dt
            elif self.last_pose is not None:
                observed = (pose-self.last_pose)/elapsed
                alpha = elapsed/(.15+elapsed)
                self.filtered_velocity += alpha*(observed-self.filtered_velocity)
                # Filtering is useful for presentation, but delays the state used
                # by collision/braking prediction by roughly 150 ms. Use the
                # latest measured interval for that prediction instead.
                measured_velocity = observed.copy()
                self._shift(elapsed)
        if frame.get('measured_velocity_world') is not None:
            latest_velocity = np.asarray(frame['measured_velocity_world'], dtype=float)
            if latest_velocity.shape != (2,) or not np.isfinite(latest_velocity).all():
                raise ValueError('invalid measured velocity')
            measured_velocity = latest_velocity
        self.control_period = min(.2, max(.01, elapsed))
        self.last_pose, self.last_time_ns = pose.copy(), frame['time_ns']
        requested = route[-1]
        horizon = min(c.lookahead, max(.25, c.max_speed*c.steps*c.dt*.7))
        target = self._target(route, pose, horizon)
        result = {'mission_id': mission['id'], 'generation': frame['generation'], 'resets': frame.get('resets', 0),
                  'config': vars(c).copy(), 'config_revision': mission.get('config_revision', 0),
                  'source_epoch': frame.get('source_epoch', 0), 'sequence': frame['sequence'], 'time_ns': frame['time_ns'],
                  'state': 'waiting_for_observation', 'reason': 'waiting_for_observed_ground_support', 'route': route.tolist(), 'segment': self.segment,
                  'goal': requested.tolist(), 'local_goal': target.tolist(), 'effective_goal': None,
                  'remaining_distance': float(np.linalg.norm(requested-pose)), 'command_world': [0., 0., 0.],
                  'trajectory': [], 'sample_trajectories': [], 'local_path': [], 'controller_goal': None,
                  'path_source': 'route', 'fallback_reason': None, 'fallback_state': None,
                  'prediction_delay_s': self.prediction_delay_s}
        def finish():
            result['compute_ms'] = (time.monotonic()-started)*1000
            self.velocity = np.asarray(result['command_world'][:2], dtype=float)
            self.last_result = dict(result)
            return result
        # Arrival is a pose/velocity check against the authored goal, not against
        # whichever temporary free cell happened to be selected this frame.
        final_segment = self.segment == len(route)-2
        if final_segment and result['remaining_distance'] <= c.tolerance:
            self.nominal.fill(0)
            settled = np.linalg.norm(measured_velocity) <= .1 and np.linalg.norm(self.velocity) <= c.acceleration*self.control_period
            brake = self.velocity+self._limit(-self.velocity, c.acceleration*self.control_period)
            result.update(state='reached' if settled else 'following_route',
                          reason='goal_tolerance_met' if settled else 'braking_for_goal',
                          command_world=[*([0., 0.] if settled else brake.tolist()), 0.])
            return finish()
        support_grid = frame.get('support_grid') or frame.get('grid')
        if support_grid is None:
            result['reason'] = 'waiting_for_local_grid'
            return finish()
        support = grid_array(support_grid)
        origin = np.asarray(support_grid['origin'], dtype=float)
        res = support_grid['resolution']
        h, w = support.shape
        yy, xx = np.mgrid[:h, :w]
        centers = origin+(np.stack((xx, yy), axis=-1)+.5)*res
        # Corridor is a permission boundary, never evidence of traversable ground.
        deviation = np.full((h, w), np.inf)
        distance_ahead = 0.
        local_segments = []
        for a, b in zip(route[self.segment:-1], route[self.segment+1:]):
            local_segments.append((a, b))
            distance_ahead += np.linalg.norm(b-a)
            if distance_ahead > horizon+c.max_speed*c.steps*c.dt+c.corridor:
                break
        for a, b in local_segments:
            delta = b-a
            t = np.clip(np.sum((centers-a)*delta, axis=-1)/max(np.dot(delta, delta), 1e-12), 0, 1)
            deviation = np.minimum(deviation, np.linalg.norm(centers-(a+t[..., None]*delta), axis=-1))
        # Route corridor constrains the center trajectory. Footprint inflation
        # applies to observed obstacles and the local window, not to this preference band.
        self.corridor_mask = deviation <= c.corridor/2 if c.corridor_enabled else np.ones((h, w), dtype=bool)
        free = np.ones((h, w), dtype=bool)
        try:
            live = current_grid(frame)
        except (ValueError, TypeError):
            result['reason'] = 'invalid_current_collision_observations'
            return finish()
        if live is not None:
            pair = {'grid': live, 'raw_grid': live, 'sequence': frame['sequence']}
            result['obstacle_source'] = 'current_returns'
        else:
            denoise = frame.get('denoise') or {}
            pair = denoise.get('result') if denoise.get('state') == 'ready' else None
            if (not pair or tuple(pair.get('generation', [])) != identity[0] or pair.get('resets', 0) != identity[1]
                    or pair.get('source_epoch', 0) != identity[2] or not 0 <= frame['time_ns']-pair['time_ns'] <= 300_000_000
                    or pair['sequence'] > frame['sequence']):
                result['reason'] = 'waiting_for_fresh_denoised_obstacles'
                return finish()
        obstacle_grid = pair['grid']
        obstacles = grid_array(obstacle_grid)
        ox = np.floor((centers[..., 0]-obstacle_grid['origin'][0])/obstacle_grid['resolution']).astype(int)
        oy = np.floor((centers[..., 1]-obstacle_grid['origin'][1])/obstacle_grid['resolution']).astype(int)
        inside = (ox >= 0)&(oy >= 0)&(ox < obstacles.shape[1])&(oy < obstacles.shape[0])
        obstacle_at = obstacles[np.clip(oy, 0, obstacles.shape[0]-1), np.clip(ox, 0, obstacles.shape[1]-1)]
        # Unknown ground is not an obstacle. Only observed hits constrain motion.
        hits = inside & (obstacle_at == 100)
        free &= ~hits
        # Collision constraints use only the selected filtered obstacle view.
        # Padding makes the observed-window boundary an obstacle too.
        clearance = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]*res-res*math.sqrt(2)/2
        safe = (clearance >= c.radius)&self.corridor_mask
        start = np.floor((pose-origin)/res).astype(int)
        distance, parent = self._reachable(safe, start)
        candidates = np.argwhere(distance >= 0)
        if not len(candidates):
            inside_start = 0 <= start[0] < w and 0 <= start[1] < h
            if not inside_start:
                result['reason'] = 'pose_outside_local_window'
            else:
                x, y = start
                support_clearance = distance_transform_edt(np.pad(support == 0, 1))[1:-1, 1:-1]*res-res*math.sqrt(2)/2
                obstacle_clearance = distance_transform_edt(~hits)*res-res*math.sqrt(2)/2 if hits.any() else np.full_like(clearance, np.inf)
                result['constraint_diagnostics'] = {
                    'required_clearance_m': c.radius,
                    'ground_clearance_m': max(0., float(support_clearance[y, x])),
                    'route_deviation_m': float(deviation[y, x]),
                    'corridor_half_width_m': c.corridor/2,
                    'obstacle_clearance_m': float(obstacle_clearance[y, x]) if hits.any() else None}
                if obstacle_clearance[y, x] < c.radius:
                    result.update(state='recovering', reason='obstacle_overlaps_current_footprint')
                elif clearance[y, x] < c.radius:
                    result['reason'] = 'local_window_limits_footprint'
                elif not self.corridor_mask[y, x]:
                    result.update(state='recovering', reason='outside_route_corridor')
                else:
                    result.update(state='recovering', reason='inconsistent_local_constraints')
            return finish()
        points = origin+(candidates[:, ::-1]+.5)*res
        score = np.linalg.norm(points-target, axis=1)
        best = int(np.argmin(score+distance[candidates[:, 0], candidates[:, 1]]*res*.005))
        selected = points[best]
        target_index = np.floor((target-origin)/res).astype(int)
        if (0 <= target_index[0] < w and 0 <= target_index[1] < h
                and distance[target_index[1], target_index[0]] >= 0):
            selected = target.copy()
        # Hysteresis preserves a still-safe target unless a new one is materially closer.
        if self.selected is not None and np.linalg.norm(selected-target) > c.tolerance:
            old = np.floor((self.selected-origin)/res).astype(int)
            if (0 <= old[0] < w and 0 <= old[1] < h and distance[old[1], old[0]] >= 0
                    and np.linalg.norm(self.selected-target) <= score[best]+.12):
                selected = self.selected
        self.selected = selected.copy()
        result['effective_goal'] = selected.tolist()
        target_inside = np.all(target >= origin)&np.all(target < origin+np.array([w, h])*res)
        final_segment = self.segment == len(route)-2
        substitute = np.linalg.norm(selected-target) > 1e-6
        # Distinguish observed obstacles from the finite local-window boundary.
        # This diagnostic mask remains bounded to this local window.
        obstacle_clearance = distance_transform_edt(~hits)*res-res*math.sqrt(2)/2 if hits.any() else np.full_like(clearance, np.inf)
        obstacle_limited = False
        can_approach_goal = False
        if target_inside and substitute:
            geometry_free = obstacle_clearance >= c.radius
            geometry_distance, _ = self._reachable(geometry_free, start)
            obstacle_limited = geometry_distance[target_index[1], target_index[0]] < 0
            goal_index = np.floor((requested-origin)/res).astype(int)
            if final_segment and 0 <= goal_index[0] < w and 0 <= goal_index[1] < h:
                best_goal_distance = np.min(np.linalg.norm(points-requested, axis=1))
                can_approach_goal = (geometry_distance[goal_index[1], goal_index[0]] < 0
                    and np.linalg.norm(selected-requested) <= best_goal_distance+c.tolerance)
        if result['remaining_distance'] < self.best_remaining-.05:
            self.best_remaining = result['remaining_distance']
            self.stall_since = None
        if np.linalg.norm(selected-pose) <= c.tolerance and substitute:
            self.nominal.fill(0)
            if not obstacle_limited:
                self.stall_since = None
                result.update(state='waiting_for_observation', reason='local_window_limits_progress')
            else:
                if self.stall_since is None:
                    self.stall_since = frame['time_ns']
                stalled = frame['time_ns']-self.stall_since >= c.blocked_confirmation_s*1e9
                stopped = np.linalg.norm(measured_velocity) <= .1
                if stalled and stopped:
                    result.update(state='approached' if can_approach_goal else 'blocked',
                                  reason='closest_known_local_safe_position' if can_approach_goal else 'observed_obstacle_limits_progress')
                else:
                    result.update(state='recovering', reason='confirming_local_obstacle_limit')
            return finish()
        self.stall_since = None
        # Backtrack the local connected path, giving MPPI guidance around obstacles.
        index = np.floor((selected-origin)/res).astype(int)
        path = [selected]
        cursor = int(index[1]*w+index[0])
        for _ in range(w*h):
            y, x = divmod(cursor, w)
            previous = parent[y, x]
            if previous < 0:
                break
            cursor = int(previous)
            py, px = divmod(cursor, w)
            path.append(origin+(np.array([px, py])+.5)*res)
        path = np.array(path[::-1])
        path[0] = pose
        path = self._shortcut(path, origin, res, clearance)
        def optimize(path, reset_reference=False, allow_sample_fallback=False):
            result.pop('effective_samples', None)
            path_distance = np.concatenate(([0.], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))))
            distance_to_attractor = min(horizon, path_distance[-1])
            attractor = np.array([np.interp(distance_to_attractor, path_distance, path[:, axis]) for axis in range(2)])
            shown = path[::max(1, math.ceil(len(path)/127))].tolist()
            if shown[-1] != path[-1].tolist(): shown.append(path[-1].tolist())
            result.update(local_path=shown, controller_goal=attractor.tolist())
            terminal_goal = final_segment and np.linalg.norm(selected-requested) < 1e-6
            goal_radius = c.tolerance if terminal_goal else min(max(c.tolerance, .25), horizon*.5)
            # A* is a finite local route. Follow its segments at a speed that
            # permits acceleration-limited direction changes; never extrapolate
            # its last grid segment into unobserved space.
            astar_guided = result['path_source'] in ('astar', 'astar_cached')
            astar_speed = math.sqrt(c.acceleration*max(.05, c.radius)*.5) if astar_guided else None
            reference = self._reference(path, goal_radius, stop_at_end=terminal_goal or substitute,
                                        speed_limit=astar_speed, extrapolate=not astar_guided)
            # Keep exploration available around observed obstacles. Unknown-space
            # boundaries are still collision constraints, not evidence of obstacles.
            near_obstacle = bool(hits.any() and np.any(self._path_distance(centers[hits], path) < c.radius+c.margin+.3))
            ratio = min(1., np.linalg.norm(attractor-pose)/max(.4, c.max_speed))
            proximity = 1.-ratio*ratio*(3.-2.*ratio)
            conservative = 0. if near_obstacle else proximity
            exploration_scale = 1.-.75*conservative
            self.approach_goal = (attractor.copy(), goal_radius) if (terminal_goal or substitute) and not near_obstacle else None
            self.approach_min_speed = 0.
            if reset_reference or np.linalg.norm(self.nominal) < 1e-8:
                self.nominal = reference.copy()
            noise, correction = self._sample_noise(reference, exploration_scale)
            controls = self.nominal[None]+noise
            positions, applied, valid, margins = self._rollout(controls, pose, measured_velocity, origin, res, clearance)
            shown_indices = np.linspace(0, c.samples-1, min(16, c.samples), dtype=int)
            result.update(sample_trajectories=positions[shown_indices].tolist(),
                          sample_validity=valid[shown_indices].tolist(), valid_samples=int(valid.sum()),
                          total_samples=c.samples, sampling='route_frame_smooth_gaussian')
            if not valid.any():
                return 'optimizer_no_safe_sample'
            if terminal_goal or substitute or astar_guided:
                goal_error = self._goal_error(positions, attractor, goal_radius if not astar_guided else min(goal_radius, .2))
            else:
                tangent = path[-1]-path[-2]
                tangent /= max(np.linalg.norm(tangent), 1e-12)
                goal_error = np.maximum(0., np.sum((attractor-positions)*tangent, axis=-1))
            cost = c.goal_weight*goal_error[:, -1]**2
            # Local path alignment, not only attraction to a single point.
            path_error = np.maximum(0., self._path_distance(positions, path)-.1)
            cost += c.path_weight*c.dt*np.sum(path_error**2, axis=1)
            changes = np.diff(np.concatenate((np.broadcast_to(self.velocity, (c.samples, 1, 2)), applied), axis=1), axis=1)
            cost += c.smoothness_weight*np.sum(changes**2, axis=(1, 2))
            # Exact proposal correction for the smooth route-frame Gaussian above.
            cost += correction
            cost += self._clearance_cost(margins)
            cost[~valid] = np.inf
            weights = np.exp(-(cost-np.min(cost))/c.temperature)
            weights /= weights.sum()
            result['effective_samples'] = max(1., min(float(c.samples), float(1./np.sum(weights**2))))
            updated = self._limit(self.nominal+np.sum(weights[:, None, None]*noise, axis=0), c.max_speed)
            final_path, final_controls, final_safe, _ = self._rollout(updated[None], pose, measured_velocity, origin, res, clearance)
            # Averaging distinct safe manoeuvres can cross an obstacle. A* gets
            # the first retry; after that, preserve one feasible sampled manoeuvre
            # rather than averaging it away. Re-run its complete braking check.
            sample_selected = False
            if not final_safe[0] and allow_sample_fallback:
                best_sample = int(np.argmin(cost))
                updated = controls[best_sample].copy()
                final_path, final_controls, final_safe, _ = self._rollout(updated[None], pose, measured_velocity, origin, res, clearance)
                sample_selected = bool(final_safe[0])
            if not final_safe[0]:
                return 'weighted_trajectory_failed_collision_check'
            result.update(state='approaching' if substitute else 'following_route', reason='safe_sample_plan_ready' if sample_selected else 'local_plan_ready',
                          command_world=[*final_controls[0, 0].tolist(), 0.], trajectory=final_path[0].tolist())
            self.nominal = updated.copy()
            return None

        failure = optimize(path, reset_reference=self.astar_path is not None)
        if failure is None:
            self.astar_path = None
        else:
            result['fallback_reason'] = failure
            fallback = self._cached_astar(pose, selected, safe, origin, res, horizon)
            if fallback is not None:
                state = 'following_cached_path'
                source = 'astar_cached'
            else:
                fallback, state = self._astar(safe, start, index, clearance, origin, res, pose, selected)
                source = 'astar'
            result['fallback_state'] = state
            if fallback is not None and self._path_is_safe(fallback, safe, origin, res):
                result['path_source'] = source
                failure = optimize(fallback, reset_reference=True, allow_sample_fallback=True)
                if failure is None:
                    if source == 'astar':
                        self.astar_path = fallback.copy()
                    if result['reason'] == 'local_plan_ready':
                        result['reason'] = 'astar_guided_plan_ready'
            if failure is not None:
                self.nominal.fill(0)
                result.update(state='recovering', reason=failure, command_world=[0., 0., 0.], trajectory=[])
        return finish()
