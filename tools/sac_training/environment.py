"""Fast collision-exact 2-D training for Arena's virtual-yaw translation adapter."""
import math
import numpy as np
import gymnasium as gym
from gymnasium import spaces


def limit(value, maximum):
    return value*min(1., maximum/max(float(np.linalg.norm(value)), 1e-12))


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s], [s, c]])


class World:
    def __init__(self, half=8., boxes=(), circles=()):
        self.half = half
        self.boxes = np.asarray(boxes, dtype=float).reshape(-1, 4)  # xmin,ymin,xmax,ymax
        self.circles = np.asarray(circles, dtype=float).reshape(-1, 3)
        polygons = [np.array([[-half, -half], [half, -half], [half, half], [-half, half]])]
        polygons += [np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]]) for x0, y0, x1, y1 in self.boxes]
        self.a = np.concatenate(polygons)
        self.b = np.concatenate([np.roll(p, -1, axis=0) for p in polygons])
        self.edges = self.b-self.a

    def clearance(self, p):
        distance = self.half-float(np.max(np.abs(p)))
        if len(self.boxes):
            lo, hi = self.boxes[:, :2], self.boxes[:, 2:]
            outside = np.linalg.norm(np.maximum(np.maximum(lo-p, p-hi), 0.), axis=1)
            inside = np.minimum(p-lo, hi-p).min(axis=1)
            distance = min(distance, float(np.where(inside >= 0., -inside, outside).min()))
        if len(self.circles):
            distance = min(distance, float((np.linalg.norm(self.circles[:, :2]-p, axis=1)-self.circles[:, 2]).min()))
        return distance

    def swept_clearance(self, start, end):
        """Exact circle-sweep clearance against line segments, rectangles and circles."""
        delta = end-start
        length2 = max(float(delta@delta), 1e-16)
        answer = min(self.clearance(start), self.clearance(end))
        # Minimum segment-segment distance is endpoint-edge distance unless they cross.
        t = np.clip(np.sum((start-self.a)*self.edges, axis=1)/np.sum(self.edges**2, axis=1), 0., 1.)
        u = np.clip(np.sum((end-self.a)*self.edges, axis=1)/np.sum(self.edges**2, axis=1), 0., 1.)
        v = np.clip((self.a-start)@delta/length2, 0., 1.)
        w = np.clip((self.b-start)@delta/length2, 0., 1.)
        answer = min(answer, float(np.min(np.r_[np.linalg.norm(self.a+t[:, None]*self.edges-start, axis=1),
                     np.linalg.norm(self.a+u[:, None]*self.edges-end, axis=1),
                     np.linalg.norm(start+v[:, None]*delta-self.a, axis=1),
                     np.linalg.norm(start+w[:, None]*delta-self.b, axis=1)])))
        cross = lambda a, b: a[..., 0]*b[..., 1]-a[..., 1]*b[..., 0]
        denominator = cross(delta, self.edges)
        with np.errstate(divide='ignore', invalid='ignore'):
            t = cross(self.a-start, self.edges)/denominator
            u = cross(self.a-start, delta)/denominator
        if np.any((np.abs(denominator)>1e-12)&(t>=0)&(t<=1)&(u>=0)&(u<=1)):
            answer = min(answer, 0.)
        if len(self.circles):
            t = np.clip((self.circles[:, :2]-start)@delta/length2, 0., 1.)
            answer = min(answer, float((np.linalg.norm(self.circles[:, :2]-(start+t[:, None]*delta), axis=1)-self.circles[:, 2]).min()))
        return answer

    def scan(self, p, yaw, window=5.):
        angle = -math.pi+np.arange(360)*math.pi/180+yaw
        direction = np.column_stack((np.cos(angle), np.sin(angle)))
        origin = p+rotation(yaw)@np.array([-.06, 0.])
        cross = lambda a, b: a[..., 0]*b[..., 1]-a[..., 1]*b[..., 0]
        d = direction[:, None, :]
        offset = self.a-origin
        denominator = cross(d, self.edges)
        with np.errstate(divide='ignore', invalid='ignore'):
            t = cross(offset, self.edges)/denominator
            u = cross(offset, d)/denominator
        valid = (np.abs(denominator)>1e-12)&(t>=.1)&(u>=0)&(u<=1)
        hits = origin+np.where(valid, t, 0.)[..., None]*d
        valid &= np.max(np.abs(hits-p), axis=2)<=window
        ranges = np.min(np.where(valid, t, 10.), axis=1)
        if len(self.circles):
            delta = origin-self.circles[:, :2]
            projection = direction@delta.T
            disc = projection**2-(np.sum(delta**2, axis=1)-self.circles[:, 2]**2)
            hit = -projection-np.sqrt(np.maximum(disc, 0.))
            points = origin+hit[..., None]*d
            valid = (disc>=0)&(hit>=.1)&(np.max(np.abs(points-p), axis=2)<=window)
            ranges = np.minimum(ranges, np.min(np.where(valid, hit, 10.), axis=1))
        return np.clip(ranges, .1, 10.).reshape(10, 36).min(axis=1)


class ArenaEnv(gym.Env):
    metadata = {'render_modes': []}

    def __init__(self, radius=.312, speed=3., acceleration=2., randomize=True, case=None, behavior=False, behavior_probability=.7, incoming_curriculum=False, expanded_passages=False):
        self.radius, self.speed, self.acceleration = radius, speed, acceleration
        self.action_scale = np.array([3., 3., 1.5])
        self.action_space = spaces.Box(-1., 1., shape=(3,), dtype=np.float32)
        self.observation_space = spaces.Box(np.array([.1]*10+[0., -math.pi, -3., -3., -1.5, 0.], np.float32),
                                            np.array([10.]*11+[math.pi, 3., 3., 1.5, 3.], np.float32))
        self.randomize, self.case = randomize, case
        self.behavior = behavior
        self.expanded_passages = expanded_passages
        self.behavior_difficulty = 1.
        self.behavior_probability = behavior_probability
        self.incoming_curriculum = incoming_curriculum

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        task = self.case
        if task is None and self.behavior and rng.random()<self.behavior_probability:
            from sac_training.behavior import corridor_case
            task = corridor_case(rng, self.radius, difficulty=self.behavior_difficulty, incoming=self.incoming_curriculum, expanded=self.expanded_passages)
        self.centerline = task.get('centerline') if task else None
        self.half_width = task.get('half_width') if task else None
        if task:
            self.world = World(**task.get('world', {}))
            self.position = np.array(task['start'], dtype=float)
            self.waypoints = np.asarray(task['route'], dtype=float)
            self.yaw = float(task.get('yaw', 0.))
        elif rng.random()<.35:
            # Variable-width/length/orientation corridors, not the fixed evaluation scene.
            half_width = rng.uniform(max(.42, self.radius+.12), 1.1)
            length = rng.uniform(4., 6.5)
            horizontal = bool(rng.integers(2))
            boxes = [[-7.5, half_width, 7.5, 7.5], [-7.5, -7.5, 7.5, -half_width]]
            if not horizontal:
                boxes = [[y0, x0, y1, x1] for x0, y0, x1, y1 in boxes]
            self.world = World(boxes=boxes)
            start = np.array([-length, rng.uniform(-1., 1.)*(half_width-self.radius)*.6])
            goal = np.array([length, rng.uniform(-1., 1.)*(half_width-self.radius)*.6])
            self.position = start if horizontal else start[::-1].copy()
            self.waypoints = np.array([goal if horizontal else goal[::-1].copy()])
            self.yaw = float(rng.uniform(-math.pi, math.pi))
        else:
            boxes, circles = [], []
            for _ in range(int(rng.integers(2, 9))):
                x, y = rng.uniform(-5.5, 5.5, 2)
                if rng.random()<.5:
                    a, b = rng.uniform(.15, .8, 2)
                    boxes.append([x-a, y-b, x+a, y+b])
                else:
                    circles.append([x, y, rng.uniform(.15, .65)])
            self.world = World(boxes=boxes, circles=circles)
            self.position = self.sample_free()
            # Train waypoint switches as well as isolated goals.
            self.waypoints = np.array([self.sample_free() for _ in range(int(rng.integers(1, 4)))])
            self.yaw = float(rng.uniform(-math.pi, math.pi))
        self.index, self.steps = int(task.get('initial_waypoint_index',0)) if task else 0, 0
        self.velocity = np.zeros(2)
        self.command = np.zeros(2)
        self.previous = np.zeros(3)
        self.turn_rate = 0.
        self.pending = np.zeros(2)
        self.total_time, self.path_length = 0., 0.
        self.max_velocity, self.min_clearance = 0., self.world.clearance(self.position)-self.radius
        self.gain = rng.uniform(.8, 1.) if self.randomize else 1.
        self.physical_accel = self.acceleration*(rng.uniform(.75, 1.25) if self.randomize else 1.)
        self.delay = bool(self.randomize and rng.random()<.5)
        if task and 'initial_velocity_world' in task:
            self.velocity = np.asarray(task['initial_velocity_world'],dtype=float)
            self.command = np.asarray(task['initial_command_world'],dtype=float)
            self.pending = self.command.copy()
            self.turn_rate = task['initial_policy_turn_rate']
            self.previous = np.r_[rotation(self.yaw-self.turn_rate*.1).T@self.command,self.turn_rate]
            self.max_velocity = float(np.linalg.norm(self.velocity))
        self.trajectory = [self.position.tolist()]
        self.center_errors = []
        self.center_dt = []
        self.near_corner_clearance = float('inf')
        return self.observation(), {}

    def sample_free(self):
        for _ in range(1000):
            p = self.np_random.uniform(-6.5, 6.5, 2)
            if self.world.clearance(p)>self.radius+.35:
                return p
        raise RuntimeError('No free spawn; invalid training geometry')

    def observation(self):
        delta = rotation(self.yaw).T@(self.waypoints[self.index]-self.position)
        sectors = self.world.scan(self.position, self.yaw)
        if self.randomize:
            sectors = np.clip(sectors+self.np_random.normal(0., .015, 10), .1, 10.)
        return np.r_[sectors, min(10., np.linalg.norm(delta)), math.atan2(delta[1], delta[0]),
                     self.previous, np.linalg.norm(self.previous[:2])].astype(np.float32)

    def step(self, action):
        dt = float(self.np_random.uniform(.08, .14)) if self.randomize else .1
        before = self.position.copy()
        distance = float(np.linalg.norm(self.waypoints[self.index]-before))
        body = np.clip(action, -1., 1.)*self.action_scale
        desired = limit(rotation(self.yaw)@body[:2], self.speed)
        # Same publication limit and frame as route_sac; omega only rotates a virtual frame.
        desired = limit(desired, math.sqrt(2*self.acceleration*max(0., distance-.15)))
        if self.index == len(self.waypoints)-1 and distance<=.3:
            desired = np.zeros(2)
            body[2] = 0.
        command = limit(self.command+limit(desired-self.command, self.acceleration*dt), self.speed)
        if self.index == len(self.waypoints)-1 and distance<=.3:
            command = np.zeros(2)
        published = np.r_[rotation(self.yaw).T@command, body[2]]
        actual_target = self.pending.copy() if self.delay else command.copy()
        self.pending = command.copy()
        collision = False
        clearance = self.world.clearance(self.position)-self.radius
        for _ in range(4):
            old_velocity = self.velocity.copy()
            self.velocity += limit(actual_target*self.gain-self.velocity, self.physical_accel*dt/4)
            end = self.position+(old_velocity+self.velocity)*dt/8
            clearance = min(clearance, self.world.swept_clearance(self.position, end)-self.radius)
            if clearance<=0.:
                collision = True
                break
            self.path_length += float(np.linalg.norm(end-self.position))
            self.position = end
        self.yaw = math.remainder(self.yaw+body[2]*dt, 2*math.pi)
        self.command, self.turn_rate = command, float(body[2])
        current = float(np.linalg.norm(self.waypoints[self.index]-self.position))
        reward = 5.*(distance-current)-.15*dt
        # Penalty reflects distance from the actual body, and grows with braking distance.
        speed = float(np.linalg.norm(self.velocity))
        safe_distance = .15+speed*dt+speed**2/(2*self.acceleration)
        reward -= .5*dt*max(0., 1.-clearance/max(.1, safe_distance))
        reward -= .02*float(np.linalg.norm((published-self.previous)/self.action_scale))
        if self.centerline is not None:
            from sac_training.behavior import shaping
            profile = shaping(self.world, self.position, self.velocity, self.radius, self.acceleration,
                              dt, self.centerline, self.half_width)
            if self.behavior and self.centerline is not None:
                reward -= profile['cost']
            if self.centerline is not None:
                self.center_errors.append(profile['normalized_offset'])
                self.center_dt.append(dt)
                corners = np.asarray(self.centerline)[1:-1]
                if len(corners) and np.linalg.norm(corners-self.position, axis=1).min()<1.5*self.half_width:
                    self.near_corner_clearance = min(self.near_corner_clearance, clearance)
        success = False
        if collision:
            reward -= 70. if self.behavior and self.centerline is not None else 40.
        elif current<=.3:
            if self.index<len(self.waypoints)-1:
                self.index += 1
                reward += 10.
            elif speed<=.1:
                reward += 30.
                success = True
            else:
                reward -= speed*dt
        self.previous = published
        self.total_time += dt
        self.steps += 1
        self.max_velocity = max(self.max_velocity, speed)
        self.min_clearance = min(self.min_clearance, clearance)
        self.trajectory.append(self.position.tolist())
        timeout = self.total_time>=60.
        info = {'is_success': success, 'collision': collision, 'timeout': timeout,
                'time_s': self.total_time, 'path_m': self.path_length, 'max_speed_mps': self.max_velocity,
                'min_body_clearance_m': self.min_clearance, 'waypoint_index': self.index,
                'remaining_m': current, 'mean_speed_mps': self.path_length/max(self.total_time, 1e-9)}
        if self.center_errors:
            info.update(mean_center_offset=float(np.average(self.center_errors, weights=self.center_dt)),
                        p95_center_offset=float(np.quantile(self.center_errors, .95)),
                        edge_time_fraction=float(np.average(np.asarray(self.center_errors)>.65, weights=self.center_dt)),
                        corner_min_gap_m=self.near_corner_clearance if np.isfinite(self.near_corner_clearance) else None)
            info['mean_center_offset_m'] = info['mean_center_offset']*max(.08, self.half_width-self.radius)
        return self.observation(), float(reward), success or collision, timeout and not(success or collision), info


def evaluation_cases():
    return [
        {'name': 'straight', 'world': {}, 'start': [-5., 0.], 'route': [[5., 0.]]},
        {'name': 'lateral', 'world': {}, 'start': [0., -5.], 'route': [[0., 5.]]},
        {'name': 'box', 'world': {'boxes': [[-.6, -1., .6, 1.]]}, 'start': [-4., 0.], 'route': [[4., 0.]]},
        {'name': 'corridor', 'world': {'boxes': [[-7., .55, 7., 7.], [-7., -7., 7., -.55]]}, 'start': [-5., 0.], 'route': [[5., 0.]]},
        {'name': 'slalom', 'world': {'circles': [[-1.5, 0., .55], [1.5, .5, .65]]}, 'start': [-5., 0.], 'route': [[0., -1.5], [5., 0.]]},
        {'name': 'corner', 'world': {'boxes': [[-1., -1., 1., 1.]]}, 'start': [-4., -3.], 'route': [[3., -3.], [3., 4.]]},
    ]
