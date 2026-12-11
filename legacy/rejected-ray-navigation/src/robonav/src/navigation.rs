//! Bounded holonomic navigation. Unknown space is blocked, observations expire.
use crate::Grid;
use serde::{Deserialize, Serialize};
use std::collections::{BinaryHeap, HashMap};

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct NavigationConfig {
    pub radius: f64,
    pub margin: f64,
    pub height: f64,
    pub max_speed: f64,
    pub acceleration: f64,
    pub tolerance: f64,
    pub resolution: f64,
    pub extent: f64,
}
impl Default for NavigationConfig {
    fn default() -> Self {
        Self {
            radius: 0.42,
            margin: 0.1,
            height: 0.6,
            max_speed: 0.4,
            acceleration: 0.5,
            tolerance: 0.15,
            resolution: 0.1,
            extent: 32.,
        }
    }
}
impl NavigationConfig {
    pub fn valid(&self) -> bool {
        [
            self.radius,
            self.margin,
            self.height,
            self.max_speed,
            self.acceleration,
            self.tolerance,
            self.resolution,
            self.extent,
        ]
        .iter()
        .all(|v| v.is_finite())
            && (0.05..=2.).contains(&self.radius)
            && (0.02..=0.5).contains(&self.margin)
            && (0.1..=3.).contains(&self.height)
            && (0.05..=1.).contains(&self.max_speed)
            && (0.1..=2.).contains(&self.acceleration)
            && (0.05..=0.5).contains(&self.tolerance)
            && (0.05..=0.2).contains(&self.resolution)
            && (4.0..=64.).contains(&self.extent)
            && (self.extent / self.resolution).ceil().powi(2) <= 1_000_000.
    }
}
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Goal {
    pub id: String,
    pub generation: [u8; 16],
    pub position: [f64; 2],
}
impl Goal {
    pub fn valid(&self) -> bool {
        !self.id.is_empty()
            && self.id.len() <= 64
            && self
                .id
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'-')
            && self.position.iter().all(|v| v.is_finite() && v.abs() < 1e6)
    }
}
#[derive(Debug, Serialize)]
pub struct Navigation {
    pub state: &'static str,
    pub goal: Option<Goal>,
    pub path: Vec<[f64; 2]>,
    pub velocity_world: [f64; 2],
    pub distance: Option<f64>,
    pub radius: f64,
}
impl Navigation {
    pub fn stopped(state: &'static str, goal: Option<Goal>, radius: f64) -> Self {
        Self {
            state,
            goal,
            path: vec![],
            velocity_world: [0.; 2],
            distance: None,
            radius,
        }
    }
}
#[derive(Clone, Copy)]
struct Cell {
    free: f64,
    hit: f64,
}
pub struct Navigator {
    config: NavigationConfig,
    cells: HashMap<(i32, i32), Cell>,
    velocity: [f64; 2],
    last_time: Option<f64>,
    goal_id: Option<String>,
}
fn norm(p: [f64; 2]) -> f64 {
    p[0].hypot(p[1])
}
fn sub(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}
impl Navigator {
    pub fn new(config: NavigationConfig) -> Self {
        Self {
            config,
            cells: HashMap::new(),
            velocity: [0.; 2],
            last_time: None,
            goal_id: None,
        }
    }
    pub fn reset(&mut self) {
        self.cells.clear();
        self.velocity = [0.; 2];
        self.last_time = None;
        self.goal_id = None;
    }
    fn key(&self, p: [f64; 2]) -> (i32, i32) {
        (
            (p[0] / self.config.resolution).floor() as i32,
            (p[1] / self.config.resolution).floor() as i32,
        )
    }
    /// Rays are selected in the physical collision-height band. High rays cannot erase low obstacles.
    pub fn observe(
        &mut self,
        time: f64,
        position: [f64; 3],
        ground_z: f64,
        rays: impl Iterator<Item = ([f64; 3], [f64; 3])>,
    ) {
        let c = &self.config;
        let extent = c.extent;
        let r = c.resolution;
        self.cells.retain(|&(x, y), v| {
            time - v.free.max(v.hit) < 120.
                && (x as f64 * r - position[0]).abs() < extent * 0.6
                && (y as f64 * r - position[1]).abs() < extent * 0.6
        });
        let mut free = Vec::new();
        let mut hits = Vec::new();
        for (origin, end) in rays.take(20000) {
            let height = end[2] - ground_z;
            if height > c.height || height < -0.1 {
                continue;
            }
            let delta = [end[0] - origin[0], end[1] - origin[1], end[2] - origin[2]];
            let length = delta[0].hypot(delta[1]);
            if length > 15. {
                continue;
            }
            let steps = (length / (r * 0.5)).ceil().max(1.) as usize;
            for i in 0..steps {
                let t = i as f64 / steps as f64;
                let z = origin[2] + delta[2] * t - ground_z;
                if !(0.06..=c.height).contains(&z) {
                    continue;
                }
                free.push((
                    ((origin[0] + delta[0] * t) / r).floor() as i32,
                    ((origin[1] + delta[1] * t) / r).floor() as i32,
                ));
            }
            if (0.08..=c.height).contains(&height) {
                hits.push(((end[0] / r).floor() as i32, (end[1] / r).floor() as i32));
            }
        }
        for key in free {
            let cell = self.cells.entry(key).or_insert(Cell {
                free: time,
                hit: f64::NEG_INFINITY,
            });
            cell.free = time;
        }
        // Same scan hit wins over free rays; recent low obstacles cannot be erased by high rays.
        for key in hits {
            let cell = self.cells.entry(key).or_insert(Cell {
                free: f64::NEG_INFINITY,
                hit: time,
            });
            cell.hit = time;
        }
        // The robot's current occupied footprint is directly observed by its physical placement.
        let center = self.key([position[0], position[1]]);
        let n = (self.config.radius / r).ceil() as i32;
        for y in -n..=n {
            for x in -n..=n {
                if (x * x + y * y) as f64 * r * r <= self.config.radius.powi(2) {
                    let key = (center.0 + x, center.1 + y);
                    self.cells
                        .entry(key)
                        .and_modify(|v| v.free = time)
                        .or_insert(Cell {
                            free: time,
                            hit: f64::NEG_INFINITY,
                        });
                }
            }
        }
        if self.cells.len() > 100000 {
            self.reset();
        }
    }
    pub fn grid(&self, time: f64, position: [f64; 2]) -> Grid {
        self.grid_with_age(time, position, self.config.extent, 120.)
    }
    pub fn local_grid(&self, time: f64, position: [f64; 2]) -> Grid {
        self.grid_with_age(time, position, 8., 1.)
    }
    fn grid_with_age(&self, time: f64, position: [f64; 2], extent: f64, free_age: f64) -> Grid {
        let r = self.config.resolution;
        let n = (extent / r).ceil() as usize;
        let first = self.key([position[0] - extent * 0.5, position[1] - extent * 0.5]);
        let mut grid = Grid {
            resolution: r,
            origin: [first.0 as f64 * r, first.1 as f64 * r],
            width: n,
            height: n,
            data: vec![-1; n * n],
        };
        for y in 0..n {
            for x in 0..n {
                if let Some(cell) = self.cells.get(&(first.0 + x as i32, first.1 + y as i32)) {
                    grid.data[y * n + x] = if cell.hit >= cell.free - 0.15 {
                        if time - cell.hit <= free_age {
                            100
                        } else {
                            -1
                        }
                    } else if time - cell.free <= free_age {
                        0
                    } else {
                        -1
                    };
                }
            }
        }
        grid
    }
    pub fn navigate(
        &mut self,
        time: f64,
        generation: [u8; 16],
        position: [f64; 2],
        grid: &Grid,
        goal: Option<Goal>,
    ) -> Navigation {
        self.navigate_with_local(time, generation, position, grid, grid, goal)
    }
    pub fn navigate_with_local(
        &mut self,
        time: f64,
        generation: [u8; 16],
        position: [f64; 2],
        grid: &Grid,
        local: &Grid,
        goal: Option<Goal>,
    ) -> Navigation {
        let radius = self.config.radius + self.config.margin;
        let goal = goal.filter(|g| g.valid() && g.generation == generation);
        let dt = self
            .last_time
            .map_or(0.1, |last| (time - last).clamp(0., 0.2));
        self.last_time = Some(time);
        if self.goal_id != goal.as_ref().map(|g| g.id.clone()) {
            self.velocity = [0.; 2];
            self.goal_id = goal.as_ref().map(|g| g.id.clone());
        }
        let mut output = Navigation::stopped("idle", goal, radius);
        let Some(goal) = output.goal.as_ref() else {
            self.velocity = [0.; 2];
            return output;
        };
        let distance = norm(sub(goal.position, position));
        output.distance = Some(distance);
        if distance <= self.config.tolerance {
            output.state = "arrived";
            self.velocity = [0.; 2];
            return output;
        }
        let mut blocked = inflate(grid, radius);
        // A robot already inside the extra safety margin may retreat to restore clearance.
        // Its physical footprint and unknown-space exclusion remain hard constraints.
        if let Some(start) = index(grid, position) {
            if blocked[start] {
                let hard = inflate(grid, self.config.radius);
                if !hard[start] {
                    for (i, cell) in blocked.iter_mut().enumerate() {
                        if !hard[i] && norm(sub(point(grid, i), position)) <= 0.3 {
                            *cell = false;
                        }
                    }
                }
            }
        }
        let Some(path) = astar(grid, &blocked, position, goal.position) else {
            output.state = "blocked";
            self.velocity = [0.; 2];
            return output;
        };
        let mut local_blocked = inflate(local, radius);
        if let Some(start) = index(local, position) {
            if local_blocked[start] {
                let hard = inflate(local, self.config.radius);
                if !hard[start] {
                    for (i, cell) in local_blocked.iter_mut().enumerate() {
                        if !hard[i] && norm(sub(point(local, i), position)) <= 0.3 {
                            *cell = false;
                        }
                    }
                }
            }
        }
        let mut target = goal.position;
        for &p in path.iter().skip(1) {
            if !segment_clear(grid, &blocked, position, p) {
                break;
            }
            target = p;
            if norm(sub(p, position)) >= 0.45 {
                break;
            }
        }
        let delta = sub(target, position);
        let length = norm(delta).max(1e-6);
        let speed = self.config.max_speed.min(
            (2. * self.config.acceleration * (distance - self.config.tolerance))
                .max(0.)
                .sqrt(),
        );
        let desired = [delta[0] / length * speed, delta[1] / length * speed];
        let mut best = [0.; 2];
        let mut best_score = f64::INFINITY;
        // Dynamic window: acceleration-reachable velocities, each checked through full stopping distance.
        for iy in -6..=6 {
            for ix in -6..=6 {
                let v = [
                    desired[0] + ix as f64 * self.config.max_speed / 6.,
                    desired[1] + iy as f64 * self.config.max_speed / 6.,
                ];
                if norm(v) > speed + 1e-6
                    || norm(sub(v, self.velocity)) > self.config.acceleration * dt + 1e-6
                {
                    continue;
                }
                let duration = norm(v) / self.config.acceleration + 0.35;
                if !segment_clear(
                    local,
                    &local_blocked,
                    position,
                    [position[0] + v[0] * duration, position[1] + v[1] * duration],
                ) {
                    continue;
                }
                let score = norm(sub(v, desired)) + 0.15 * norm(sub(v, self.velocity));
                if score < best_score {
                    best = v;
                    best_score = score;
                }
            }
        }
        // Include acceleration-limited desired velocity so the discrete window can always start.
        let change = sub(desired, self.velocity);
        let factor = (self.config.acceleration * dt / norm(change).max(1e-9)).min(1.);
        let v = [
            self.velocity[0] + change[0] * factor,
            self.velocity[1] + change[1] * factor,
        ];
        let duration = norm(v) / self.config.acceleration + 0.35;
        if segment_clear(
            local,
            &local_blocked,
            position,
            [position[0] + v[0] * duration, position[1] + v[1] * duration],
        ) && norm(sub(v, desired)) < best_score
        {
            best = v;
        }
        output.path = path;
        output.velocity_world = best;
        output.state = if norm(best) > 1e-4 {
            "navigating"
        } else {
            "blocked"
        };
        self.velocity = best;
        output
    }
}
fn index(g: &Grid, p: [f64; 2]) -> Option<usize> {
    let x = ((p[0] - g.origin[0]) / g.resolution).floor();
    let y = ((p[1] - g.origin[1]) / g.resolution).floor();
    (x >= 0. && y >= 0. && x < g.width as f64 && y < g.height as f64)
        .then_some(y as usize * g.width + x as usize)
}
fn point(g: &Grid, i: usize) -> [f64; 2] {
    [
        g.origin[0] + (i % g.width) as f64 * g.resolution + g.resolution * 0.5,
        g.origin[1] + (i / g.width) as f64 * g.resolution + g.resolution * 0.5,
    ]
}
pub fn inflate(g: &Grid, radius: f64) -> Vec<bool> {
    // Separable exact squared Euclidean clearance, bounded to the inflation radius.
    // Include unknown cells and map edges; cell half-diagonal accounts for occupied area.
    let radius = radius / g.resolution + std::f64::consts::FRAC_1_SQRT_2;
    let limit = radius.ceil() as usize;
    let mut rows = vec![f64::INFINITY; g.data.len()];
    for y in 0..g.height {
        for x in 0..g.width {
            for sx in x.saturating_sub(limit)..=(x + limit).min(g.width - 1) {
                if g.data[y * g.width + sx] != 0
                    || sx == 0
                    || sx + 1 == g.width
                    || y == 0
                    || y + 1 == g.height
                {
                    rows[y * g.width + x] =
                        rows[y * g.width + x].min((sx as f64 - x as f64).powi(2));
                }
            }
        }
    }
    let mut blocked = vec![false; g.data.len()];
    for y in 0..g.height {
        for x in 0..g.width {
            for sy in y.saturating_sub(limit)..=(y + limit).min(g.height - 1) {
                if rows[sy * g.width + x] + (sy as f64 - y as f64).powi(2) <= radius.powi(2) {
                    blocked[y * g.width + x] = true;
                    break;
                }
            }
        }
    }
    blocked
}

fn segment_clear(g: &Grid, blocked: &[bool], a: [f64; 2], b: [f64; 2]) -> bool {
    let d = sub(b, a);
    let n = (norm(d) / (g.resolution * 0.3)).ceil().max(1.) as usize;
    (0..=n).all(|i| {
        index(
            g,
            [
                a[0] + d[0] * i as f64 / n as f64,
                a[1] + d[1] * i as f64 / n as f64,
            ],
        )
        .is_some_and(|k| !blocked[k])
    })
}
pub fn astar(g: &Grid, blocked: &[bool], start: [f64; 2], goal: [f64; 2]) -> Option<Vec<[f64; 2]>> {
    let s = index(g, start)?;
    let target = index(g, goal)?;
    if blocked[s] || blocked[target] {
        return None;
    }
    let mut closed = vec![false; g.data.len()];
    let mut costs = vec![u32::MAX; g.data.len()];
    let mut previous = vec![usize::MAX; g.data.len()];
    let mut open = BinaryHeap::new();
    costs[s] = 0;
    open.push((std::cmp::Reverse(0), s));
    while let Some((_, i)) = open.pop() {
        if closed[i] {
            continue;
        }
        closed[i] = true;
        if i == target {
            let mut path = vec![goal];
            let mut k = i;
            while k != s {
                path.push(point(g, k));
                k = previous[k];
                if path.len() > g.data.len() {
                    return None;
                }
            }
            path.push(start);
            path.reverse();
            return Some(path);
        }
        for dy in -1i32..=1 {
            for dx in -1i32..=1 {
                if dx == 0 && dy == 0 {
                    continue;
                }
                let x = (i % g.width) as i32 + dx;
                let y = (i / g.width) as i32 + dy;
                if x < 0 || y < 0 || x >= g.width as i32 || y >= g.height as i32 {
                    continue;
                }
                let next = y as usize * g.width + x as usize;
                if blocked[next]
                    || (dx != 0
                        && dy != 0
                        && (blocked[(i / g.width) * g.width + x as usize]
                            || blocked[y as usize * g.width + i % g.width]))
                {
                    continue;
                }
                let cost = costs[i] + if dx == 0 || dy == 0 { 10 } else { 14 };
                if cost < costs[next] {
                    costs[next] = cost;
                    previous[next] = i;
                    let h = ((x - (target % g.width) as i32).abs()
                        + (y - (target / g.width) as i32).abs()) as u32
                        * 7;
                    open.push((std::cmp::Reverse(cost + h), next));
                }
            }
        }
    }
    None
}
