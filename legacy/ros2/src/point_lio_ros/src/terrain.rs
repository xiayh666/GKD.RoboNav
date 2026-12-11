//! Native observation handoff and bounded background terrain visualization.
use std::{
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
use terrain_map::{
    map_updates::{MapUpdate, ObservationBatch, ObservationReset, SessionId},
    AnalysisConfig, Config, MapHandle, PlanarGrid, Receipt, RobotConfig, TerrainRuntime,
    TerrainSnapshot,
};

#[derive(Clone, Copy)]
pub struct DisplayConfig {
    pub resolution: f64,
    pub half_extent: [f64; 3],
    pub max_age: f64,
    pub max_range: f64,
    pub cell_size: f64,
    pub layer_gap: f64,
    pub ground_band: f64,
    pub max_support_slope: f64,
    pub min_planar_spread: f64,
    pub robot_length: f64,
    pub robot_width: f64,
    pub robot_height: f64,
    pub imu_height: f64,
    pub safety_margin: f64,
    pub max_step: f64,
    pub max_slope: f64,
    pub max_roughness: f64,
    pub layer_tolerance: f64,
    pub display_radius: f64,
    pub analysis_period: f64,
    pub max_input_age: f64,
    pub cpu_threads: u64,
    pub input_capacity: u64,
    pub max_surface_voxels: u64,
    pub max_surface_samples: u64,
    pub max_analysis_samples: u64,
    pub max_samples_per_column: u64,
    pub min_points: u64,
    pub max_display_voxels: u64,
    pub max_occupancy_voxels: u64,
    /// 2D grid for planners: side lengths in metres (centred on the robot) and cell size.
    pub grid_size: [f64; 2],
    pub grid_resolution: f64,
    pub integrate_rays: u32,
    pub reserved: u32,
}
#[derive(Clone, Copy)]
pub struct Voxel {
    pub position: [f64; 3],
    pub rgb: u32,
    pub reserved: u32,
}
#[derive(Clone, Copy, Default)]
pub struct Header {
    pub revision: u64,
    pub generation: u64,
    pub stamp_ns: i64,
    pub source: u64,
    pub epoch: u64,
    pub voxel_count: u64,
    pub dropped_updates: u64,
    pub status: u32,
    pub reserved: u32,
    pub compute_ms: f64,
    pub accepted_frames: u64,
    pub clipped_voxels: u64,
    pub occupancy_count: u64,
    pub clipped_occupancy: u64,
    pub center: [f64; 3],
}
pub struct Frame {
    pub header: Header,
    pub voxels: Vec<Voxel>,
    /// Ray-integrated occupancy map: Free / Occupied / observed-but-zero evidence.
    pub occupancy: Vec<Voxel>,
    /// Top-down 2D occupancy of the live observations (odom frame).
    pub grid: PlanarGrid,
}
struct State {
    generation: u64,
    expected: Option<(SessionId, u64)>,
    desired: Option<(SessionId, u64)>,
    anchor: i64,
    status: u32,
    dropped: u64,
    accepted: u64,
    last_input: Option<Instant>,
    frame: Option<Arc<Frame>>,
}
impl State {
    fn invalidate(&mut self, status: u32) {
        self.generation += 1;
        self.expected = None;
        self.desired = None;
        self.status = status;
        self.frame = None;
    }
}
pub struct Service {
    runtime: tokio::runtime::Runtime,
    #[allow(dead_code)]
    handle: MapHandle,
    _terrain: TerrainRuntime,
    state: Arc<Mutex<State>>,
    stale_after: Duration,
}
impl Service {
    pub fn new(c: DisplayConfig) -> Result<Self, String> {
        let size = |n| usize::try_from(n).map_err(|_| "integer overflow".to_string());
        if !c.display_radius.is_finite()
            || !(0.25..=50.).contains(&c.display_radius)
            || !c.analysis_period.is_finite()
            || !(0.1..=10.).contains(&c.analysis_period)
            || !c.max_input_age.is_finite()
            || !(0.1..=30.).contains(&c.max_input_age)
            || !(1..=100_000).contains(&c.max_display_voxels)
            || !(1..=500_000).contains(&c.max_occupancy_voxels)
            || !c.grid_resolution.is_finite()
            || !(0.01..=1.).contains(&c.grid_resolution)
            || c.grid_size.iter().any(|v| !v.is_finite() || !(1.0..=100.).contains(v))
            || c.grid_size.iter().any(|v| v / c.grid_resolution > 4096.)
            || c.integrate_rays > 1
            || c.reserved != 0
            || c.input_capacity < 2
        {
            return Err("invalid display config".into());
        }
        let config = Config {
            resolution: c.resolution,
            half_extent: c.half_extent,
            max_age: c.max_age,
            max_range: c.max_range,
            cpu_threads: size(c.cpu_threads)?,
            input_capacity: size(c.input_capacity)?,
            max_surface_voxels: size(c.max_surface_voxels)?,
            max_surface_samples_per_voxel: size(c.max_surface_samples)?,
            integrate_observation_rays: c.integrate_rays != 0,
            ..Config::default()
        };
        let analysis = AnalysisConfig {
            cell_size: c.cell_size,
            layer_gap: c.layer_gap,
            ground_band: c.ground_band,
            max_support_slope: c.max_support_slope,
            min_planar_spread: c.min_planar_spread,
            min_points: size(c.min_points)?,
            max_samples: size(c.max_analysis_samples)?,
            max_samples_per_column: size(c.max_samples_per_column)?,
            ..AnalysisConfig::default()
        };
        let robot = RobotConfig {
            length: c.robot_length,
            width: c.robot_width,
            height: c.robot_height,
            imu_height: c.imu_height,
            safety_margin: c.safety_margin,
            max_step: c.max_step,
            max_slope: c.max_slope,
            max_roughness: c.max_roughness,
            layer_tolerance: c.layer_tolerance,
        };
        analysis.validate().map_err(|e| e.to_string())?;
        robot.validate(&analysis).map_err(|e| e.to_string())?;
        let runtime = tokio::runtime::Builder::new_multi_thread()
            .worker_threads(1)
            .thread_name("terrain-async")
            .enable_time()
            .build()
            .map_err(|e| e.to_string())?;
        let entered = runtime.enter();
        let terrain = TerrainRuntime::start(config).map_err(|e| e.to_string())?;
        drop(entered);
        let handle = terrain.handle();
        let state = Arc::new(Mutex::new(State {
            generation: 0,
            expected: None,
            desired: None,
            anchor: 0,
            status: 1,
            dropped: 0,
            accepted: 0,
            last_input: None,
            frame: None,
        }));
        let shared = Arc::clone(&state);
        let worker_handle = handle.clone();
        runtime.spawn(async move {
            let mut ticks = tokio::time::interval(Duration::from_secs_f64(c.analysis_period));
            ticks.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            loop {
                ticks.tick().await;
                let request = {
                    let mut s = shared.lock().unwrap();
                    if s.last_input
                        .is_some_and(|t| t.elapsed().as_secs_f64() > c.max_input_age)
                    {
                        s.frame = None;
                        s.status = 3;
                        None
                    } else {
                        s.desired.map(|d| (s.generation, d, s.anchor))
                    }
                };
                let Some((generation, desired, anchor)) = request else {
                    continue;
                };
                let started = Instant::now();
                let result = worker_handle.analyze(analysis.clone(), robot.clone()).await;
                let frame = match result {
                    Ok(terrain)
                        if terrain.session == Some(desired.0)
                            && terrain.source_map().surfaces.next_sequence > desired.1 =>
                    {
                        // Keep potentially expensive rendering off the async executor too.
                        tokio::task::spawn_blocking(move || {
                            render(&terrain, &c, generation, anchor, started)
                        })
                        .await
                        .ok()
                        .flatten()
                    }
                    Ok(_) => continue,
                    Err(_) => {
                        invalidate_if_current(&shared, generation, 4);
                        continue;
                    }
                };
                let mut s = shared.lock().unwrap();
                if s.generation == generation {
                    if let Some(frame) = frame {
                        s.frame = Some(Arc::new(frame));
                        s.status = 0;
                    } else {
                        s.invalidate(4);
                    }
                }
            }
        });
        Ok(Self {
            runtime,
            handle,
            _terrain: terrain,
            state,
            stale_after: Duration::from_secs_f64(c.max_input_age),
        })
    }
    fn monitor(&self, receipt: Receipt, generation: u64) {
        let shared = Arc::clone(&self.state);
        self.runtime.spawn(async move {
            if receipt.wait().await.is_err() {
                invalidate_if_current(&shared, generation, 2);
            }
        });
    }
    pub fn submit(&self, batch: Arc<ObservationBatch>, stamp: i64) -> i32 {
        if stamp < 0 {
            return 7;
        }
        let Some(relative) = nanos(batch.end_time) else {
            return 7;
        };
        let Some(anchor) = stamp.checked_sub(relative) else {
            return 7;
        };
        let mut s = self.state.lock().unwrap();
        if s.expected != Some((batch.session, batch.sequence)) {
            s.invalidate(2);
            s.anchor = anchor;
            s.desired = Some((batch.session, batch.sequence));
            let reset = MapUpdate::Reset(ObservationReset {
                session: batch.session,
                next_sequence: batch.sequence,
            });
            match self.handle.try_submit_update(reset) {
                Ok(r) => self.monitor(r, s.generation),
                Err(_) => {
                    s.dropped += 1;
                    s.desired = None;
                    return 10;
                }
            }
        }
        let next = (batch.session, batch.sequence.saturating_add(1));
        match self
            .handle
            .try_submit_update(MapUpdate::Observations(batch))
        {
            Ok(r) => {
                self.monitor(r, s.generation);
                s.expected = Some(next);
                s.accepted += 1;
                s.last_input = Some(Instant::now());
                if s.frame.is_none() {
                    s.status = 1;
                }
                0
            }
            Err(_) => {
                s.dropped += 1;
                s.invalidate(2);
                10
            }
        }
    }
}
fn invalidate_if_current(state: &Mutex<State>, generation: u64, status: u32) {
    let mut s = state.lock().unwrap();
    if s.generation == generation {
        s.dropped += 1;
        s.invalidate(status);
    }
}
fn nanos(time: f64) -> Option<i64> {
    let n = (time * 1e9).round();
    (n.is_finite() && n >= i64::MIN as f64 && n < 9223372036854775808.).then_some(n as i64)
}
fn render(
    t: &TerrainSnapshot,
    c: &DisplayConfig,
    generation: u64,
    anchor: i64,
    started: Instant,
) -> Option<Frame> {
    let pose = t.source_map().surfaces.pose?;
    let mut center = pose.position;
    center[2] -= c.imu_height;
    if let Ok(q) = t.assess_at_pose() {
        center[2] = q.support_height.unwrap_or(center[2]);
    }
    let distance = |p: [f64; 3]| (p[0] - center[0]).hypot(p[1] - center[1]);
    let mut raw: Vec<_> = t
        .source_map()
        .surfaces
        .observed()
        .filter_map(|(key, _)| {
            let mut mean = [0.; 3];
            let mut count = 0;
            for sample in t.source_map().surfaces.live_samples(key) {
                for (value, p) in mean.iter_mut().zip(sample.endpoint) {
                    *value += p;
                }
                count += 1;
            }
            if count == 0 {
                return None;
            }
            mean.iter_mut().for_each(|p| *p /= count as f64);
            (distance(mean) <= c.display_radius).then_some((key, mean))
        })
        .collect();
    raw.sort_by(|a, b| distance(a.1).total_cmp(&distance(b.1)).then(a.0.cmp(&b.0)));
    let clipped_voxels = raw.len().saturating_sub(c.max_display_voxels as usize) as u64;
    let voxels = raw
        .into_iter()
        .take(c.max_display_voxels as usize)
        .map(|(_, position)| {
            // Height coloring is an observation aid, not the footprint assessment.
            let h = position[2] - center[2];
            let rgb = if h.abs() <= c.ground_band {
                0x6dbba0
            } else if h > c.ground_band && h <= c.robot_height + c.safety_margin {
                0xe48175
            } else {
                0x90adc9
            };
            Voxel {
                position,
                rgb,
                reserved: 0,
            }
        })
        .collect();
    // Full ray-integrated map (same odom frame): blue Free, red Occupied, grey observed-unknown.
    let map = &t.source_map().map;
    let size = map.resolution();
    let mut occ: Vec<([f64; 3], i8)> = map
        .observed()
        .filter_map(|(key, v)| {
            let p = key.center(size);
            (distance(p) <= c.display_radius).then_some((p, v.evidence))
        })
        .collect();
    occ.sort_by(|a, b| distance(a.0).total_cmp(&distance(b.0)));
    let clipped_occupancy = occ.len().saturating_sub(c.max_occupancy_voxels as usize) as u64;
    let occupancy: Vec<Voxel> = occ
        .into_iter()
        .take(c.max_occupancy_voxels as usize)
        .map(|(position, evidence)| Voxel {
            position,
            rgb: match evidence.cmp(&0) {
                std::cmp::Ordering::Less => 0x4a90e2,
                std::cmp::Ordering::Greater => 0xe03c31,
                std::cmp::Ordering::Equal => 0x909090,
            },
            reserved: 0,
        })
        .collect();
    let grid = t
        .planar_grid([center[0], center[1]], c.grid_size, c.grid_resolution)
        .ok()?;
    let session = t.session?;
    let stamp_ns = anchor.checked_add(nanos(t.time?)?)?;
    if stamp_ns < 0 {
        return None;
    }
    let header = Header {
        revision: t.source_revision,
        generation,
        stamp_ns,
        source: session.source,
        epoch: session.epoch,
        voxel_count: 0,
        compute_ms: started.elapsed().as_secs_f64() * 1000.,
        clipped_voxels,
        clipped_occupancy,
        center,
        ..Header::default()
    };
    Some(Frame {
        header,
        voxels,
        occupancy,
        grid,
    })
}


impl Service {
    /// Invalidate the displayed frame (status 1) without touching the map worker.
    pub fn reset(&self) {
        self.state.lock().unwrap().invalidate(1);
    }
    /// Latest frame, or only counters and a status when none is displayable.
    pub fn read(&self) -> (Header, Option<Arc<Frame>>) {
        let state = self.state.lock().unwrap();
        let stale = state
            .last_input
            .is_some_and(|t| t.elapsed() > self.stale_after);
        let base = Header {
            generation: state.generation,
            dropped_updates: state.dropped,
            accepted_frames: state.accepted,
            status: if stale { 3 } else { state.status },
            ..Header::default()
        };
        match (&state.frame, stale) {
            (Some(frame), false) => {
                let mut h = frame.header;
                h.dropped_updates = base.dropped_updates;
                h.accepted_frames = base.accepted_frames;
                h.voxel_count = frame.voxels.len() as u64;
                h.occupancy_count = frame.occupancy.len() as u64;
                (h, Some(Arc::clone(frame)))
            }
            _ => (base, None),
        }
    }
}
