//! Native observation handoff and bounded background terrain visualization.
use std::{
    ffi::c_void,
    panic::{catch_unwind, AssertUnwindSafe},
    sync::{Arc, Mutex},
    time::{Duration, Instant},
};
use terrain_map::{
    map_updates::{MapUpdate, ObservationBatch, ObservationReset, SessionId},
    AnalysisConfig, BlockReason, Config, MapHandle, Receipt, RobotConfig, TerrainRuntime,
    TerrainSnapshot, Traversability, UnknownReason,
};

#[repr(C)]
#[derive(Clone, Copy)]
pub struct TmapConfig {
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
    pub max_display_cells: u64,
    pub integrate_rays: u32,
    pub reserved: u32,
}
#[repr(C)]
#[derive(Clone, Copy)]
pub struct TmapVoxel {
    pub position: [f64; 3],
    pub rgb: u32,
    pub reserved: u32,
}
#[repr(C)]
#[derive(Clone, Copy)]
pub struct TmapCell {
    pub position: [f64; 3],
    pub normal: [f64; 3],
    pub slope: f64,
    pub roughness: f64,
    pub clearance: f64,
    pub step: f64,
    pub state: u32,
    pub reasons: u32,
    pub unknown: u32,
    pub reserved: u32,
}
#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct TmapHeader {
    pub revision: u64,
    pub generation: u64,
    pub stamp_ns: i64,
    pub source: u64,
    pub epoch: u64,
    pub voxel_count: u64,
    pub cell_count: u64,
    pub dropped_updates: u64,
    pub status: u32,
    pub reserved: u32,
    pub compute_ms: f64,
    pub accepted_frames: u64,
    pub clipped_voxels: u64,
    pub clipped_cells: u64,
    pub center: [f64; 3],
}
struct Frame {
    header: TmapHeader,
    voxels: Vec<TmapVoxel>,
    cells: Vec<TmapCell>,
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
struct Service {
    runtime: tokio::runtime::Runtime,
    handle: MapHandle,
    _terrain: TerrainRuntime,
    state: Arc<Mutex<State>>,
    stale_after: Duration,
}
impl Service {
    fn new(c: TmapConfig) -> Result<Self, String> {
        let size = |n| usize::try_from(n).map_err(|_| "integer overflow".to_string());
        if !c.display_radius.is_finite()
            || !(0.25..=50.).contains(&c.display_radius)
            || !c.analysis_period.is_finite()
            || !(0.1..=10.).contains(&c.analysis_period)
            || !c.max_input_age.is_finite()
            || !(0.1..=30.).contains(&c.max_input_age)
            || !(1..=100_000).contains(&c.max_display_voxels)
            || !(1..=20_000).contains(&c.max_display_cells)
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
    fn submit(&self, batch: Arc<ObservationBatch>, stamp: i64) -> i32 {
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
    c: &TmapConfig,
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
            TmapVoxel {
                position,
                rgb,
                reserved: 0,
            }
        })
        .collect();
    let mut keys: Vec<_> = t
        .columns
        .keys()
        .copied()
        .filter(|k| {
            let xy = k.center(c.cell_size);
            distance([xy[0], xy[1], center[2]]) <= c.display_radius
        })
        .collect();
    keys.sort_by(|a, b| {
        let xy_a = a.center(c.cell_size);
        let xy_b = b.center(c.cell_size);
        distance([xy_a[0], xy_a[1], center[2]])
            .total_cmp(&distance([xy_b[0], xy_b[1], center[2]]))
            .then(a.cmp(b))
    });
    let clipped_cells = keys.len().saturating_sub(c.max_display_cells as usize) as u64;
    let cells = keys
        .into_iter()
        .take(c.max_display_cells as usize)
        .map(|key| {
            let xy = key.center(c.cell_size);
            let q = t.assess([xy[0], xy[1], center[2]]).ok()?;
            let height = q.support_height.unwrap_or(center[2]);
            let layer = t.columns[&key]
                .layers
                .iter()
                .filter(|l| l.normal.is_some())
                .min_by(|a, b| {
                    (a.centroid[2] - height)
                        .abs()
                        .total_cmp(&(b.centroid[2] - height).abs())
                });
            let reasons = q.reasons.iter().fold(0, |bits, reason| {
                bits | match reason {
                    BlockReason::Slope => 1,
                    BlockReason::Roughness => 2,
                    BlockReason::Step => 4,
                    BlockReason::LowClearance => 8,
                    BlockReason::BodyObstacle => 16,
                    BlockReason::ManualForbidden => 32,
                }
            });
            let unknown = q.unknown.iter().fold(0, |bits, reason| {
                bits | match reason {
                    UnknownReason::NoSupport => 1,
                    UnknownReason::MissingFootprintSupport => 2,
                    UnknownReason::UnobservedBodyVolume => 4,
                }
            });
            Some(TmapCell {
                position: [xy[0], xy[1], height],
                normal: layer.and_then(|l| l.normal).unwrap_or([0.; 3]),
                slope: layer.and_then(|l| l.slope).unwrap_or(-1.),
                roughness: layer.and_then(|l| l.roughness).unwrap_or(-1.),
                clearance: q.observed_clearance.unwrap_or(-1.),
                step: q.max_step.unwrap_or(-1.),
                state: match q.status {
                    Traversability::Unknown => 0,
                    Traversability::Blocked => 1,
                    Traversability::Traversable => 2,
                },
                reasons,
                unknown,
                reserved: 0,
            })
        })
        .collect::<Option<Vec<_>>>()?;
    let session = t.session?;
    let stamp_ns = anchor.checked_add(nanos(t.time?)?)?;
    if stamp_ns < 0 {
        return None;
    }
    let header = TmapHeader {
        revision: t.source_revision,
        generation,
        stamp_ns,
        source: session.source,
        epoch: session.epoch,
        voxel_count: 0,
        cell_count: 0,
        compute_ms: started.elapsed().as_secs_f64() * 1000.,
        clipped_voxels,
        clipped_cells,
        center,
        ..TmapHeader::default()
    };
    Some(Frame {
        header,
        voxels,
        cells,
    })
}

#[no_mangle]
pub extern "C" fn tmap_abi_version() -> u32 {
    1
}
/// # Safety
/// config points to a valid C ABI TmapConfig for this call.
#[no_mangle]
pub unsafe extern "C" fn tmap_create(config: *const TmapConfig) -> *mut c_void {
    catch_unwind(AssertUnwindSafe(|| {
        let config = unsafe { config.as_ref() }?;
        Service::new(*config)
            .ok()
            .map(|s| Box::into_raw(Box::new(s)).cast())
    }))
    .ok()
    .flatten()
    .unwrap_or(std::ptr::null_mut())
}
/// # Safety
/// handle is owned and live; no concurrent callers remain. Null is allowed.
#[no_mangle]
pub unsafe extern "C" fn tmap_destroy(handle: *mut c_void) {
    if !handle.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(unsafe { Box::from_raw(handle.cast::<Service>()) });
        }));
    }
}
fn guard(f: impl FnOnce() -> i32) -> i32 {
    catch_unwind(AssertUnwindSafe(f)).unwrap_or(9)
}
/// # Safety
/// handle is live. May run concurrently with read/submit, never destroy.
#[no_mangle]
pub unsafe extern "C" fn tmap_reset(handle: *const c_void) -> i32 {
    guard(|| {
        let Some(s) = (unsafe { handle.cast::<Service>().as_ref() }) else {
            return 7;
        };
        s.state.lock().unwrap().invalidate(1);
        0
    })
}
/// # Safety
/// Live terrain handle; observations is a live Plio observation handle during this call.
#[no_mangle]
pub unsafe extern "C" fn tmap_submit(
    handle: *const c_void,
    observations: *const c_void,
    stamp: i64,
) -> i32 {
    guard(|| {
        let Some(s) = (unsafe { handle.cast::<Service>().as_ref() }) else {
            return 7;
        };
        let Some(batch) = (unsafe { observations.cast::<Arc<ObservationBatch>>().as_ref() }) else {
            return 7;
        };
        s.submit(Arc::clone(batch), stamp)
    })
}
/// # Safety
/// Live handle; header and counted arrays are valid writable, aligned, nonaliasing.
#[no_mangle]
pub unsafe extern "C" fn tmap_read(
    handle: *const c_void,
    header: *mut TmapHeader,
    voxels: *mut TmapVoxel,
    voxel_capacity: usize,
    cells: *mut TmapCell,
    cell_capacity: usize,
) -> i32 {
    guard(|| {
        let Some(s) = (unsafe { handle.cast::<Service>().as_ref() }) else {
            return 7;
        };
        let Some(out) = (unsafe { header.as_mut() }) else {
            return 7;
        };
        let (frame, mut h) = {
            let state = s.state.lock().unwrap();
            let stale = state
                .last_input
                .is_some_and(|t| t.elapsed() > s.stale_after);
            (
                if stale { None } else { state.frame.clone() },
                TmapHeader {
                    generation: state.generation,
                    dropped_updates: state.dropped,
                    accepted_frames: state.accepted,
                    status: if stale { 3 } else { state.status },
                    ..TmapHeader::default()
                },
            )
        };
        if let Some(frame) = frame {
            if frame.voxels.len() > voxel_capacity
                || frame.cells.len() > cell_capacity
                || (!frame.voxels.is_empty() && voxels.is_null())
                || (!frame.cells.is_empty() && cells.is_null())
            {
                return 7;
            }
            let (dropped, accepted) = (h.dropped_updates, h.accepted_frames);
            h = frame.header;
            h.dropped_updates = dropped;
            h.accepted_frames = accepted;
            h.voxel_count = frame.voxels.len() as u64;
            h.cell_count = frame.cells.len() as u64;
            if !frame.voxels.is_empty() {
                unsafe {
                    std::ptr::copy_nonoverlapping(
                        frame.voxels.as_ptr(),
                        voxels,
                        frame.voxels.len(),
                    );
                }
            }
            if !frame.cells.is_empty() {
                unsafe {
                    std::ptr::copy_nonoverlapping(frame.cells.as_ptr(), cells, frame.cells.len());
                }
            }
        }
        *out = h;
        0
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use terrain_map::map_updates::{Observation, Pose};

    fn config() -> TmapConfig {
        TmapConfig {
            resolution: 0.15,
            half_extent: [5., 5., 3.],
            max_age: 5.,
            max_range: 20.,
            cell_size: 0.25,
            layer_gap: 0.12,
            ground_band: 0.08,
            max_support_slope: 1.,
            min_planar_spread: 0.01,
            robot_length: 0.4,
            robot_width: 0.4,
            robot_height: 0.6,
            imu_height: 1.,
            safety_margin: 0.02,
            max_step: 0.1,
            max_slope: 0.3,
            max_roughness: 0.02,
            layer_tolerance: 0.3,
            display_radius: 3.,
            analysis_period: 0.1,
            max_input_age: 5.,
            cpu_threads: 1,
            input_capacity: 4,
            max_surface_voxels: 10000,
            max_surface_samples: 256,
            max_analysis_samples: 100000,
            max_samples_per_column: 4096,
            min_points: 6,
            max_display_voxels: 1000,
            max_display_cells: 1000,
            integrate_rays: 0,
            reserved: 0,
        }
    }
    fn batch(sequence: u64, epoch: u64, tiny: bool) -> Arc<ObservationBatch> {
        let mut points = Vec::new();
        for ix in -2..=2 {
            for iy in -2..=2 {
                for dx in [-0.09, -0.03, 0.03, 0.09] {
                    for dy in [-0.09, -0.03, 0.03, 0.09] {
                        for z in [-1., -0.5] {
                            if tiny && (ix != 0 || iy != 0 || z != -1.) {
                                continue;
                            }
                            points.push(Observation {
                                time: sequence as f64,
                                origin: [0., 0., 0.],
                                endpoint: [
                                    (ix as f64 + 0.5) * 0.25 + dx,
                                    (iy as f64 + 0.5) * 0.25 + dy,
                                    z,
                                ],
                            });
                        }
                    }
                }
            }
        }
        Arc::new(
            ObservationBatch::from_points(
                ObservationReset {
                    session: SessionId { source: 77, epoch },
                    next_sequence: sequence,
                },
                sequence as f64 - 0.1,
                sequence as f64,
                Pose {
                    position: [0.125, 0.125, 0.],
                    orientation: [0., 0., 0., 1.],
                },
                0.3,
                points,
            )
            .unwrap(),
        )
    }
    fn wait_frame(s: &Service, epoch: u64, after: u64) -> Arc<Frame> {
        let until = Instant::now() + Duration::from_secs(3);
        loop {
            if let Some(f) = s.state.lock().unwrap().frame.clone() {
                if f.header.epoch == epoch && f.header.generation >= after {
                    return f;
                }
            }
            assert!(
                Instant::now() < until,
                "terrain worker failed to produce a frame"
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }
    // C布局、配置与空指针错误不允许越过ABI崩溃。
    #[test]
    fn terrain_layout_and_invalid_arguments() {
        assert_eq!(std::mem::size_of::<TmapConfig>(), 264);
        assert_eq!(std::mem::size_of::<TmapVoxel>(), 32);
        assert_eq!(std::mem::size_of::<TmapCell>(), 96);
        assert_eq!(std::mem::size_of::<TmapHeader>(), 128);
        unsafe {
            assert!(tmap_create(std::ptr::null()).is_null());
            let mut c = config();
            c.robot_height = -1.;
            assert!(tmap_create(&c).is_null());
            assert_eq!(tmap_reset(std::ptr::null()), 7);
            assert_eq!(tmap_submit(std::ptr::null(), std::ptr::null(), 0), 7);
            tmap_destroy(std::ptr::null_mut());
        }
    }
    // 原生观测通过Arc共享，渲染保留原始ROS时戳并输出低净空原因。
    #[test]
    fn native_handoff_and_stamp_and_classification() {
        let s = Service::new(config()).unwrap();
        let b = batch(1, 0, false);
        assert_eq!(s.submit(Arc::clone(&b), 100_000_000_000), 0);
        let f = wait_frame(&s, 0, 0);
        assert_eq!(f.header.stamp_ns, 100_000_000_000);
        assert!(!f.voxels.is_empty());
        assert!(!f.cells.is_empty());
        assert!(f.cells.iter().any(|c| c.state == 1 && c.reasons & 8 != 0));
        assert!(f.cells.iter().all(|c| c
            .position
            .iter()
            .chain(c.normal.iter())
            .all(|p| p.is_finite())));
        let map = s.handle.latest();
        for group in b.voxels.iter() {
            assert!(Arc::ptr_eq(
                &group.points,
                &map.surfaces.voxel(group.key).unwrap().samples
            ));
        }
        let mut h = TmapHeader::default();
        assert_eq!(
            unsafe {
                tmap_read(
                    (&s as *const Service).cast(),
                    &mut h,
                    std::ptr::null_mut(),
                    0,
                    std::ptr::null_mut(),
                    0,
                )
            },
            7
        );
    }
    // 显示预算只裁剪输出并报告数量，不能越过C缓冲区或偷偷截断源地图。
    #[test]
    fn display_limits_are_reported_without_truncating_the_map() {
        let mut c = config();
        c.max_display_voxels = 3;
        c.max_display_cells = 2;
        let s = Service::new(c).unwrap();
        assert_eq!(s.submit(batch(1, 0, false), 100_000_000_000), 0);
        let f = wait_frame(&s, 0, 0);
        assert_eq!(f.voxels.len(), 3);
        assert_eq!(f.cells.len(), 2);
        assert!(f.header.clipped_voxels > 0 && f.header.clipped_cells > 0);
        assert!(s.handle.latest().surfaces.voxel_count() > 3);
        let mut voxels = vec![
            TmapVoxel {
                position: [0.; 3],
                rgb: 0,
                reserved: 0
            };
            3
        ];
        let mut cells = f.cells.clone();
        let mut header = TmapHeader::default();
        assert_eq!(
            unsafe {
                tmap_read(
                    (&s as *const Service).cast(),
                    &mut header,
                    voxels.as_mut_ptr(),
                    voxels.len(),
                    cells.as_mut_ptr(),
                    cells.len(),
                )
            },
            0
        );
        assert_eq!(header.voxel_count, 3);
        assert_eq!(header.cell_count, 2);
    }
    // 丢序和换会话必须显式重同步，不能将缺帧旧地图冒充完整结果。
    #[test]
    fn gaps_reset_and_epoch_withdraw_old_geometry() {
        let s = Service::new(config()).unwrap();
        assert_eq!(s.submit(batch(1, 0, false), 100_000_000_000), 0);
        let first = wait_frame(&s, 0, 0);
        assert_eq!(s.submit(batch(3, 0, true), 102_000_000_000), 0);
        let next = wait_frame(&s, 0, first.header.generation + 1);
        assert!(next.voxels.len() < first.voxels.len());
        assert_eq!(unsafe { tmap_reset((&s as *const Service).cast()) }, 0);
        assert!(s.state.lock().unwrap().frame.is_none());
        let generation = s.state.lock().unwrap().generation;
        assert_eq!(s.submit(batch(1, 1, true), 1_000_000_000), 0);
        let last = wait_frame(&s, 1, generation + 1);
        assert_eq!(last.header.stamp_ns, 1_000_000_000);
    }
    // 输入停更必须撤销显示，不能不断重发旧点云让下游误认新观测。
    #[test]
    fn stale_input_is_withdrawn() {
        let mut c = config();
        c.max_input_age = 0.3;
        let s = Service::new(c).unwrap();
        assert_eq!(s.submit(batch(1, 0, false), 100_000_000_000), 0);
        wait_frame(&s, 0, 0);
        std::thread::sleep(Duration::from_millis(350));
        let mut header = TmapHeader::default();
        assert_eq!(
            unsafe {
                tmap_read(
                    (&s as *const Service).cast(),
                    &mut header,
                    std::ptr::null_mut(),
                    0,
                    std::ptr::null_mut(),
                    0,
                )
            },
            0
        );
        assert_eq!(header.status, 3);
        assert_eq!(header.voxel_count, 0);
    }
    // 冻结单线程调度以确定性填满队列；拒绝之后旧显示必须失效并可恢复。
    #[test]
    fn bounded_admission_recovers_without_silent_gap() {
        let mut c = config();
        c.input_capacity = 2;
        let s = Service::new(c).unwrap();
        let (started_tx, started_rx) = std::sync::mpsc::channel();
        let (release_tx, release_rx) = std::sync::mpsc::channel();
        s.runtime.spawn(async move {
            started_tx.send(()).unwrap();
            release_rx.recv().unwrap();
        });
        started_rx.recv_timeout(Duration::from_secs(2)).unwrap();
        let initial = ObservationReset {
            session: SessionId {
                source: 77,
                epoch: 0,
            },
            next_sequence: 1,
        };
        let _prefill = s
            .handle
            .try_submit_update(MapUpdate::Reset(initial))
            .unwrap();
        assert_eq!(s.submit(batch(1, 0, false), 100_000_000_000), 10);
        assert!(s.state.lock().unwrap().frame.is_none());
        assert_eq!(s.state.lock().unwrap().dropped, 1);
        release_tx.send(()).unwrap();
        let until = Instant::now() + Duration::from_secs(2);
        loop {
            if s.submit(batch(2, 0, true), 101_000_000_000) == 0 {
                break;
            }
            assert!(Instant::now() < until);
            std::thread::sleep(Duration::from_millis(10));
        }
        wait_frame(&s, 0, 0);
    }
}
