//! Point-LIO ROS 2 node. Subscribes to the Livox IMU and CustomMsg point cloud,
//! runs the native Rust `point-lio` core on one worker thread and publishes
//! odometry (at IMU rate), path, TF, diagnostics and the optional terrain display.
mod display;
mod output;
mod params;
mod terrain;

use display::TerrainDisplay;
use observation_filter::{Config as FilterConfig, ObservationFilter};
use params::Result;
use point_lio::{Config, ImuSample, LidarPoint, PointLio, Scan, UnitQuaternion, Vector3};
use rclrs::{
    log_error, log_info, log_warn, Context, CreateBasicExecutor, IntoPrimitiveOptions,
    IntoTimerOptions, Logger, Node, SpinOptions,

};
use ros_env::{
    builtin_interfaces, diagnostic_msgs, geometry_msgs, livox_ros_driver2, nav_msgs, sensor_msgs,
    tf2_msgs,
};
use std::{
    collections::VecDeque,
    panic::{catch_unwind, AssertUnwindSafe},
    sync::{
        atomic::{AtomicU64, Ordering},
        Arc, Condvar, Mutex, MutexGuard,
    },
    time::{Duration, Instant},
};

pub fn stamp(ns: i64) -> builtin_interfaces::msg::Time {
    builtin_interfaces::msg::Time {
        sec: ns.div_euclid(1_000_000_000) as i32,
        nanosec: ns.rem_euclid(1_000_000_000) as u32,
    }
}
fn header_ns(t: &builtin_interfaces::msg::Time) -> i64 {
    i64::from(t.sec) * 1_000_000_000 + i64::from(t.nanosec)
}

struct QueuedImu {
    stamp: i64,
    imu: ImuSample, // `time` is filled in by the worker once the origin is known.
}
struct QueuedScan {
    start: i64,
    end: i64,
    points: Vec<LidarPoint>, // `offset` is seconds from `start`.
    received: Instant,
}

struct Settings {
    odom_frame: String,
    imu_frame: String,
    stride: usize,
    scan_capacity: usize,
    imu_capacity: usize,
    min_matches: usize,
    path_capacity: usize,
    acceleration_scale: f64,
}

#[derive(Default)]
struct Shared {
    imus: VecDeque<QueuedImu>,
    scans: VecDeque<QueuedScan>,
    path: VecDeque<geometry_msgs::msg::PoseStamped>,
    stop: bool,
    reset_pending: bool,
    tracking: bool,
    failed: bool,
    last_imu: Option<i64>,
    last_scan: Option<i64>,
    last_published: Option<i64>,
    generation: u64,
    resets: u64,
    dropped_scans: u64,
    reordered_imu: u64,
    processed: u64,
    matches: u64,
    map_points: u64,
    compute_ms: f64,
    latency_ms: f64,
    state: String,
    last_output: Option<Instant>,
}

struct App {
    settings: Settings,
    shared: Mutex<Shared>,
    wake: Condvar,
    invalid_scans: AtomicU64,
    logger: Logger,
    clock: rclrs::Clock,
    terrain: Option<TerrainDisplay>,
    // Outlier rejection in front of terrain_map. None when terrain or the filter is off.
    filter: Option<Mutex<ObservationFilter>>,
    odometry: rclrs::Publisher<nav_msgs::msg::Odometry>,
    path: rclrs::Publisher<nav_msgs::msg::Path>,
    diagnostics: rclrs::Publisher<diagnostic_msgs::msg::DiagnosticArray>,
    tf: rclrs::Publisher<tf2_msgs::msg::TFMessage>,
}

impl App {
    fn lock(&self) -> MutexGuard<'_, Shared> {
        self.shared.lock().unwrap_or_else(|e| e.into_inner())
    }
    fn now_ns(&self) -> i64 {
        self.clock.now().nsec
    }
    fn reset_filter(&self) {
        if let Some(f) = &self.filter {
            f.lock().unwrap_or_else(|e| e.into_inner()).reset();
        }
    }

    // Caller holds the lock. The generation counter keeps a computation that
    // started before the reset from publishing afterwards.
    fn reset_locked(&self, sh: &mut Shared, reason: &str) {
        log_warn!(&self.logger, "Reset Point-LIO: {}", reason);
        sh.path.clear();
        sh.last_published = None;
        let mut empty = nav_msgs::msg::Path::default();
        empty.header.frame_id = self.settings.odom_frame.clone();
        empty.header.stamp = stamp(self.now_ns());
        let _ = self.path.publish(empty);
        if let Some(t) = &self.terrain {
            t.reset();
        }
        self.reset_filter();
        sh.generation += 1;
        sh.reset_pending = true;
        sh.imus.clear();
        sh.scans.clear();
        sh.last_imu = None;
        sh.last_scan = None;
        sh.state = format!("reset: {reason}");
        sh.resets += 1;
        sh.tracking = false;
    }

    fn receive_imu(&self, m: sensor_msgs::msg::Imu) {
        let at = header_ns(&m.header.stamp);
        if at < 0 {
            return;
        }
        let k = self.settings.acceleration_scale;
        let gyro = Vector3::new(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
        let accel = Vector3::new(
            m.linear_acceleration.x * k,
            m.linear_acceleration.y * k,
            m.linear_acceleration.z * k,
        );
        if !gyro.iter().chain(accel.iter()).all(|v| v.is_finite()) {
            return;
        }
        let mut sh = self.lock();
        if let Some(last) = sh.last_imu {
            if at <= last {
                if last - at > 500_000_000 {
                    self.reset_locked(&mut sh, "IMU clock rollback");
                } else {
                    sh.reordered_imu += 1;
                    return;
                }
            }
        }
        if sh.imus.len() >= self.settings.imu_capacity {
            self.reset_locked(&mut sh, "IMU queue overflow");
        }
        sh.last_imu = Some(at);
        sh.imus.push_back(QueuedImu {
            stamp: at,
            imu: ImuSample { time: 0., angular_velocity: gyro, acceleration: accel },
        });
        drop(sh);
        self.wake.notify_one();
    }

    fn receive_scan(&self, m: livox_ros_driver2::msg::CustomMsg) {
        let invalid = || {
            self.invalid_scans.fetch_add(1, Ordering::Relaxed);
        };
        if m.timebase > i64::MAX as u64
            || m.point_num as usize != m.points.len()
            || m.points.len() > 100_000
            || m.points.is_empty()
        {
            return invalid();
        }
        let start = m.timebase as i64;
        let received = Instant::now();
        let mut max_offset = 0u32;
        let mut points = Vec::with_capacity(m.points.len() / self.settings.stride + 1);
        for (i, p) in m.points.iter().enumerate() {
            max_offset = max_offset.max(p.offset_time);
            if i % self.settings.stride != 0
                || !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            {
                continue;
            }
            let tag = p.tag & 0x30;
            if tag != 0 && tag != 0x10 {
                continue;
            }
            points.push(LidarPoint {
                position: Vector3::new(f64::from(p.x), f64::from(p.y), f64::from(p.z)),
                intensity: f32::from(p.reflectivity),
                offset: f64::from(p.offset_time) * 1e-9,
            });
        }
        if max_offset > 200_000_000 {
            return invalid();
        }
        let end = start + i64::from(max_offset);
        let mut sh = self.lock();
        if let Some(last) = sh.last_scan {
            if start <= last {
                if last - start > 500_000_000 {
                    self.reset_locked(&mut sh, "LiDAR clock rollback");
                } else {
                    return invalid();
                }
            }
        }
        sh.last_scan = Some(start);
        if sh.scans.len() >= self.settings.scan_capacity {
            sh.scans.pop_front();
            sh.dropped_scans += 1;
        }
        sh.scans.push_back(QueuedScan { start, end, points, received });
        drop(sh);
        self.wake.notify_one();
    }

    fn publish_tf(&self, at: builtin_interfaces::msg::Time, position: Vector3<f64>, q: &UnitQuaternion<f64>) {
        let mut t = geometry_msgs::msg::TransformStamped::default();
        t.header.stamp = at;
        t.header.frame_id = self.settings.odom_frame.clone();
        t.child_frame_id = self.settings.imu_frame.clone();
        t.transform.translation = geometry_msgs::msg::Vector3 { x: position.x, y: position.y, z: position.z };
        t.transform.rotation = output::quaternion(q);
        let _ = self.tf.publish(tf2_msgs::msg::TFMessage { transforms: vec![t] });
    }

    // Caller holds the lock and has checked the generation. Publishes the
    // latest IMU-propagated state (state time is seconds since `origin`).
    fn publish_predicted(&self, sh: &mut Shared, core: &PointLio, origin: i64) {
        if !sh.tracking {
            return;
        }
        let Ok((state, covariance)) = core.predict_latest() else {
            return;
        };
        let at = origin + (state.time * 1e9).round() as i64;
        if sh.last_published.is_some_and(|last| at <= last) {
            return;
        }
        sh.last_published = Some(at);
        let odometry = output::odometry(
            &state,
            &covariance,
            stamp(at),
            &self.settings.odom_frame,
            &self.settings.imu_frame,
        );
        let _ = self.odometry.publish(odometry);
        self.publish_tf(stamp(at), state.position, &state.orientation);
        sh.last_output = Some(Instant::now());
    }

    fn append_path(&self, sh: &mut Shared, state: &point_lio::State, at: i64) {
        let mut pose = geometry_msgs::msg::PoseStamped::default();
        pose.header.stamp = stamp(at);
        pose.header.frame_id = self.settings.odom_frame.clone();
        pose.pose.position = geometry_msgs::msg::Point {
            x: state.position.x,
            y: state.position.y,
            z: state.position.z,
        };
        pose.pose.orientation = output::quaternion(&state.orientation);
        sh.path.push_back(pose);
        if sh.path.len() > self.settings.path_capacity {
            sh.path.pop_front();
        }
    }

    fn publish_path(&self) {
        let sh = self.lock();
        let mut path = nav_msgs::msg::Path::default();
        path.header.frame_id = self.settings.odom_frame.clone();
        path.header.stamp = sh
            .path
            .back()
            .map_or_else(|| stamp(self.now_ns()), |p| p.header.stamp.clone());
        path.poses = sh.path.iter().cloned().collect();
        drop(sh);
        let _ = self.path.publish(path);
    }

    fn diagnostic(&self) {
        use diagnostic_msgs::msg::{DiagnosticStatus, KeyValue};
        let kv = |key: &str, value: String| KeyValue { key: key.to_string(), value };
        let mut s = DiagnosticStatus {
            name: "point_lio/estimator".into(),
            hardware_id: "MID-360".into(),
            ..Default::default()
        };
        {
            let sh = self.lock();
            let age = sh.last_output.map_or(f64::INFINITY, |t| t.elapsed().as_secs_f64());
            s.message = sh.state.clone();
            s.level = if sh.failed { 2 } else { u8::from(!(sh.tracking && age < 1.)) };
            if age >= 1. && sh.tracking {
                s.message = "odometry stale".into();
            }
            s.values = vec![
                kv("processed_scans", sh.processed.to_string()),
                kv("matches", sh.matches.to_string()),
                kv("map_points", sh.map_points.to_string()),
                kv("compute_ms", format!("{:.6}", sh.compute_ms)),
                kv("receive_to_output_ms", format!("{:.6}", sh.latency_ms)),
                kv("pending_scans", sh.scans.len().to_string()),
                kv("pending_imu", sh.imus.len().to_string()),
                kv("dropped_scans", sh.dropped_scans.to_string()),
                kv("invalid_scans", self.invalid_scans.load(Ordering::Relaxed).to_string()),
                kv("reordered_imu", sh.reordered_imu.to_string()),
                kv("resets", sh.resets.to_string()),
                kv("output_age_s", format!("{age:.6}")),
            ];
        }
        let mut array = diagnostic_msgs::msg::DiagnosticArray::default();
        array.header.stamp = stamp(self.now_ns());
        array.status.push(s);
        if let Some(terrain) = &self.terrain {
            let h = terrain.stats();
            array.status.push(DiagnosticStatus {
                level: match h.status {
                    0 => 0,
                    4 => 2,
                    _ => 1,
                },
                name: "terrain_map/analysis".into(),
                message: match h.status {
                    0 => "ready",
                    3 => "input stale",
                    _ => "waiting/resynchronizing/error",
                }
                .into(),
                hardware_id: "MID-360".into(),
                values: vec![
                    kv("source_revision", h.revision.to_string()),
                    kv("generation", h.generation.to_string()),
                    kv("status", h.status.to_string()),
                    kv("accepted_frames", h.accepted_frames.to_string()),
                    kv("dropped_updates", h.dropped_updates.to_string()),
                    kv("compute_ms", format!("{:.6}", h.compute_ms)),
                    kv("display_voxels", h.voxel_count.to_string()),
                    kv("display_occupancy", h.occupancy_count.to_string()),
                    kv("clipped_occupancy", h.clipped_occupancy.to_string()),
                    kv("clipped_voxels", h.clipped_voxels.to_string()),
                ],
            });
        }
        if let Some(f) = &self.filter {
            let st = f.lock().unwrap_or_else(|e| e.into_inner()).stats();
            array.status.push(DiagnosticStatus {
                level: 0,
                name: "terrain_map/observation_filter".into(),
                message: "active".into(),
                hardware_id: "MID-360".into(),
                values: vec![
                    kv("input_points", st.input_points.to_string()),
                    kv("output_points", st.output_points.to_string()),
                    kv("input_voxels", st.input_voxels.to_string()),
                    kv("output_voxels", st.output_voxels.to_string()),
                    kv("tracked_voxels", st.tracked_voxels.to_string()),
                    kv("height_removed_points", st.height_removed_points.to_string()),
                ],
            });
        }
        let _ = self.diagnostics.publish(array);
    }

    fn work(&self, config: Config) {
        let outcome = catch_unwind(AssertUnwindSafe(|| self.work_loop(config)));
        if outcome.is_err() {
            let mut sh = self.lock();
            sh.state = "worker failed".into();
            sh.failed = true;
            sh.tracking = false;
            log_error!(&self.logger, "worker failed");
        }
    }

    fn work_loop(&self, config: Config) {
        let mut core = PointLio::new(config).expect("validated at startup");
        let (mut origin, mut last_fed): (Option<i64>, Option<i64>) = (None, None);
        let mut generation = 0u64;
        loop {
            let (incoming, scan, reset);
            {
                let mut sh = self.lock();
                let fed = last_fed;
                sh = self
                    .wake
                    .wait_while(sh, |s| {
                        !(s.stop
                            || s.reset_pending
                            || !s.imus.is_empty()
                            || s.scans.front().is_some_and(|f| fed.is_some_and(|t| t >= f.end)))
                    })
                    .unwrap_or_else(|e| e.into_inner());
                if sh.stop {
                    return;
                }
                reset = sh.reset_pending;
                if reset {
                    sh.reset_pending = false;
                    generation = sh.generation;
                }
                incoming = std::mem::take(&mut sh.imus);
                let reached = [if reset { None } else { last_fed }, incoming.back().map(|i| i.stamp)]
                    .into_iter()
                    .flatten()
                    .max();
                scan = match (sh.scans.front(), reached) {
                    (Some(front), Some(t)) if t >= front.end => sh.scans.pop_front(),
                    _ => None,
                };
            }
            if reset {
                core.reset();
                origin = None;
                last_fed = None;
            }
            let had_imu = !incoming.is_empty();
            let mut bad = false;
            for s in incoming {
                let base = *origin.get_or_insert(s.stamp);
                if last_fed.is_some_and(|t| s.stamp - t > 50_000_000) {
                    let mut sh = self.lock();
                    self.reset_locked(&mut sh, "IMU gap > 50ms");
                    bad = true;
                    break;
                }
                let mut sample = s.imu;
                sample.time = (s.stamp - base) as f64 * 1e-9;
                let result = core.push_imu(sample);
                last_fed = Some(s.stamp);
                match result {
                    Ok(()) => {}
                    Err(point_lio::Error::NotStationary) => {
                        self.lock().state = "waiting for stationary IMU".into();
                    }
                    Err(e) => {
                        let mut sh = self.lock();
                        self.reset_locked(&mut sh, &format!("IMU status {e}"));
                        bad = true;
                        break;
                    }
                }
            }
            let Some(origin) = origin else { continue };
            if !bad && had_imu && scan.is_none() {
                let mut sh = self.lock();
                if generation == sh.generation {
                    self.publish_predicted(&mut sh, &core, origin);
                }
            }
            let Some(scan) = scan.filter(|_| !bad) else { continue };
            let Some(state_time) = core.state().map(|s| s.time) else {
                self.lock().state = "initializing stationary IMU".into();
                continue;
            };
            let end = (scan.end - origin) as f64 * 1e-9;
            if end <= state_time {
                continue;
            }
            let original_start = (scan.start - origin) as f64 * 1e-9;
            let start = original_start.max(state_time);
            // Crop only already-consumed acquisition times; never rewrite point order/time.
            let points: Vec<LidarPoint> = scan
                .points
                .into_iter()
                .filter_map(|mut p| {
                    let time = original_start + p.offset;
                    (time >= start).then(|| {
                        p.offset = time - start;
                        p
                    })
                })
                .collect();
            let begin = Instant::now();
            let result = catch_unwind(AssertUnwindSafe(|| {
                core.process_scan(&Scan { start_time: start, end_time: end, points })
            }));
            let compute_ms = begin.elapsed().as_secs_f64() * 1000.;
            let latency_ms = scan.received.elapsed().as_secs_f64() * 1000.;
            let mut sh = self.lock();
            if generation != sh.generation {
                continue;
            }
            sh.compute_ms = compute_ms;
            sh.latency_ms = latency_ms;
            let result = match result {
                Ok(Ok(r)) => r,
                Ok(Err(e)) => {
                    self.reset_locked(&mut sh, &format!("scan status {e}"));
                    continue;
                }
                Err(_) => {
                    self.reset_locked(&mut sh, "scan status panic");
                    continue;
                }
            };
            sh.matches = result.matched_points as u64;
            sh.map_points = result.map_points as u64;
            sh.processed += 1;
            sh.tracking = result.matched_points >= self.settings.min_matches;
            sh.state = if sh.tracking { "tracking" } else { "insufficient plane matches" }.into();
            if !sh.tracking {
                if let Some(t) = &self.terrain {
                    t.reset();
                }
                self.reset_filter();
                continue;
            }
            if let Some(t) = &self.terrain {
                let batch = match &self.filter {
                    None => Some(Arc::clone(&result.observations)),
                    Some(f) => {
                        let mut f = f.lock().unwrap_or_else(|e| e.into_inner());
                        match f.apply(&result.observations) {
                            Ok(b) => Some(b),
                            Err(e) => {
                                // Skipping a batch makes terrain_map resynchronize on the next one.
                                log_warn!(&self.logger, "Observation filter failed: {}", e);
                                f.reset();
                                None
                            }
                        }
                    }
                };
                if let Some(batch) = batch {
                    t.submit(batch, scan.end);
                }
            }
            // The scan result only extends the path; odometry and TF come from the
            // IMU-rate prediction, which starts from this corrected state.
            self.append_path(&mut sh, &result.state, scan.end);
            self.publish_predicted(&mut sh, &core, origin);
        }
    }
}

fn require(ok: bool, what: &str) -> Result<()> {
    if ok { Ok(()) } else { Err(what.to_string().into()) }
}

fn build(node: &Node) -> Result<(Arc<App>, Config, [f64; 3], [f64; 4])> {
    let odom_frame = params::text(node, "odom_frame", "odom")?;
    let imu_frame = params::text(node, "imu_frame", "lio_imu")?;
    let lidar_frame = params::text(node, "lidar_frame", "livox_frame")?;
    require(
        odom_frame != imu_frame
            && imu_frame != lidar_frame
            && odom_frame != lidar_frame
            && !odom_frame.is_empty()
            && !imu_frame.is_empty()
            && !lidar_frame.is_empty(),
        "frame names must be distinct and nonempty",
    )?;
    let path_capacity = params::integer(node, "path_capacity", 3000)?;
    require((1..=100_000).contains(&path_capacity), "invalid path_capacity")?;
    let stride = params::integer(node, "point_stride", 2)?;
    let scan_capacity = params::integer(node, "scan_queue_capacity", 2)?;
    let imu_capacity = params::integer(node, "imu_queue_capacity", 4000)?;
    let min_matches = params::integer(node, "min_matches", 20)?;
    let acceleration_scale = params::number(node, "acceleration_scale", 9.81)?;
    let t: [f64; 3] = params::numbers(node, "lidar_to_imu_translation", &[-0.011, -0.02329, 0.04412])?
        .try_into()
        .map_err(|_| "invalid bridge parameters")?;
    let q: [f64; 4] = params::numbers(node, "lidar_to_imu_quaternion", &[0., 0., 0., 1.])?
        .try_into()
        .map_err(|_| "invalid bridge parameters")?;
    let map_capacity = params::integer(node, "map_capacity", 100_000)?;
    require(
        stride >= 1
            && (1..=100).contains(&scan_capacity)
            && (100..=20_000).contains(&imu_capacity)
            && min_matches >= 1
            && acceleration_scale.is_finite()
            && acceleration_scale > 0.
            && map_capacity >= 5,
        "invalid bridge parameters",
    )?;
    require(
        t.iter().chain(q.iter()).all(|x| x.is_finite())
            && (q.iter().map(|x| x * x).sum::<f64>() - 1.).abs() <= 1e-8,
        "invalid LiDAR to IMU extrinsics",
    )?;
    let defaults = Config::default();
    let config = Config {
        gyro_process_variance: params::number(node, "gyro_process_variance", defaults.gyro_process_variance)?,
        accel_process_variance: params::number(node, "accel_process_variance", defaults.accel_process_variance)?,
        lidar_to_imu_translation: Vector3::from(t),
        lidar_to_imu_rotation: UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
            q[3], q[0], q[1], q[2],
        )),
        min_range: params::number(node, "min_range", 0.5)?,
        max_range: params::number(node, "max_range", 30.)?,
        voxel_size: params::number(node, "voxel_size", 0.3)?,
        filter_size_map: params::number(node, "filter_size_map", 0.3)?,
        map_capacity: map_capacity as usize,
        ..Config::default()
    };
    // Reject an invalid configuration here, not inside the worker thread.
    PointLio::new(config.clone()).map_err(|e| format!("Point-LIO configuration invalid: {e}"))?;
    let terrain = if params::flag(node, "terrain.enabled", false)? {
        Some(TerrainDisplay::new(node, &odom_frame)?)
    } else {
        None
    };
    let filter = if terrain.is_some() && params::flag(node, "observation_filter.enabled", true)? {
        let d = FilterConfig::default();
        let config = FilterConfig {
            min_voxel_points: params::integer(node, "observation_filter.min_voxel_points", d.min_voxel_points as i64)?
                .max(0) as usize,
            window_frames: params::integer(node, "observation_filter.window_frames", d.window_frames as i64)?
                .max(0) as usize,
            min_frames: params::integer(node, "observation_filter.min_frames", d.min_frames as i64)?
                .max(0) as usize,
            max_tracked_voxels: params::integer(
                node,
                "observation_filter.max_tracked_voxels",
                d.max_tracked_voxels as i64,
            )?
            .max(0) as usize,
            mount_translation: params::numbers(node, "observation_filter.lidar_mount.translation", &[0., 0., 0.])?
                .try_into()
                .map_err(|_| "observation_filter.lidar_mount.translation requires 3 values")?,
            mount_rotation: params::numbers(node, "observation_filter.lidar_mount.quaternion", &[0., 0., 0., 1.])?
                .try_into()
                .map_err(|_| "observation_filter.lidar_mount.quaternion requires 4 values (x y z w)")?,
            ground_height: params::number(node, "observation_filter.ground_height", f64::NEG_INFINITY)?,
            ceiling_height: params::number(node, "observation_filter.ceiling_height", f64::INFINITY)?,
        };
        Some(Mutex::new(
            ObservationFilter::new(config).map_err(|e| format!("observation_filter configuration invalid: {e}"))?,
        ))
    } else {
        None
    };
    let app = Arc::new(App {
        settings: Settings {
            odom_frame,
            imu_frame,
            stride: stride as usize,
            scan_capacity: scan_capacity as usize,
            imu_capacity: imu_capacity as usize,
            min_matches: min_matches as usize,
            path_capacity: path_capacity as usize,
            acceleration_scale,
        },
        shared: Mutex::new(Shared {
            state: "initializing stationary IMU".into(),
            ..Default::default()
        }),
        wake: Condvar::new(),
        invalid_scans: AtomicU64::new(0),
        logger: node.logger().clone(),
        clock: node.get_clock(),
        terrain,
        filter,
        odometry: node.create_publisher("point_lio/odometry".keep_last(10))?,
        path: node.create_publisher("point_lio/path".keep_last(1).transient_local())?,
        diagnostics: node.create_publisher("point_lio/diagnostics".keep_last(10))?,
        tf: node.create_publisher("/tf".keep_last(100))?,
    });
    Ok((app, config, t, q))
}

fn run() -> Result<()> {
    let context = Context::default_from_env()?;
    let mut executor = context.create_basic_executor();
    let node = executor.create_node("point_lio")?;
    let (app, config, t, q) = build(&node)?;

    // Static extrinsic IMU -> LiDAR, latched like tf2's StaticTransformBroadcaster.
    let static_tf = node.create_publisher::<tf2_msgs::msg::TFMessage>("/tf_static".keep_last(100).transient_local())?;
    let mut extrinsic = geometry_msgs::msg::TransformStamped::default();
    extrinsic.header.stamp = stamp(app.now_ns());
    extrinsic.header.frame_id = app.settings.imu_frame.clone();
    extrinsic.child_frame_id = node
        .declare_parameter("lidar_frame")
        .default(std::sync::Arc::<str>::from("livox_frame"))
        .read_only()
        .map(|p| p.get().to_string())
        .unwrap_or_else(|_| "livox_frame".into());
    extrinsic.transform.translation = geometry_msgs::msg::Vector3 { x: t[0], y: t[1], z: t[2] };
    extrinsic.transform.rotation = geometry_msgs::msg::Quaternion { x: q[0], y: q[1], z: q[2], w: q[3] };
    static_tf.publish(tf2_msgs::msg::TFMessage { transforms: vec![extrinsic] })?;

    let imu_app = Arc::clone(&app);
    let _imu = node.create_subscription(
        "livox/imu".sensor_data_qos().keep_last(1000),
        move |m: sensor_msgs::msg::Imu| imu_app.receive_imu(m),
    )?;
    let lidar_app = Arc::clone(&app);
    let _lidar = node.create_subscription(
        "livox/lidar".sensor_data_qos().keep_last(5),
        move |m: livox_ros_driver2::msg::CustomMsg| lidar_app.receive_scan(m),
    )?;
    let every = |ms| Duration::from_millis(ms).steady_time();
    let path_app = Arc::clone(&app);
    let _path_timer = node.create_timer_repeating(every(500), move || path_app.publish_path())?;
    let diag_app = Arc::clone(&app);
    let _diag_timer = node.create_timer_repeating(every(1000), move || diag_app.diagnostic())?;
    let terrain_app = Arc::clone(&app);
    let _terrain_timer = node.create_timer_repeating(every(500), move || {
        if let Some(t) = &terrain_app.terrain {
            t.poll();
        }
    })?;

    let worker_app = Arc::clone(&app);
    let worker = std::thread::Builder::new()
        .name("point-lio".into())
        .spawn(move || worker_app.work(config))?;
    log_info!(
        node.logger(),
        "Rust Point-LIO ready; hold MID-360 stationary for IMU initialization; stride={}",
        app.settings.stride
    );
    let errors = executor.spin(SpinOptions::default());
    app.lock().stop = true;
    app.wake.notify_one();
    let _ = worker.join();
    match errors.into_iter().next() {
        Some(e) => Err(e.into()),
        None => Ok(()),
    }
}

fn main() {
    if let Err(e) = run() {
        eprintln!("[ERROR] [point_lio]: {e}");
        std::process::exit(1);
    }
}
