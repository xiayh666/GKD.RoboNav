//! Native sensor pipeline. No ROS messages, executor, clocks or rendering dependency.
mod support;
use observation_filter::{Config as FilterConfig, ObservationFilter};
use point_lio::{
    Config as LioConfig, ImuSample, LidarPoint, PointLio, Scan, UnitQuaternion, Vector3,
};
use serde::{Deserialize, Serialize};
use terrain_map::{
    map_updates::{MapUpdate, ObservationReset},
    Config as MapConfig, Mapper,
};

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Config {
    pub accumulate_observations: bool,
    pub point_stride: usize,
    pub min_matches: usize,
    pub lidar_to_imu_translation: [f64; 3],
    pub lidar_to_imu_rotation: [f64; 3], // rotation vector, radians
    pub gyro_process_variance: f64,
    pub accel_process_variance: f64,
    pub min_range: f64,
    pub max_range: f64,
    /// None preserves the legacy rolling map. Some enables local/global ownership.
    pub local_map_radius: Option<f64>,
    pub global_map_max_age: f64,
    pub global_grid_size: [f64; 2],
    pub global_grid_resolution: f64,
    pub grid_size: [f64; 2],
    pub grid_resolution: f64,
    pub max_age: f64,
    /// Opt-in three-dimensional ray evidence and active geometry clearing.
    pub integrate_observation_rays: bool,
    pub mount_translation: [f64; 3],
    pub mount_rotation: [f64; 3], // IMU in ground-aligned robot frame
    pub ground_height: f64,
    pub ceiling_height: f64,
    pub min_voxel_points: usize,
    pub window_frames: usize,
    pub min_frames: usize,
    pub emit_denoise_evidence: bool,
    pub support_interpolation_m: f64,
    pub support_height_tolerance: f64,
    pub initial_support_radius: f64,
}
impl Default for Config {
    fn default() -> Self {
        Self {
            accumulate_observations: true,
            point_stride: 2,
            min_matches: 20,
            lidar_to_imu_translation: [-0.011, -0.02329, 0.04412],
            lidar_to_imu_rotation: [0.; 3],
            gyro_process_variance: 1000.,
            accel_process_variance: 500.,
            min_range: 0.5,
            max_range: 30.,
            local_map_radius: None,
            global_map_max_age: 600.,
            global_grid_size: [30., 30.],
            global_grid_resolution: 0.1,
            grid_size: [10., 10.],
            grid_resolution: 0.05,
            max_age: 5.,
            integrate_observation_rays: false,
            mount_translation: [0., 0., 0.8],
            mount_rotation: [0.; 3],
            ground_height: 0.05,
            ceiling_height: 2.5,
            min_voxel_points: 2,
            window_frames: 5,
            min_frames: 3,
            emit_denoise_evidence: false,
            support_interpolation_m: 0.12,
            support_height_tolerance: 0.04,
            initial_support_radius: 0.55,
        }
    }
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Point {
    pub xyz_m: [f64; 3],
    pub offset_ns: u32,
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Imu {
    pub time_ns: u64,
    pub gyro_rad_s: [f64; 3],
    pub acceleration_g: [f64; 3],
}
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Packet {
    pub schema_version: u32,
    pub generation: [u8; 16],
    pub sequence: u64,
    #[serde(default)]
    pub sampled_ns: u64,
    pub begin_ns: u64,
    pub end_ns: u64,
    pub points: Vec<Point>,
    #[serde(default)]
    pub free_rays: Vec<Point>,
    pub imu: Vec<Imu>,
}
impl Packet {
    pub fn validate(&self) -> Result<(), String> {
        if !matches!(self.schema_version, 1 | 2)
            || (self.schema_version == 1 && !self.free_rays.is_empty())
            || self.end_ns <= self.begin_ns
            || self.end_ns - self.begin_ns > 120_000_000
            || self.points.len().saturating_add(self.free_rays.len()) > 20_000
            || self.imu.is_empty()
            || self.imu.len() > 1000
        {
            return Err("invalid packet version, duration or capacity".into());
        }
        for p in self.points.iter().chain(&self.free_rays) {
            if !p.xyz_m.iter().all(|v| v.is_finite())
                || u64::from(p.offset_ns) > self.end_ns - self.begin_ns
            {
                return Err("invalid point coordinate or time".into());
            }
        }
        let mut previous = None;
        for i in &self.imu {
            let earliest = if self.schema_version == 2 {
                self.begin_ns.saturating_sub(500_000_000)
            } else {
                self.begin_ns
            };
            if i.time_ns < earliest
                || i.time_ns > self.end_ns
                || previous.is_some_and(|p| i.time_ns <= p)
                || !i
                    .gyro_rad_s
                    .iter()
                    .chain(i.acceleration_g.iter())
                    .all(|v| v.is_finite())
            {
                return Err("invalid IMU coordinate or time".into());
            }
            previous = Some(i.time_ns);
        }
        if previous != Some(self.end_ns) {
            return Err("IMU must cover scan end".into());
        }
        Ok(())
    }
}
#[derive(Serialize, Debug)]
pub struct Grid {
    pub resolution: f64,
    pub origin: [f64; 2],
    pub width: usize,
    pub height: usize,
    pub data: Vec<i8>,
}
#[derive(Serialize, Debug)]
pub struct DenoiseEvidence {
    pub complete: bool,
    pub map_revision: u64,
    pub points: Vec<[f64; 3]>,
}
fn evidence(snapshot: &terrain_map::MapSnapshot, grid: &Grid) -> DenoiseEvidence {
    let mut points = Vec::new();
    for (key, _) in snapshot.surfaces.observed() {
        for sample in snapshot.surfaces.live_samples(key) {
            let p = sample.endpoint;
            if (0..2).all(|axis| {
                p[axis] >= grid.origin[axis] - 0.3
                    && p[axis]
                        < grid.origin[axis]
                            + [grid.width, grid.height][axis] as f64 * grid.resolution
                            + 0.3
            }) {
                if points.len() == 120_000 {
                    return DenoiseEvidence {
                        complete: false,
                        map_revision: snapshot.revision,
                        points: Vec::new(),
                    };
                }
                points.push(p);
            }
        }
    }
    // HashMap iteration order is not a stable sampling order for the fixed model.
    points.sort_by(|a, b| {
        a[0].total_cmp(&b[0])
            .then(a[1].total_cmp(&b[1]))
            .then(a[2].total_cmp(&b[2]))
    });
    DenoiseEvidence {
        complete: true,
        map_revision: snapshot.revision,
        points,
    }
}
#[derive(Serialize, Debug)]
pub struct ClearingStats {
    pub enabled: bool,
    pub raw_rays: usize,
    pub free_rays: usize,
    pub geometry_points: usize,
    pub cleared_samples: usize,
    pub map_revision: u64,
}
#[derive(Serialize, Debug)]
pub struct MapWindow {
    pub center_xy: [f64; 2],
    pub radius_m: f64,
    pub local_max_age_s: f64,
    pub global_max_age_s: f64,
    pub map_revision: u64,
}
impl From<terrain_map::PlanarGrid> for Grid {
    fn from(g: terrain_map::PlanarGrid) -> Self {
        Self {
            resolution: g.resolution,
            origin: g.origin,
            width: g.width,
            height: g.height,
            data: g.data,
        }
    }
}
#[derive(Serialize, Debug)]
pub struct Output {
    pub schema_version: u32,
    pub generation: [u8; 16],
    pub sequence: u64,
    pub time_ns: u64,
    pub state: String,
    pub resets: u64,
    pub processed_scans: u64,
    pub input_skipped_scans: u64,
    pub imu_bridged_gaps: u64,
    pub matched_points: usize,
    pub map_points: usize,
    pub position_m: Option<[f64; 3]>,
    pub orientation_xyzw: Option<[f64; 4]>,
    pub grid: Option<Grid>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub local_grid: Option<Grid>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub global_grid: Option<Grid>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub map_window: Option<MapWindow>,
    pub current_obstacle_grid: Option<Grid>,
    pub support_grid: Option<Grid>,
    pub pointcloud: Vec<[f64; 3]>,
    pub trajectory: Vec<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub denoise_evidence: Option<DenoiseEvidence>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clearing: Option<ClearingStats>,
}
pub struct Pipeline {
    path: std::collections::VecDeque<[f64; 3]>,
    config: Config,
    lio: PointLio,
    filter: ObservationFilter,
    map: Mapper,
    support: support::Support,
    last: Option<([u8; 16], u64, u64)>,
    origin: u64,
    next_observation: Option<(terrain_map::map_updates::SessionId, u64)>,
    resets: u64,
    processed: u64,
    last_imu_ns: Option<u64>,
    input_skipped_scans: u64,
    imu_bridged_gaps: u64,
}
fn rotation(v: [f64; 3]) -> UnitQuaternion<f64> {
    UnitQuaternion::from_scaled_axis(Vector3::from(v))
}
impl Pipeline {
    pub fn new(config: Config) -> Result<Self, String> {
        if !(0. ..=0.2).contains(&config.support_interpolation_m)
            || !(0.001..=0.1).contains(&config.support_height_tolerance)
            || !(0. ..=1.).contains(&config.initial_support_radius)
        {
            return Err("invalid local support configuration".into());
        }
        if !(1..=100).contains(&config.point_stride)
            || config.min_matches == 0
            || config
                .grid_size
                .iter()
                .any(|v| !v.is_finite() || *v < 1. || *v > 100.)
            || !(0.01..=1.).contains(&config.grid_resolution)
            || (config.grid_size[0] / config.grid_resolution).ceil()
                * (config.grid_size[1] / config.grid_resolution).ceil()
                > 1_000_000.
            || !config
                .lidar_to_imu_rotation
                .iter()
                .chain(config.lidar_to_imu_translation.iter())
                .chain(config.mount_rotation.iter())
                .all(|v| v.is_finite())
        {
            return Err("invalid native pipeline configuration".into());
        }
        if let Some(radius) = config.local_map_radius {
            let global_cells = config
                .global_grid_size
                .map(|v| (v / config.global_grid_resolution).ceil());
            let cells = config
                .grid_size
                .map(|v| (v / config.grid_resolution).ceil());
            if !radius.is_finite()
                || radius <= 0.
                || radius * 2. > config.grid_size[0].min(config.grid_size[1])
                || !config.global_map_max_age.is_finite()
                || config.global_map_max_age < config.max_age
                || !config.global_grid_resolution.is_finite()
                || !(0.01..=1.).contains(&config.global_grid_resolution)
                || config
                    .global_grid_size
                    .iter()
                    .any(|v| !v.is_finite() || *v < radius * 2. || *v > 100.)
                || global_cells[0] * global_cells[1] + 2. * cells[0] * cells[1] > 1_000_000.
            {
                return Err("invalid local/global map configuration".into());
            }
        }
        let lio = PointLio::new(LioConfig {
            lidar_to_imu_translation: Vector3::from(config.lidar_to_imu_translation),
            lidar_to_imu_rotation: rotation(config.lidar_to_imu_rotation),
            min_range: config.min_range,
            max_range: config.max_range,
            gyro_process_variance: config.gyro_process_variance,
            accel_process_variance: config.accel_process_variance,
            ..LioConfig::default()
        })
        .map_err(|e| e.to_string())?;
        let q = rotation(config.mount_rotation);
        let filter = ObservationFilter::new(FilterConfig {
            mount_translation: config.mount_translation,
            mount_rotation: [q.i, q.j, q.k, q.w],
            ground_height: config.ground_height,
            ceiling_height: config.ceiling_height,
            min_voxel_points: config.min_voxel_points,
            window_frames: config.window_frames,
            min_frames: config.min_frames,
            ..FilterConfig::default()
        })
        .map_err(|e| e.to_string())?;
        let map = Mapper::new(MapConfig {
            partition: config
                .local_map_radius
                .map(|local_radius| terrain_map::MapPartition {
                    local_radius,
                    global_max_age: config.global_map_max_age,
                }),
            integrate_observation_rays: config.integrate_observation_rays,
            // Partitioned maps retain rays beyond the old rolling crop.
            max_blocks: if config.local_map_radius.is_some() {
                32_768
            } else {
                8192
            },
            max_update_voxels: if config.local_map_radius.is_some() {
                2_000_000
            } else {
                1_000_000
            },
            max_surface_voxels: 50_000,
            max_surface_samples_per_voxel: 64,
            max_age: config.max_age,
            max_range: config.max_range,
            ..MapConfig::default()
        })
        .map_err(|e| e.to_string())?;
        Ok(Self {
            path: std::collections::VecDeque::new(),
            config,
            lio,
            filter,
            map,
            support: support::Support::default(),
            last: None,
            origin: 0,
            next_observation: None,
            resets: 0,
            processed: 0,
            last_imu_ns: None,
            input_skipped_scans: 0,
            imu_bridged_gaps: 0,
        })
    }
    pub fn reset(&mut self) {
        self.path.clear();
        self.lio.reset();
        self.filter.reset();
        self.support.clear();
        self.next_observation = None;
        self.last = None;
        self.last_imu_ns = None;
        self.resets += 1;
    }
    pub fn process(&mut self, p: Packet) -> Result<Output, String> {
        p.validate()?;
        if let Some((generation, seq, end)) = self.last {
            if generation == p.generation && seq == p.sequence && end == p.end_ns {
                return Err("duplicate scan".into());
            }
            let contiguous = seq.checked_add(1) == Some(p.sequence) && p.begin_ns == end;
            let ordered = p.sequence > seq && p.begin_ns >= end;
            let mut last = self.last_imu_ns.unwrap_or(end);
            let max_gap = (point_lio::Config::default().max_imu_gap * 1e9).round() as u64;
            let covered = p
                .imu
                .iter()
                .filter(|i| i.time_ns > last)
                .map(|i| i.time_ns)
                .collect::<Vec<_>>();
            let complete = covered.iter().all(|time| {
                let valid = *time - last <= max_gap;
                last = *time;
                valid
            }) && last == p.end_ns;
            if generation == p.generation && ordered {
                self.input_skipped_scans += p.sequence - seq - 1;
            }
            if generation != p.generation
                || !ordered
                || (!contiguous && !(p.schema_version == 2 && complete))
            {
                self.reset();
            } else if !contiguous {
                self.imu_bridged_gaps += 1;
            }
        }
        if self.last.is_none() {
            self.origin = p
                .imu
                .first()
                .map_or(p.begin_ns, |i| i.time_ns.min(p.begin_ns));
        }
        self.last = Some((p.generation, p.sequence, p.end_ns));
        let relative = |ns: u64| (ns - self.origin) as f64 * 1e-9;
        for i in p.imu {
            if self.last_imu_ns.is_some_and(|last| i.time_ns <= last) {
                continue;
            }
            let r = self.lio.push_imu(ImuSample {
                time: relative(i.time_ns),
                angular_velocity: Vector3::from(i.gyro_rad_s),
                acceleration: Vector3::from(i.acceleration_g) * 9.81,
            });
            match r {
                Ok(()) | Err(point_lio::Error::NotStationary) => self.last_imu_ns = Some(i.time_ns),
                Err(e) => return Err(e.to_string()),
            }
        }
        let mut out = Output {
            schema_version: 1,
            generation: p.generation,
            sequence: p.sequence,
            time_ns: p.end_ns,
            state: "initializing".into(),
            resets: self.resets,
            processed_scans: self.processed,
            input_skipped_scans: self.input_skipped_scans,
            imu_bridged_gaps: self.imu_bridged_gaps,
            matched_points: 0,
            map_points: 0,
            position_m: None,
            orientation_xyzw: None,
            grid: None,
            current_obstacle_grid: None,
            support_grid: None,
            local_grid: None,
            global_grid: None,
            map_window: None,
            pointcloud: Vec::new(),
            trajectory: Vec::new(),
            denoise_evidence: None,
            clearing: None,
        };
        let Some(state) = self.lio.state() else {
            return Ok(out);
        };
        let start = relative(p.begin_ns).max(state.time);
        let end = relative(p.end_ns);
        if end <= start {
            return Ok(out);
        }
        let original_start = relative(p.begin_ns);
        let mut additional_hits = Vec::new();
        let mut points = Vec::new();
        for (index, p) in p.points.into_iter().enumerate() {
            let time = original_start + f64::from(p.offset_ns) * 1e-9;
            if time < start {
                continue;
            }
            let point = LidarPoint {
                position: Vector3::from(p.xyz_m),
                intensity: 1.,
                offset: time - start,
            };
            if index % self.config.point_stride == 0 {
                points.push(point);
            } else if self.config.integrate_observation_rays || !self.config.accumulate_observations
            {
                additional_hits.push(point);
            }
        }
        let free_rays: Vec<_> = p
            .free_rays
            .into_iter()
            .filter_map(|p| {
                let time = original_start + f64::from(p.offset_ns) * 1e-9;
                (time >= start).then(|| LidarPoint {
                    position: Vector3::from(p.xyz_m),
                    intensity: 0.,
                    offset: time - start,
                })
            })
            .collect();
        let result = self
            .lio
            .process_scan_with_observation_rays(
                &Scan {
                    start_time: start,
                    end_time: end,
                    points,
                },
                &additional_hits,
                &free_rays,
            )
            .map_err(|e| e.to_string())?;
        self.processed += 1;
        out.processed_scans = self.processed;
        out.matched_points = result.matched_points;
        out.map_points = result.map_points;
        out.position_m = Some(result.state.position.into());
        let q = result.state.orientation;
        out.orientation_xyzw = Some([q.i, q.j, q.k, q.w]);
        if result.matched_points < self.config.min_matches {
            out.state = "insufficient_matches".into();
            self.path.clear();
            self.filter.reset();
            self.support.clear();
            self.next_observation = None;
            return Ok(out);
        }
        if !self.config.accumulate_observations {
            // Single acquisition only: never integrate terrain_map or temporal geometry.
            let q = rotation(self.config.mount_rotation);
            let current = ObservationFilter::new(FilterConfig {
                mount_translation: self.config.mount_translation,
                mount_rotation: [q.i, q.j, q.k, q.w],
                ground_height: self.config.ground_height,
                ceiling_height: self.config.ceiling_height,
                min_voxel_points: 1,
                min_frames: 1,
                window_frames: 1,
                ..FilterConfig::default()
            })
            .map_err(|e| e.to_string())?
            .apply(&result.ray_observations)
            .map_err(|e| e.to_string())?;
            let res = self.config.grid_resolution;
            let width = (self.config.grid_size[0] / res).ceil() as usize;
            let height = (self.config.grid_size[1] / res).ceil() as usize;
            let origin = [
                (result.state.position.x - self.config.grid_size[0] * 0.5) / res,
                (result.state.position.y - self.config.grid_size[1] * 0.5) / res,
            ]
            .map(|v| v.floor() * res);
            let mut data = vec![0; width * height];
            let mut points = Vec::new();
            for p in current.voxels.iter().flat_map(|v| v.points.iter()) {
                let x = ((p.endpoint[0] - origin[0]) / res).floor() as isize;
                let y = ((p.endpoint[1] - origin[1]) / res).floor() as isize;
                if x >= 0 && y >= 0 && x < width as isize && y < height as isize {
                    data[y as usize * width + x as usize] = 100;
                    points.push(p.endpoint);
                }
            }
            out.grid = Some(Grid {
                resolution: res,
                origin,
                width,
                height,
                data,
            });
            let g = out.grid.as_ref().unwrap();
            out.current_obstacle_grid = Some(Grid {
                resolution: g.resolution,
                origin: g.origin,
                width: g.width,
                height: g.height,
                data: g.data.clone(),
            });
            // Ground support is also current-frame only in observation mode.
            self.support.clear();
            out.support_grid = Some(
                self.support
                    .update(&result.ray_observations, g, &self.config),
            );
            out.pointcloud = points
                .iter()
                .step_by(points.len().div_ceil(8000).max(1))
                .take(8000)
                .copied()
                .collect();
            if self.config.emit_denoise_evidence {
                out.denoise_evidence = Some(DenoiseEvidence {
                    complete: points.len() <= 120_000,
                    map_revision: self.processed,
                    points,
                });
            }
            self.path.push_back(result.state.position.into());
            if self.path.len() > 3000 {
                self.path.pop_front();
            }
            out.trajectory = self.path.iter().copied().collect();
            out.state = "tracking".into();
            return Ok(out);
        }
        let batch = self
            .filter
            .apply(&result.observations)
            .map_err(|e| e.to_string())?;
        if self.next_observation != Some((batch.session, batch.sequence)) {
            self.map
                .apply_update(&MapUpdate::Reset(ObservationReset {
                    session: batch.session,
                    next_sequence: batch.sequence,
                }))
                .map_err(|e| e.to_string())?;
        }
        self.map
            .apply_observations_with_free_rays(
                batch.clone(),
                &result.ray_observations,
                &result.free_rays,
            )
            .map_err(|e| e.to_string())?;
        self.next_observation = Some((
            batch.session,
            batch
                .sequence
                .checked_add(1)
                .ok_or("observation sequence exhausted")?,
        ));
        let snapshot = self.map.snapshot();
        out.clearing = Some(ClearingStats {
            enabled: self.config.integrate_observation_rays,
            raw_rays: result.ray_observations.point_count(),
            free_rays: result.free_rays.len(),
            geometry_points: batch.point_count(),
            cleared_samples: snapshot.surfaces.cleared_samples,
            map_revision: snapshot.revision,
        });
        let grid = snapshot
            .planar_grid(
                [result.state.position.x, result.state.position.y],
                self.config.grid_size,
                self.config.grid_resolution,
            )
            .map_err(|e| e.to_string())?;
        out.grid = Some(grid.into());
        // Collision observations are current returns, independent of map persistence.
        let q = rotation(self.config.mount_rotation);
        let current = ObservationFilter::new(FilterConfig {
            mount_translation: self.config.mount_translation,
            mount_rotation: [q.i, q.j, q.k, q.w],
            ground_height: self.config.ground_height,
            ceiling_height: self.config.ceiling_height,
            min_voxel_points: 1,
            min_frames: 1,
            window_frames: 1,
            ..FilterConfig::default()
        })
        .map_err(|e| e.to_string())?
        .apply(&result.ray_observations)
        .map_err(|e| e.to_string())?;
        let template = out.grid.as_ref().unwrap();
        let mut data = vec![0; template.data.len()];
        for p in current.voxels.iter().flat_map(|v| v.points.iter()) {
            let x = ((p.endpoint[0] - template.origin[0]) / template.resolution).floor() as isize;
            let y = ((p.endpoint[1] - template.origin[1]) / template.resolution).floor() as isize;
            if x >= 0 && y >= 0 && x < template.width as isize && y < template.height as isize {
                data[y as usize * template.width + x as usize] = 100;
            }
        }
        out.current_obstacle_grid = Some(Grid {
            resolution: template.resolution,
            origin: template.origin,
            width: template.width,
            height: template.height,
            data,
        });

        if let Some(radius) = self.config.local_map_radius {
            let center = [result.state.position.x, result.state.position.y];
            out.local_grid = Some(
                snapshot
                    .planar_layer_grid(
                        center,
                        self.config.grid_size,
                        self.config.grid_resolution,
                        terrain_map::MapLayer::Local,
                    )
                    .map_err(|e| e.to_string())?
                    .into(),
            );
            out.global_grid = Some(
                snapshot
                    .planar_layer_grid(
                        center,
                        self.config.global_grid_size,
                        self.config.global_grid_resolution,
                        terrain_map::MapLayer::Global,
                    )
                    .map_err(|e| e.to_string())?
                    .into(),
            );
            out.map_window = Some(MapWindow {
                center_xy: center,
                radius_m: radius,
                local_max_age_s: self.config.max_age,
                global_max_age_s: self.config.global_map_max_age,
                map_revision: snapshot.revision,
            });
        }
        out.support_grid = Some(self.support.update(
            &result.observations,
            out.grid.as_ref().unwrap(),
            &self.config,
        ));
        if self.config.emit_denoise_evidence {
            out.denoise_evidence = Some(evidence(&snapshot, out.grid.as_ref().unwrap()));
        }
        let count = snapshot.surfaces.observed().count();
        let stride = count.div_ceil(8000).max(1);
        out.pointcloud = snapshot
            .surfaces
            .observed()
            .step_by(stride)
            .take(8000)
            .filter_map(|(key, _)| {
                let mut center = [0.; 3];
                let mut n = 0;
                for sample in snapshot.surfaces.live_samples(key) {
                    for (v, coordinate) in center.iter_mut().zip(sample.endpoint) {
                        *v += coordinate;
                    }
                    n += 1;
                }
                if n == 0 {
                    return None;
                }
                center.iter_mut().for_each(|v| *v /= n as f64);
                Some(center)
            })
            .collect();
        let position: [f64; 3] = result.state.position.into();
        if self.path.back().is_none_or(|last| {
            last.iter()
                .zip(position)
                .map(|(a, b)| (a - b).powi(2))
                .sum::<f64>()
                >= 0.0001
        }) {
            self.path.push_back(position);
            if self.path.len() > 3000 {
                self.path.pop_front();
            }
        }
        out.trajectory = self.path.iter().copied().collect();
        out.state = "tracking".into();
        Ok(out)
    }
}
