//! RViz output of the terrain service: voxel PointCloud2 and MarkerArray.
use crate::{
    params::{self, Result},
    stamp,
    terrain::{DisplayConfig, Service},
};
use rclrs::{log_info, IntoPrimitiveOptions, Node, Publisher};
use ros_env::{builtin_interfaces, geometry_msgs, nav_msgs, sensor_msgs, std_msgs, visualization_msgs};
use std::{fmt::Write, sync::Mutex};
use visualization_msgs::msg::{Marker, MarkerArray};

const ADD: i32 = 0;
const DELETE_ALL: i32 = 3;
const LINE_STRIP: i32 = 4;
const TEXT_VIEW_FACING: i32 = 9;
const FLOAT32: u8 = 7;
const RADIANS: f64 = std::f64::consts::PI / 180.;

struct Last {
    header: crate::terrain::Header,
    center: [f64; 3],
    grid: Option<terrain_map::PlanarGrid>,
}

pub struct TerrainDisplay {
    service: Service,
    config: DisplayConfig,
    frame: String,
    examples: bool,
    cloud: Publisher<sensor_msgs::msg::PointCloud2>,
    occupancy: Publisher<sensor_msgs::msg::PointCloud2>,
    grid: Publisher<nav_msgs::msg::OccupancyGrid>,
    markers: Publisher<MarkerArray>,
    last: Mutex<Last>,
    clock: rclrs::Clock,
}

impl TerrainDisplay {
    pub fn new(node: &Node, frame: &str) -> Result<Self> {
        let number = |key: &str, default| params::number(node, &format!("terrain.{key}"), default);
        let count = |key: &str, default| -> Result<u64> {
            let n = params::integer(node, &format!("terrain.{key}"), default)?;
            u64::try_from(n)
                .ok()
                .filter(|n| *n >= 1)
                .ok_or_else(|| format!("terrain.{key} must be positive").into())
        };
        let extent = params::numbers(node, "terrain.half_extent", &[8., 8., 4.])?;
        let half_extent: [f64; 3] = extent
            .try_into()
            .map_err(|_| "terrain.half_extent requires 3 values")?;
        let config = DisplayConfig {
            resolution: number("resolution", 0.15)?,
            half_extent,
            max_age: number("max_age", 5.)?,
            max_range: number("max_range", 20.)?,
            cell_size: number("cell_size", 0.25)?,
            layer_gap: number("layer_gap", 0.12)?,
            ground_band: number("ground_band", 0.08)?,
            max_support_slope: number("max_support_slope_deg", 60.)? * RADIANS,
            min_planar_spread: number("min_planar_spread", 0.01)?,
            robot_length: number("robot.length", 0.6)?,
            robot_width: number("robot.width", 0.6)?,
            robot_height: number("robot.height", 1.0)?,
            imu_height: number("robot.imu_height", 0.8)?,
            safety_margin: number("robot.safety_margin", 0.05)?,
            max_step: number("robot.max_step", 0.08)?,
            max_slope: number("robot.max_slope_deg", 20.)? * RADIANS,
            max_roughness: number("robot.max_roughness", 0.03)?,
            layer_tolerance: number("robot.layer_tolerance", 0.35)?,
            display_radius: number("display_radius", 5.)?,
            analysis_period: number("analysis_period", 1.)?,
            max_input_age: number("max_input_age", 2.)?,
            cpu_threads: count("cpu_threads", 2)?,
            input_capacity: count("input_capacity", 4)?,
            max_surface_voxels: count("max_surface_voxels", 50000)?,
            max_surface_samples: count("max_surface_samples_per_voxel", 64)?,
            max_analysis_samples: count("max_analysis_samples", 1_000_000)?,
            max_samples_per_column: count("max_samples_per_column", 4096)?,
            min_points: count("min_points", 6)?,
            max_display_voxels: count("max_display_voxels", 40000)?,
            max_occupancy_voxels: count("max_occupancy_voxels", 60000)?,
            grid_size: params::numbers(node, "terrain.grid.size", &[10., 10.])?
                .try_into()
                .map_err(|_| "terrain.grid.size requires 2 values")?,
            grid_resolution: number("grid.resolution", 0.05)?,
            integrate_rays: u32::from(params::flag(node, "terrain.integrate_rays", true)?),
            reserved: 0,
        };
        let examples = params::flag(node, "terrain.robot_parameters_are_examples", true)?;
        let service = Service::new(config).map_err(|e| {
            format!("Invalid terrain configuration or runtime initialization failed: {e}")
        })?;
        let cloud = node.create_publisher::<sensor_msgs::msg::PointCloud2>("terrain_map/voxels".keep_last(1))?;
        let occupancy = node.create_publisher::<sensor_msgs::msg::PointCloud2>("terrain_map/occupancy".keep_last(1))?;
        let grid = node.create_publisher::<nav_msgs::msg::OccupancyGrid>("terrain_map/grid".keep_last(1))?;
        let markers = node.create_publisher::<MarkerArray>("terrain_map/markers".keep_last(1))?;
        log_info!(
            node.logger(),
            "Terrain RViz enabled: robot {:.2}x{:.2}x{:.2}m, IMU {:.2}m{}",
            config.robot_length,
            config.robot_width,
            config.robot_height,
            config.imu_height,
            if examples { " (EXAMPLE parameters; edit terrain_map.yaml)" } else { "" }
        );
        let mut last = Last {
            header: Default::default(),
            center: [0.; 3],
            grid: None,
        };
        last.header.status = 1;
        Ok(Self {
            service,
            config,
            frame: frame.to_string(),
            examples,
            cloud,
            occupancy,
            grid,
            markers,
            last: Mutex::new(last),
            clock: node.get_clock(),
        })
    }

    pub fn submit(
        &self,
        batch: std::sync::Arc<terrain_map::map_updates::ObservationBatch>,
        stamp_ns: i64,
    ) -> i32 {
        self.service.submit(batch, stamp_ns)
    }

    pub fn reset(&self) {
        let mut last = self.last.lock().unwrap();
        self.service.reset();
        last.center = [0.; 3];
        self.clear(&mut last, "Terrain reset; waiting for valid odometry");
    }

    pub fn stats(&self) -> crate::terrain::Header {
        self.last.lock().unwrap().header
    }

    fn marker(&self, name: &str, kind: i32, at: &builtin_interfaces::msg::Time) -> Marker {
        let mut m = Marker::default();
        m.header.frame_id = self.frame.clone();
        m.header.stamp = at.clone();
        m.ns = name.to_string();
        m.id = 0;
        m.type_ = kind;
        m.action = ADD;
        m.pose.orientation.w = 1.;
        let life = (self.config.analysis_period * 3.).max(2.);
        m.lifetime = builtin_interfaces::msg::Duration {
            sec: life.floor() as i32,
            nanosec: ((life - life.floor()) * 1e9) as u32,
        };
        m
    }

    fn parameters(&self) -> String {
        let c = &self.config;
        format!(
            "{}robot={:.2}x{:.2}x{:.2}m IMU={:.2}m\nVoxel colors: observations, NOT costs",
            if self.examples { "EXAMPLE " } else { "" },
            c.robot_length,
            c.robot_width,
            c.robot_height,
            c.imu_height
        )
    }

    fn text(&self, last: &Last, value: &str, at: &builtin_interfaces::msg::Time) -> Marker {
        let mut m = self.marker("terrain_status", TEXT_VIEW_FACING, at);
        m.pose.position.x = last.center[0];
        m.pose.position.y = last.center[1];
        m.pose.position.z = last.center[2] + 1.4;
        m.scale.z = 0.10;
        m.color = std_msgs::msg::ColorRGBA { r: 1., g: 1., b: 1., a: 1. };
        m.text = format!("{value}\n{}", self.parameters());
        m
    }

    fn pointcloud(&self, at: builtin_interfaces::msg::Time, voxels: &[crate::terrain::Voxel]) -> sensor_msgs::msg::PointCloud2 {
        let mut msg = sensor_msgs::msg::PointCloud2::default();
        msg.header.frame_id = self.frame.clone();
        msg.header.stamp = at;
        let field = |name: &str, offset: u32| sensor_msgs::msg::PointField {
            name: name.to_string(),
            offset,
            datatype: FLOAT32,
            count: 1,
        };
        msg.fields = vec![field("x", 0), field("y", 4), field("z", 8), field("rgb", 12)];
        msg.height = 1;
        msg.width = voxels.len() as u32;
        msg.point_step = 16;
        msg.row_step = 16 * voxels.len() as u32;
        msg.is_dense = true;
        msg.data.reserve(16 * voxels.len());
        for v in voxels {
            for p in v.position {
                msg.data.extend_from_slice(&(p as f32).to_le_bytes());
            }
            // Packed rgb as little-endian 0x00RRGGBB.
            msg.data.extend_from_slice(&(v.rgb & 0x00ff_ffff).to_le_bytes());
        }
        msg
    }

    fn occupancy_grid(&self, at: builtin_interfaces::msg::Time, g: &terrain_map::PlanarGrid) -> nav_msgs::msg::OccupancyGrid {
        let mut msg = nav_msgs::msg::OccupancyGrid::default();
        msg.header.frame_id = self.frame.clone();
        msg.header.stamp = at.clone();
        msg.info.map_load_time = at;
        msg.info.resolution = g.resolution as f32;
        msg.info.width = g.width as u32;
        msg.info.height = g.height as u32;
        msg.info.origin.position.x = g.origin[0];
        msg.info.origin.position.y = g.origin[1];
        msg.info.origin.orientation.w = 1.;
        msg.data = g.data.clone();
        msg
    }

    fn clear(&self, last: &mut Last, reason: &str) {
        let at = stamp(self.clock.now().nsec);
        let _ = self.cloud.publish(self.pointcloud(at.clone(), &[]));
        let _ = self.occupancy.publish(self.pointcloud(at.clone(), &[]));
        // Revoke the last raster at the same origin/extent. An empty grid can leave
        // consumers displaying or planning against the last successful map.
        if let Some(grid) = &mut last.grid {
            grid.withdraw();
            let _ = self.grid.publish(self.occupancy_grid(at.clone(), grid));
        }
        let mut deletion = self.marker("", 0, &at);
        deletion.action = DELETE_ALL;
        let out = MarkerArray {
            markers: vec![deletion, self.text(last, reason, &at)],
        };
        let _ = self.markers.publish(out);
    }

    pub fn poll(&self) {
        let mut last = self.last.lock().unwrap();
        let (h, frame) = self.service.read();
        last.header = h;
        let frame = match (h.status, frame) {
            (0, Some(frame)) => frame,
            _ => {
                let reason = match h.status {
                    1 => "Waiting for terrain / valid odometry",
                    2 => "Terrain resynchronizing after dropped/rejected observations",
                    3 => "Terrain input stale; previous display withdrawn",
                    _ => "Terrain analysis error; check configuration/capacity",
                };
                self.clear(&mut last, reason);
                return;
            }
        };
        let at = stamp(h.stamp_ns);
        last.center = h.center;
        let _ = self.cloud.publish(self.pointcloud(at.clone(), &frame.voxels));
        let _ = self.occupancy.publish(self.pointcloud(at.clone(), &frame.occupancy));
        let _ = self.grid.publish(self.occupancy_grid(at.clone(), &frame.grid));
        last.grid = Some(frame.grid.clone());
        let c = &self.config;
        let point = |x, y, z| geometry_msgs::msg::Point { x, y, z };
        let mut footprint = self.marker("terrain_footprint", LINE_STRIP, &at);
        footprint.scale.x = 0.025;
        footprint.color = std_msgs::msg::ColorRGBA { r: 0.4, g: 0.7, b: 1., a: 1. };
        let radius = c.robot_length.hypot(c.robot_width) * 0.5 + c.safety_margin;
        for i in 0..=64 {
            let angle = i as f64 * std::f64::consts::TAU / 64.;
            footprint.points.push(point(
                h.center[0] + radius * angle.cos(),
                h.center[1] + radius * angle.sin(),
                h.center[2] + 0.06,
            ));
        }
        let mut summary = String::new();
        let _ = write!(
            summary,
            "Terrain rev={} epoch={}\nvoxels={}\ncompute={:.1}ms dropped={} clipped={}",
            h.revision, h.epoch, h.voxel_count, h.compute_ms, h.dropped_updates, h.clipped_voxels
        );
        let text = self.text(&last, &summary, &at);
        let _ = self.markers.publish(MarkerArray {
            markers: vec![footprint, text],
        });
    }
}
