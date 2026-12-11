use crate::geometry::{geometry, AnalysisConfig, ColumnKey, SurfaceLayer, TerrainColumn};
use crate::{AnnotationKind, Error, MapSnapshot, Occupancy, PlanarGrid, Point3, VoxelKey};
use map_updates::SessionId;
use std::{collections::BTreeMap, sync::Arc};

/// All capabilities are caller-configured, in metres/radians. No assumed chassis.
#[derive(Clone, Debug)]
pub struct RobotConfig {
    pub length: f64,
    pub width: f64,
    pub height: f64,
    pub imu_height: f64,
    pub safety_margin: f64,
    pub max_step: f64,
    pub max_slope: f64,
    pub max_roughness: f64,
    /// Maximum discrepancy when associating neighbouring support layers.
    pub layer_tolerance: f64,
}

impl RobotConfig {
    pub fn validate(&self, config: &AnalysisConfig) -> Result<(), Error> {
        if [self.length, self.width, self.height, self.layer_tolerance]
            .into_iter()
            .any(|v| !v.is_finite() || v <= 0.)
            || [
                self.imu_height,
                self.safety_margin,
                self.max_step,
                self.max_slope,
                self.max_roughness,
            ]
            .into_iter()
            .any(|v| !v.is_finite() || v < 0.)
            || self.max_slope >= std::f64::consts::FRAC_PI_2
            || self.radius() / config.cell_size > 64.
            || config.ground_band >= self.height + self.safety_margin
        {
            return Err(Error::InvalidConfig);
        }
        Ok(())
    }
    /// Conservative envelope covering the rectangular chassis at every yaw.
    pub fn radius(&self) -> f64 {
        self.length.hypot(self.width) * 0.5 + self.safety_margin
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum BlockReason {
    Slope,
    Roughness,
    Step,
    LowClearance,
    BodyObstacle,
    ManualForbidden,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum UnknownReason {
    NoSupport,
    MissingFootprintSupport,
    UnobservedBodyVolume,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Traversability {
    Unknown,
    Blocked,
    Traversable,
}

#[derive(Clone, Debug)]
pub struct Assessment {
    pub status: Traversability,
    pub reasons: Vec<BlockReason>,
    pub unknown: Vec<UnknownReason>,
    pub support_height: Option<f64>,
    /// None means no overhead return was observed, not infinite clearance.
    pub observed_clearance: Option<f64>,
    pub max_step: Option<f64>,
    /// Oldest/newest observed body-collision evidence, in sensor seconds.
    /// Retained for downstream ageing; this is not a tracked-object lifetime.
    pub collision_time_range: Option<[f64; 2]>,
}

/// Immutable, revision-bound derived view. Does not turn unobserved space free.
pub struct TerrainSnapshot {
    pub source_revision: u64,
    pub session: Option<SessionId>,
    pub time: Option<f64>,
    pub columns: BTreeMap<ColumnKey, TerrainColumn>,
    pub config: AnalysisConfig,
    pub robot: RobotConfig,
    source: Arc<MapSnapshot>,
}

impl TerrainSnapshot {
    /// Source observations remain available for adapters and temporal processing.
    pub fn source_map(&self) -> &MapSnapshot {
        &self.source
    }
    /// Old immutable views remain readable. Consumers must check this before
    /// presenting a result as belonging to their current map/session.
    pub fn is_current(&self, map: &MapSnapshot) -> bool {
        self.source_revision == map.revision
            && self.session == map.surfaces.session
            && map.surfaces.status == crate::StreamStatus::Ready
    }
    pub(crate) fn build(
        source: Arc<MapSnapshot>,
        config: AnalysisConfig,
        robot: RobotConfig,
        pool: &rayon::ThreadPool,
    ) -> Result<Arc<Self>, Error> {
        config.validate()?;
        robot.validate(&config)?;
        let columns = geometry(&source, &config, pool)?;
        let result = Self {
            source_revision: source.revision,
            session: source.surfaces.session,
            time: source.surfaces.time,
            columns,
            config,
            robot,
            source,
        };
        Ok(Arc::new(result))
    }

    /// Top-down occupancy of the live observations, for a 2D consumer such as a costmap.
    ///
    /// A cell is 100 if any live sample (younger than `max_age`) falls in it, otherwise 0.
    /// No height test, floor fit, footprint or inflation is applied here: callers choose
    /// what to observe by filtering points upstream, and inflate downstream. Space that
    /// was never observed is 0, not unknown. The grid is aligned to a world lattice of
    /// `resolution`, so cells do not shift as `center` moves.
    pub fn planar_grid(
        &self,
        center: [f64; 2],
        size: [f64; 2],
        resolution: f64,
    ) -> Result<PlanarGrid, Error> {
        self.source.planar_grid(center, size, resolution)
    }

    /// Evaluate the floor under the current IMU using its configured mount height.
    pub fn assess_at_pose(&self) -> Result<Assessment, Error> {
        let pose = self.source.surfaces.pose.ok_or(Error::InvalidFrame)?;
        self.assess([
            pose.position[0],
            pose.position[1],
            pose.position[2] - self.robot.imu_height,
        ])
    }

    /// Query a *support height*, not an IMU height. All-yaw conservative footprint.
    pub fn assess(&self, floor: Point3) -> Result<Assessment, Error> {
        let center_key = ColumnKey::from_xy(floor[0], floor[1], self.config.cell_size)?;
        if !floor[2].is_finite() {
            return Err(Error::InvalidFrame);
        }
        let mut result = Assessment {
            status: Traversability::Unknown,
            reasons: Vec::new(),
            unknown: Vec::new(),
            support_height: None,
            observed_clearance: None,
            max_step: None,
            collision_time_range: None,
        };
        let radius = self.robot.radius();
        // A wall may occupy the center column. Use neighbouring ground to avoid
        // treating a known body collision as merely an unfitted ground patch.
        let reference = self.support(center_key, floor[2]).or_else(|| {
            (-1_i64..=1)
                .flat_map(|dx| (-1_i64..=1).map(move |dy| (dx, dy)))
                .filter_map(|(dx, dy)| {
                    Some((center_key.0.checked_add(dx)?, center_key.1.checked_add(dy)?))
                })
                .filter_map(|(x, y)| {
                    self.support(ColumnKey(x, y), floor[2])
                        .map(|(_, layer)| layer)
                })
                .min_by(|a, b| {
                    let distance = |l: &SurfaceLayer| {
                        (l.centroid[0] - floor[0]).hypot(l.centroid[1] - floor[1])
                    };
                    distance(a).total_cmp(&distance(b))
                })
                .map(|layer| (0, layer))
        });
        let z = reference
            .and_then(|(_, l)| l.height_at([floor[0], floor[1]]))
            .unwrap_or(floor[2]);
        // Explicit prohibitions do not require an observed floor.
        for a in self
            .source
            .annotations
            .iter()
            .filter(|a| a.kind == AnnotationKind::Forbidden)
        {
            let dx = (a.min[0] - floor[0]).max(0.).max(floor[0] - a.max[0]);
            let dy = (a.min[1] - floor[1]).max(0.).max(floor[1] - a.max[1]);
            if dx.hypot(dy) <= radius
                && a.max[2] >= z
                && a.min[2] <= z + self.robot.height + self.robot.safety_margin
            {
                result.reasons.push(BlockReason::ManualForbidden);
            }
        }
        let Some((_, reference)) = reference else {
            result.unknown.push(UnknownReason::NoSupport);
            return Ok(finish(result));
        };
        result.support_height = Some(z);
        let size = self.config.cell_size;
        let lo = ColumnKey::from_xy(floor[0] - radius, floor[1] - radius, size)?;
        let hi = ColumnKey::from_xy(floor[0] + radius, floor[1] + radius, size)?;
        // checked arithmetic protects extreme externally supplied query coordinates.
        if hi.0.checked_sub(lo.0).is_none_or(|v| v > 130)
            || hi.1.checked_sub(lo.1).is_none_or(|v| v > 130)
        {
            return Err(Error::Capacity);
        }
        let mut max_step: f64 = 0.;
        for x in lo.0..=hi.0 {
            for y in lo.1..=hi.1 {
                let key = ColumnKey(x, y);
                let xy = key.center(size);
                let dx = ((xy[0] - floor[0]).abs() - size * 0.5).max(0.);
                let dy = ((xy[1] - floor[1]).abs() - size * 0.5).max(0.);
                if dx.hypot(dy) > radius {
                    continue;
                }
                let expected = reference.height_at(xy).unwrap_or(z);
                let local_support = self.support(key, expected);
                if let Some((_, layer)) = local_support {
                    let height = layer.height_at(xy).unwrap_or(layer.centroid[2]);
                    max_step = max_step.max((height - expected).abs());
                    if layer.slope.unwrap() > self.robot.max_slope {
                        result.reasons.push(BlockReason::Slope);
                    }
                    if layer.roughness.unwrap() > self.robot.max_roughness {
                        result.reasons.push(BlockReason::Roughness);
                    }
                    // Compare adjacent support heights at their shared boundary: a ramp is not a step.
                    for (ox, oy) in [(1_i64, 0_i64), (0, 1)] {
                        if let (Some(nx), Some(ny)) = (x.checked_add(ox), y.checked_add(oy)) {
                            let neighbor = ColumnKey(nx, ny);
                            let boundary = [
                                xy[0] + ox as f64 * size * 0.5,
                                xy[1] + oy as f64 * size * 0.5,
                            ];
                            if let Some((_, other)) = self.support(neighbor, height) {
                                if let (Some(a), Some(b)) =
                                    (layer.height_at(boundary), other.height_at(boundary))
                                {
                                    max_step = max_step.max((a - b).abs());
                                }
                            }
                        }
                    }
                } else {
                    result.unknown.push(UnknownReason::MissingFootprintSupport);
                }
                if let Some(column) = self.columns.get(&key) {
                    for sample in &column.points {
                        let p = sample.endpoint;
                        let ground = local_support
                            .map(|(_, layer)| layer)
                            .unwrap_or(reference)
                            .height_at([p[0], p[1]])
                            .unwrap_or(z);
                        let h = p[2] - ground;
                        if h > self.config.ground_band {
                            result.observed_clearance =
                                Some(result.observed_clearance.map_or(h, |old| old.min(h)));
                            if h <= self.robot.height + self.robot.safety_margin {
                                result.reasons.push(BlockReason::BodyObstacle);
                                let range = result
                                    .collision_time_range
                                    .get_or_insert([sample.time, sample.time]);
                                range[0] = range[0].min(sample.time);
                                range[1] = range[1].max(sample.time);
                            }
                        }
                    }
                }
            }
        }
        result.max_step = Some(max_step);
        if max_step > self.robot.max_step {
            result.reasons.push(BlockReason::Step);
        }
        if result
            .observed_clearance
            .is_some_and(|h| h <= self.robot.height + self.robot.safety_margin)
        {
            result.reasons.push(BlockReason::LowClearance);
        }
        // Only the independently integrated ray map can establish free volume.
        if !self.free_body([floor[0], floor[1], z], radius, reference)? {
            result.unknown.push(UnknownReason::UnobservedBodyVolume);
        }
        Ok(finish(result))
    }

    fn support(&self, key: ColumnKey, z: f64) -> Option<(usize, &SurfaceLayer)> {
        let xy = key.center(self.config.cell_size);
        self.columns
            .get(&key)?
            .layers
            .iter()
            .enumerate()
            .filter(|(_, l)| l.supports(&self.config))
            .filter_map(|(i, l)| l.height_at(xy).map(|h| ((h - z).abs(), i, l)))
            .filter(|(delta, _, _)| *delta <= self.robot.layer_tolerance)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, i, l)| (i, l))
    }

    fn free_body(&self, floor: Point3, radius: f64, support: &SurfaceLayer) -> Result<bool, Error> {
        let size = self.source.map.resolution();
        let mut min_floor = floor[2];
        let mut max_floor = floor[2];
        for dx in [-radius, radius] {
            for dy in [-radius, radius] {
                let z = support
                    .height_at([floor[0] + dx, floor[1] + dy])
                    .unwrap_or(floor[2]);
                min_floor = min_floor.min(z);
                max_floor = max_floor.max(z);
            }
        }
        let low = self
            .source
            .map
            .key([
                floor[0] - radius,
                floor[1] - radius,
                min_floor + self.config.ground_band,
            ])
            .ok_or(Error::InvalidFrame)?;
        let high = self
            .source
            .map
            .key([
                floor[0] + radius,
                floor[1] + radius,
                max_floor + self.robot.height + self.robot.safety_margin,
            ])
            .ok_or(Error::InvalidFrame)?;
        let count = (high.0 as i128 - low.0 as i128 + 1)
            * (high.1 as i128 - low.1 as i128 + 1)
            * (high.2 as i128 - low.2 as i128 + 1);
        if !(1..=1_000_000).contains(&count) {
            return Err(Error::Capacity);
        }
        let mut checked = 0_usize;
        for x in low.0..=high.0 {
            for y in low.1..=high.1 {
                let dx = (((x as f64 + 0.5) * size - floor[0]).abs() - size * 0.5).max(0.);
                let dy = (((y as f64 + 0.5) * size - floor[1]).abs() - size * 0.5).max(0.);
                if dx.hypot(dy) > radius {
                    continue;
                }
                // Cover plane variation within a cell, including the uphill roof.
                let xy = [(x as f64 + 0.5) * size, (y as f64 + 0.5) * size];
                let key = ColumnKey::from_xy(xy[0], xy[1], self.config.cell_size)?;
                let local = self
                    .support(key, support.height_at(xy).unwrap_or(floor[2]))
                    .map(|(_, layer)| layer)
                    .unwrap_or(support);
                let heights = [-0.5, 0.5].into_iter().flat_map(|dx| {
                    [-0.5, 0.5].into_iter().map(move |dy| {
                        local
                            .height_at([xy[0] + dx * size, xy[1] + dy * size])
                            .unwrap_or(floor[2])
                    })
                });
                let (min, max) = heights.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), z| {
                    (lo.min(z), hi.max(z))
                });
                let bottom = self
                    .source
                    .map
                    .key([xy[0], xy[1], min + self.config.ground_band])
                    .ok_or(Error::InvalidFrame)?
                    .2;
                let top = self
                    .source
                    .map
                    .key([
                        xy[0],
                        xy[1],
                        max + self.robot.height + self.robot.safety_margin,
                    ])
                    .ok_or(Error::InvalidFrame)?
                    .2;
                for z in bottom..=top {
                    checked += 1;
                    if checked > 1_000_000 {
                        return Err(Error::Capacity);
                    }
                    if self.source.map.occupancy_at(VoxelKey(x, y, z)) != Occupancy::Free {
                        return Ok(false);
                    }
                }
            }
        }
        Ok(true)
    }
}

fn finish(mut result: Assessment) -> Assessment {
    result.reasons.sort();
    result.reasons.dedup();
    result.unknown.sort();
    result.unknown.dedup();
    result.status = if !result.reasons.is_empty() {
        Traversability::Blocked
    } else if !result.unknown.is_empty() {
        Traversability::Unknown
    } else {
        Traversability::Traversable
    };
    result
}
