//! Outlier rejection between an estimator and a map consumer.
//!
//! Input and output are `ObservationBatch`, so the layer sits in front of any consumer
//! of the protocol without either side knowing about it. Stage 0 cuts by height, then two
//! stages work per voxel of the batch:
//!
//! 0. Height: a point whose height above the robot's ground is below `ground_height` or
//!    above `ceiling_height` is dropped. Height is measured along the robot's own up axis
//!    from the estimator pose and the LiDAR mounting (`mount_translation`,
//!    `mount_rotation`), so a tilted LiDAR is handled.
//! 1. Density: a voxel with fewer than `min_voxel_points` returns in one batch is dropped.
//!    A spurious return in free space is almost always alone in its voxel.
//! 2. Persistence: a voxel is forwarded only after it passed stage 1 in at least
//!    `min_frames` of the last `window_frames` batches. A real surface is seen again
//!    scan after scan; a random return is not.
//!
//! Sequence numbers, session and times are passed through unchanged, so the consumer
//! sees an ordinary (possibly empty) batch and never a sequence gap.
use map_updates::{InvalidUpdate, ObservationBatch, ObservedVoxel, SessionId, VoxelKey};
use std::{
    collections::{HashMap, VecDeque},
    error, fmt,
    sync::Arc,
};

#[derive(Clone, Debug)]
pub struct Config {
    /// Returns a voxel needs inside one batch to count as seen.
    pub min_voxel_points: usize,
    /// Number of most recent batches that are remembered.
    pub window_frames: usize,
    /// Batches within the window in which a voxel must have been seen.
    pub min_frames: usize,
    /// Upper bound on remembered voxels. Exceeding it is an error, not silent growth.
    pub max_tracked_voxels: usize,
    /// LiDAR (with its IMU) position in the robot frame, metres. The robot frame has its
    /// origin on the ground under the robot, x forward, z up.
    pub mount_translation: [f64; 3],
    /// LiDAR orientation in the robot frame, unit quaternion xyzw.
    pub mount_rotation: [f64; 4],
    /// Points lower than this above the robot's ground are dropped, metres.
    pub ground_height: f64,
    /// Points higher than this above the robot's ground are dropped, metres.
    pub ceiling_height: f64,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            min_voxel_points: 2,
            window_frames: 5,
            min_frames: 3,
            max_tracked_voxels: 200_000,
            mount_translation: [0.; 3],
            mount_rotation: [0., 0., 0., 1.],
            ground_height: f64::NEG_INFINITY,
            ceiling_height: f64::INFINITY,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    InvalidConfig,
    InvalidBatch,
    Capacity,
}
impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?}")
    }
}
impl error::Error for Error {}
impl From<InvalidUpdate> for Error {
    fn from(_: InvalidUpdate) -> Self {
        Error::InvalidBatch
    }
}

impl Config {
    pub fn validate(&self) -> Result<(), Error> {
        if self.min_voxel_points == 0
            || self.window_frames == 0
            || self.window_frames > 64
            || self.min_frames == 0
            || self.min_frames > self.window_frames
            || self.max_tracked_voxels == 0
            || self.mount_translation.iter().any(|v| !v.is_finite())
            || self.mount_rotation.iter().any(|v| !v.is_finite())
            || (norm(self.mount_rotation) - 1.0).abs() > 1e-3
            || self.ground_height.is_nan()
            || self.ceiling_height.is_nan()
            || self.ground_height >= self.ceiling_height
        {
            return Err(Error::InvalidConfig);
        }
        Ok(())
    }
}

fn norm(q: [f64; 4]) -> f64 {
    q.iter().map(|v| v * v).sum::<f64>().sqrt()
}
fn conj(q: [f64; 4]) -> [f64; 4] {
    [-q[0], -q[1], -q[2], q[3]]
}
/// Hamilton product, xyzw.
fn mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
        a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
        a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
        a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
    ]
}
fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let r = mul(mul(q, [v[0], v[1], v[2], 0.]), conj(q));
    [r[0], r[1], r[2]]
}

/// Counters of the most recent `apply`, for diagnostics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stats {
    pub input_points: usize,
    pub output_points: usize,
    pub input_voxels: usize,
    pub output_voxels: usize,
    pub tracked_voxels: usize,
    /// Points dropped by the ground / ceiling thresholds.
    pub height_removed_points: usize,
}

pub struct ObservationFilter {
    config: Config,
    session: Option<SessionId>,
    resolution: Option<f64>,
    /// Bit i of the value: the voxel passed the density stage i batches ago (bit 0 = latest).
    history: HashMap<VoxelKey, u64>,
    /// Voxels seen in the last `window_frames` batches, to expire history entries.
    recent: VecDeque<Vec<VoxelKey>>,
    stats: Stats,
}

impl ObservationFilter {
    pub fn new(config: Config) -> Result<Self, Error> {
        config.validate()?;
        Ok(Self {
            config,
            session: None,
            resolution: None,
            history: HashMap::new(),
            recent: VecDeque::new(),
            stats: Stats::default(),
        })
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    /// Forget everything. Call when the estimator resets.
    pub fn reset(&mut self) {
        self.session = None;
        self.resolution = None;
        self.history.clear();
        self.recent.clear();
    }

    /// Stage 0. Returns the voxels with out-of-range points removed (empty voxels are
    /// dropped) and the number of removed points.
    fn cut_by_height(&self, batch: &ObservationBatch) -> (Vec<ObservedVoxel>, usize) {
        let c = &self.config;
        if c.ground_height == f64::NEG_INFINITY && c.ceiling_height == f64::INFINITY {
            return (batch.voxels.to_vec(), 0);
        }
        // Pose is the LiDAR/IMU pose in the odom frame. The robot frame follows from it:
        // T_odom_robot = T_odom_lidar * T_robot_lidar^-1.
        let mount = [
            c.mount_rotation[0],
            c.mount_rotation[1],
            c.mount_rotation[2],
            c.mount_rotation[3],
        ];
        let n = norm(mount);
        let mount = mount.map(|v| v / n);
        let pose_q = batch.pose.orientation;
        let pn = norm(pose_q);
        let pose_q = pose_q.map(|v| v / pn);
        let robot_q = mul(pose_q, conj(mount));
        let shift = rotate(robot_q, c.mount_translation);
        let origin: [f64; 3] = std::array::from_fn(|i| batch.pose.position[i] - shift[i]);
        let inverse = conj(robot_q);
        let height = |p: [f64; 3]| rotate(inverse, std::array::from_fn(|i| p[i] - origin[i]))[2];
        let mut removed = 0;
        let mut out = Vec::with_capacity(batch.voxels.len());
        for voxel in batch.voxels.iter() {
            let kept: Vec<_> = voxel
                .points
                .iter()
                .filter(|o| {
                    let h = height(o.endpoint);
                    h >= c.ground_height && h <= c.ceiling_height
                })
                .copied()
                .collect();
            removed += voxel.points.len() - kept.len();
            if kept.len() == voxel.points.len() {
                out.push(voxel.clone());
            } else if !kept.is_empty() {
                out.push(ObservedVoxel {
                    key: voxel.key,
                    points: kept.into(),
                });
            }
        }
        (out, removed)
    }

    /// Filter one batch. The result has the same session, sequence, times, pose and
    /// resolution; only voxels (and the points inside them) are removed.
    pub fn apply(&mut self, batch: &Arc<ObservationBatch>) -> Result<Arc<ObservationBatch>, Error> {
        batch.validate()?;
        // A new session or a resolution change invalidates what was learned so far.
        if self.session != Some(batch.session) || self.resolution != Some(batch.resolution) {
            self.reset();
            self.session = Some(batch.session);
            self.resolution = Some(batch.resolution);
        }
        let window_mask = if self.config.window_frames == 64 {
            u64::MAX
        } else {
            (1u64 << self.config.window_frames) - 1
        };

        // Age every remembered voxel by one batch, then drop those that left the window.
        for bits in self.history.values_mut() {
            *bits = (*bits << 1) & window_mask;
        }
        self.history.retain(|_, bits| *bits != 0);

        let (voxels, height_removed) = self.cut_by_height(batch);
        let dense: Vec<&ObservedVoxel> = voxels
            .iter()
            .filter(|v| v.points.len() >= self.config.min_voxel_points)
            .collect();
        for voxel in &dense {
            if !self.history.contains_key(&voxel.key)
                && self.history.len() >= self.config.max_tracked_voxels
            {
                return Err(Error::Capacity);
            }
            *self.history.entry(voxel.key).or_insert(0) |= 1;
        }

        let kept: Vec<ObservedVoxel> = dense
            .into_iter()
            .filter(|v| {
                self.history
                    .get(&v.key)
                    .is_some_and(|bits| bits.count_ones() as usize >= self.config.min_frames)
            })
            .cloned()
            .collect();

        self.stats = Stats {
            input_points: batch.point_count(),
            output_points: kept.iter().map(|v| v.points.len()).sum(),
            input_voxels: batch.voxels.len(),
            output_voxels: kept.len(),
            tracked_voxels: self.history.len(),
            height_removed_points: height_removed,
        };
        let out = ObservationBatch {
            session: batch.session,
            sequence: batch.sequence,
            start_time: batch.start_time,
            end_time: batch.end_time,
            pose: batch.pose,
            resolution: batch.resolution,
            voxels: kept.into(),
        };
        out.validate()?;
        Ok(Arc::new(out))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use map_updates::{Observation, ObservationReset, Pose};

    const RES: f64 = 0.3;

    fn batch(session: SessionId, sequence: u64, points: &[[f64; 3]]) -> Arc<ObservationBatch> {
        let t = sequence as f64 * 0.1;
        Arc::new(
            ObservationBatch::from_points(
                ObservationReset {
                    session,
                    next_sequence: sequence,
                },
                t,
                t + 0.1,
                Pose {
                    position: [0.; 3],
                    orientation: [0., 0., 0., 1.],
                },
                RES,
                points.iter().map(|p| Observation {
                    time: t + 0.05,
                    origin: [0.; 3],
                    endpoint: *p,
                }),
            )
            .unwrap(),
        )
    }

    fn session() -> SessionId {
        SessionId {
            source: 1,
            epoch: 1,
        }
    }

    // Two returns inside one 0.3 m voxel.
    fn wall() -> Vec<[f64; 3]> {
        vec![[1.0, 0.0, 0.5], [1.05, 0.02, 0.52]]
    }

    fn height_config(ground: f64, ceiling: f64) -> Config {
        Config {
            min_voxel_points: 1,
            window_frames: 1,
            min_frames: 1,
            mount_translation: [0., 0., 0.65],
            ground_height: ground,
            ceiling_height: ceiling,
            ..Config::default()
        }
    }

    fn batch_at(pose: Pose, points: &[[f64; 3]]) -> Arc<ObservationBatch> {
        Arc::new(
            ObservationBatch::from_points(
                ObservationReset {
                    session: session(),
                    next_sequence: 1,
                },
                0.,
                0.1,
                pose,
                RES,
                points.iter().map(|p| Observation {
                    time: 0.05,
                    origin: [0.; 3],
                    endpoint: *p,
                }),
            )
            .unwrap(),
        )
    }

    fn endpoints(b: &ObservationBatch) -> Vec<f64> {
        let mut z: Vec<f64> = b
            .voxels
            .iter()
            .flat_map(|v| v.points.iter().map(|o| o.endpoint[2]))
            .collect();
        z.sort_by(f64::total_cmp);
        z
    }

    #[test]
    fn ground_and_ceiling_are_cut() {
        // LiDAR 0.65 m above the ground, level robot, odom z = 0 at the LiDAR... pose z gives it.
        let mut f = ObservationFilter::new(height_config(0.10, 1.5)).unwrap();
        let pose = Pose {
            position: [0., 0., 0.65],
            orientation: [0., 0., 0., 1.],
        };
        let b = batch_at(
            pose,
            &[
                [1., 0., 0.02],
                [1., 1., 0.05],
                [2., 0., 0.4],
                [2., 1., 1.2],
                [3., 0., 1.8],
            ],
        );
        let out = f.apply(&b).unwrap();
        assert_eq!(endpoints(&out), vec![0.4, 1.2]);
        assert_eq!(f.stats().height_removed_points, 3);
    }

    #[test]
    fn thresholds_off_by_default() {
        let mut f = ObservationFilter::new(Config {
            min_voxel_points: 1,
            window_frames: 1,
            min_frames: 1,
            ..Config::default()
        })
        .unwrap();
        let pose = Pose {
            position: [0., 0., 0.65],
            orientation: [0., 0., 0., 1.],
        };
        let b = batch_at(pose, &[[1., 0., -5.], [1., 1., 50.]]);
        assert_eq!(endpoints(&f.apply(&b).unwrap()).len(), 2);
        assert_eq!(f.stats().height_removed_points, 0);
    }

    #[test]
    fn tilted_lidar_mount_is_compensated() {
        // The robot stands level; the LiDAR is pitched 30 deg about y and offset 0.1 m forward.
        // The estimator reports the LiDAR pose, so pose orientation equals the mount.
        let half = 15f64.to_radians();
        let q = [0., half.sin(), 0., half.cos()];
        let mut c = height_config(0.10, 1.5);
        c.mount_translation = [0.1, 0., 0.65];
        c.mount_rotation = q;
        let mut f = ObservationFilter::new(c).unwrap();
        let pose = Pose {
            position: [0.1, 0., 0.65],
            orientation: q,
        };
        let b = batch_at(pose, &[[2., 0., 0.05], [2., 1., 0.4], [3., 0., 1.8]]);
        assert_eq!(endpoints(&f.apply(&b).unwrap()), vec![0.4]);
    }

    #[test]
    fn ignoring_the_mount_would_give_other_heights() {
        // Same scene, but the mount is declared level although the estimator reports a
        // 30 deg pitched LiDAR: the robot frame is then tilted, so the result differs.
        let half = 15f64.to_radians();
        let q = [0., half.sin(), 0., half.cos()];
        let mut c = height_config(0.10, 1.5);
        c.mount_translation = [0.1, 0., 0.65];
        let mut f = ObservationFilter::new(c).unwrap();
        let pose = Pose {
            position: [0.1, 0., 0.65],
            orientation: q,
        };
        let b = batch_at(pose, &[[2., 0., 0.05], [2., 1., 0.4], [3., 0., 1.8]]);
        assert_ne!(endpoints(&f.apply(&b).unwrap()), vec![0.4]);
    }

    #[test]
    fn invalid_height_config_is_rejected() {
        assert!(ObservationFilter::new(height_config(1.0, 0.5)).is_err());
        assert!(ObservationFilter::new(height_config(f64::NAN, 1.0)).is_err());
        let mut c = height_config(0.1, 1.0);
        c.mount_rotation = [0., 0., 0., 2.];
        assert!(ObservationFilter::new(c).is_err());
    }

    #[test]
    fn single_return_is_dropped_by_density() {
        let mut f = ObservationFilter::new(Config {
            min_frames: 1,
            window_frames: 1,
            ..Config::default()
        })
        .unwrap();
        let out = f.apply(&batch(session(), 1, &[[1.0, 0.0, 0.5]])).unwrap();
        assert!(out.voxels.is_empty());
        assert_eq!(f.stats().input_voxels, 1);
        assert_eq!(f.stats().output_voxels, 0);
    }

    #[test]
    fn persistent_voxel_passes_after_min_frames() {
        let mut f = ObservationFilter::new(Config::default()).unwrap();
        let sizes: Vec<_> = (1..=4)
            .map(|n| f.apply(&batch(session(), n, &wall())).unwrap().voxels.len())
            .collect();
        assert_eq!(sizes, [0, 0, 1, 1]);
    }

    #[test]
    fn transient_voxel_never_passes() {
        let mut f = ObservationFilter::new(Config::default()).unwrap();
        // The same voxel is dense only in every fifth batch; the window never holds 3.
        for n in 1..=20 {
            let points = if n % 5 == 0 {
                wall()
            } else {
                vec![[-3.0, 2.0, 0.1]]
            };
            assert!(f
                .apply(&batch(session(), n, &points))
                .unwrap()
                .voxels
                .is_empty());
        }
    }

    #[test]
    fn window_forgets_old_sightings() {
        let mut f = ObservationFilter::new(Config {
            window_frames: 3,
            min_frames: 3,
            ..Config::default()
        })
        .unwrap();
        for n in 1..=2 {
            f.apply(&batch(session(), n, &wall())).unwrap();
        }
        // A gap of three batches pushes the first two sightings out of the window.
        for n in 3..=5 {
            f.apply(&batch(session(), n, &[[5.0, 5.0, 0.0]])).unwrap();
        }
        assert!(f
            .apply(&batch(session(), 6, &wall()))
            .unwrap()
            .voxels
            .is_empty());
    }

    #[test]
    fn metadata_is_passed_through() {
        let mut f = ObservationFilter::new(Config {
            min_frames: 1,
            window_frames: 1,
            ..Config::default()
        })
        .unwrap();
        let input = batch(session(), 7, &wall());
        let out = f.apply(&input).unwrap();
        assert_eq!(out.sequence, 7);
        assert_eq!(out.session, input.session);
        assert_eq!(out.end_time, input.end_time);
        assert_eq!(out.voxels.len(), 1);
        assert_eq!(out.point_count(), 2);
        out.validate().unwrap();
    }

    #[test]
    fn new_session_clears_history() {
        let mut f = ObservationFilter::new(Config::default()).unwrap();
        for n in 1..=3 {
            f.apply(&batch(session(), n, &wall())).unwrap();
        }
        let next = SessionId {
            source: 1,
            epoch: 2,
        };
        assert!(f.apply(&batch(next, 1, &wall())).unwrap().voxels.is_empty());
    }

    #[test]
    fn explicit_reset_clears_history() {
        let mut f = ObservationFilter::new(Config::default()).unwrap();
        for n in 1..=3 {
            f.apply(&batch(session(), n, &wall())).unwrap();
        }
        f.reset();
        assert!(f
            .apply(&batch(session(), 4, &wall()))
            .unwrap()
            .voxels
            .is_empty());
    }

    #[test]
    fn tracked_voxels_are_bounded() {
        let mut f = ObservationFilter::new(Config {
            max_tracked_voxels: 2,
            ..Config::default()
        })
        .unwrap();
        let points: Vec<[f64; 3]> = (0..3)
            .flat_map(|i| {
                let x = i as f64 * 3.0;
                [[x, 0.0, 0.0], [x + 0.01, 0.0, 0.0]]
            })
            .collect();
        assert_eq!(
            f.apply(&batch(session(), 1, &points)).unwrap_err(),
            Error::Capacity
        );
    }

    #[test]
    fn expired_entries_free_capacity() {
        let mut f = ObservationFilter::new(Config {
            max_tracked_voxels: 2,
            window_frames: 2,
            min_frames: 1,
            ..Config::default()
        })
        .unwrap();
        let dense = |x: f64| vec![[x, 0.0, 0.0], [x + 0.01, 0.0, 0.0]];
        let mut n = 0;
        for x in [0.0, 3.0, 6.0, 9.0, 12.0] {
            n += 1;
            f.apply(&batch(session(), n, &dense(x))).unwrap();
        }
        assert!(f.stats().tracked_voxels <= 2);
    }

    #[test]
    fn invalid_config_is_rejected() {
        for bad in [
            Config {
                min_voxel_points: 0,
                ..Config::default()
            },
            Config {
                min_frames: 4,
                window_frames: 3,
                ..Config::default()
            },
            Config {
                window_frames: 65,
                ..Config::default()
            },
            Config {
                max_tracked_voxels: 0,
                ..Config::default()
            },
        ] {
            assert!(ObservationFilter::new(bad).is_err());
        }
    }
}
