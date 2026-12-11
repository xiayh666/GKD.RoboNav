//! Local ground-support evidence for planning, independent of obstacle denoising.
use crate::{rotation, Config, Grid};
use point_lio::{UnitQuaternion, Vector3};
use std::collections::BTreeMap;
use terrain_map::map_updates::ObservationBatch;

#[derive(Default)]
pub struct Support {
    cells: BTreeMap<(i64, i64), f64>,
    seeded: bool,
}

impl Support {
    pub fn clear(&mut self) {
        self.cells.clear();
        self.seeded = false;
    }
    pub fn update(&mut self, batch: &ObservationBatch, grid: &Grid, config: &Config) -> Grid {
        let res = grid.resolution;
        self.cells
            .retain(|_, time| batch.end_time - *time <= config.max_age);
        let q = batch.pose.orientation;
        let vector = Vector3::new(q[0], q[1], q[2]);
        let norm = vector.norm();
        let pose = UnitQuaternion::from_scaled_axis(if norm > 1e-12 {
            vector * (2. * norm.atan2(q[3]) / norm)
        } else {
            Vector3::zeros()
        });
        let robot = pose * rotation(config.mount_rotation).inverse();
        let origin =
            Vector3::from(batch.pose.position) - robot * Vector3::from(config.mount_translation);
        let inverse = robot.inverse();
        // Interpolation remains explicitly bounded around actual ground returns.
        let span = (config.support_interpolation_m / res).ceil() as i64;
        for voxel in batch.voxels.iter() {
            for sample in voxel.points.iter() {
                let point = Vector3::from(sample.endpoint);
                let height = (inverse * (point - origin)).z;
                if height.abs() > config.support_height_tolerance {
                    continue;
                }
                let key = (
                    (point.x / res).floor() as i64,
                    (point.y / res).floor() as i64,
                );
                for dy in -span..=span {
                    for dx in -span..=span {
                        if ((dx * dx + dy * dy) as f64).sqrt() * res
                            <= config.support_interpolation_m
                        {
                            self.cells.insert((key.0 + dx, key.1 + dy), batch.end_time);
                        }
                    }
                }
            }
        }
        // Explicit startup assumption: the operator placed a supported robot.
        // Refresh only already-known cells thereafter, never carve new free space by motion.
        let center = (
            (origin.x / res).floor() as i64,
            (origin.y / res).floor() as i64,
        );
        let radius = (config.initial_support_radius / res).ceil() as i64;
        for dy in -radius..=radius {
            for dx in -radius..=radius {
                if ((dx * dx + dy * dy) as f64).sqrt() * res <= config.initial_support_radius {
                    let key = (center.0 + dx, center.1 + dy);
                    if !self.seeded || self.cells.contains_key(&key) {
                        self.cells.insert(key, batch.end_time);
                    }
                }
            }
        }
        self.seeded = true;
        // Bound memory without silently labelling unrepresented space as traversable.
        self.cells.retain(|(x, y), _| {
            (*x - center.0).abs() as f64 * res < config.grid_size[0]
                && (*y - center.1).abs() as f64 * res < config.grid_size[1]
        });
        let first = grid.origin.map(|v| (v / res).round() as i64);
        let mut data = vec![-1; grid.width * grid.height];
        for &(x, y) in self.cells.keys() {
            let (x, y) = (x - first[0], y - first[1]);
            if x >= 0 && y >= 0 && x < grid.width as i64 && y < grid.height as i64 {
                data[y as usize * grid.width + x as usize] = 0;
            }
        }
        Grid {
            resolution: res,
            origin: grid.origin,
            width: grid.width,
            height: grid.height,
            data,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use terrain_map::map_updates::{Observation, ObservationReset, Pose, SessionId};

    // 地面观测可提供支撑，高台不能因表面平整就被标为可走。
    #[test]
    fn observed_ground_only_and_reset_withdraws_support() {
        let config = Config {
            mount_translation: [0.; 3],
            initial_support_radius: 0.,
            support_interpolation_m: 0.,
            ..Config::default()
        };
        let grid = Grid {
            resolution: 0.1,
            origin: [-1.; 2],
            width: 20,
            height: 20,
            data: vec![0; 400],
        };
        let batch = ObservationBatch::from_points(
            ObservationReset {
                session: SessionId {
                    source: 1,
                    epoch: 1,
                },
                next_sequence: 1,
            },
            0.,
            0.1,
            Pose {
                position: [0.; 3],
                orientation: [0., 0., 0., 1.],
            },
            0.1,
            [
                Observation {
                    time: 0.1,
                    origin: [0.; 3],
                    endpoint: [0.25, 0.25, 0.],
                },
                Observation {
                    time: 0.1,
                    origin: [0.; 3],
                    endpoint: [0.65, 0.25, 0.3],
                },
            ],
        )
        .unwrap();
        let mut support = Support::default();
        let result = support.update(&batch, &grid, &config);
        assert_eq!(result.data[12 * 20 + 12], 0);
        assert_eq!(result.data[12 * 20 + 16], -1);
        support.clear();
        assert!(support.cells.is_empty());
        assert!(!support.seeded);
    }
}
