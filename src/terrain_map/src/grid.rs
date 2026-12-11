//! Observation raster independent of the discarded terrain classification display.
use crate::{Error, MapSnapshot};

/// Top-down occupancy raster, row-major with x varying fastest (nav_msgs/OccupancyGrid layout).
#[derive(Clone, Debug, PartialEq)]
pub struct PlanarGrid {
    pub resolution: f64,
    /// World xy of the lower-left corner of cell (0, 0); a multiple of `resolution`.
    pub origin: [f64; 2],
    pub width: usize,
    pub height: usize,
    /// 100 occupied, 0 otherwise.
    pub data: Vec<i8>,
}

impl PlanarGrid {
    /// Withdraw a previously published raster without changing its geometry.
    /// -1 is ROS OccupancyGrid unknown, never an all-free replacement.
    pub fn withdraw(&mut self) {
        self.data.fill(-1);
    }
}

/// A partition of one canonical map, never an independent obstacle copy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapLayer {
    Combined,
    Local,
    Global,
}

impl MapSnapshot {
    /// Project live observation endpoints; 100 means a hit, 0 means no hit.
    /// This raster does not claim unobserved space is safe to traverse.
    pub fn planar_grid(
        &self,
        center: [f64; 2],
        size: [f64; 2],
        resolution: f64,
    ) -> Result<PlanarGrid, Error> {
        self.planar_layer_grid(center, size, resolution, MapLayer::Combined)
    }

    /// Outside the selected layer's ownership is unknown (-1), not free.
    pub fn planar_layer_grid(
        &self,
        center: [f64; 2],
        size: [f64; 2],
        resolution: f64,
        layer: MapLayer,
    ) -> Result<PlanarGrid, Error> {
        if !resolution.is_finite()
            || resolution <= 0.
            || size.iter().any(|v| !v.is_finite() || *v <= 0.)
        {
            return Err(Error::InvalidConfig);
        }
        if center.iter().any(|v| !v.is_finite() || v.abs() > 1e9) {
            return Err(Error::InvalidFrame);
        }
        let cells = size.map(|v| (v / resolution).ceil());
        if cells.iter().any(|n| *n > 4096.) || cells[0] * cells[1] > 4_000_000. {
            return Err(Error::Capacity);
        }
        let (width, height) = (cells[0] as usize, cells[1] as usize);
        let first = [
            ((center[0] - size[0] * 0.5) / resolution).floor(),
            ((center[1] - size[1] * 0.5) / resolution).floor(),
        ];
        let partition = self.surfaces.partition();
        if layer != MapLayer::Combined && partition.is_none() {
            return Err(Error::InvalidConfig);
        }
        let robot = self.surfaces.pose.map_or([0.; 3], |p| p.position);
        let belongs = |point| match (layer, partition) {
            (MapLayer::Local, Some(w)) => w.is_local(point, robot),
            (MapLayer::Global, Some(w)) => !w.is_local(point, robot),
            _ => true,
        };
        let mut data: Vec<_> = (0..width * height)
            .map(|i| {
                let point = [
                    (first[0] + (i % width) as f64 + 0.5) * resolution,
                    (first[1] + (i / width) as f64 + 0.5) * resolution,
                    0.,
                ];
                if belongs(point) {
                    0_i8
                } else {
                    -1_i8
                }
            })
            .collect();
        let surfaces = &self.surfaces;
        for (key, _) in surfaces.observed() {
            for sample in surfaces.live_samples(key) {
                let x = (sample.endpoint[0] / resolution).floor() - first[0];
                let y = (sample.endpoint[1] / resolution).floor() - first[1];
                if x >= 0. && y >= 0. && x < width as f64 && y < height as f64 {
                    let value = &mut data[y as usize * width + x as usize];
                    if *value != -1 {
                        *value = 100;
                    }
                }
            }
        }
        Ok(PlanarGrid {
            resolution,
            origin: [first[0] * resolution, first[1] * resolution],
            width,
            height,
            data,
        })
    }
}
