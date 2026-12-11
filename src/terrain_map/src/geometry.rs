use crate::{Error, MapSnapshot, StreamStatus};
use map_updates::Observation;
use nalgebra::{Matrix3, SymmetricEigen, Vector3};
use rayon::prelude::*;
use std::collections::BTreeMap;

/// Geometry controls, independent of robot dimensions/capabilities. Metres/radians.
#[derive(Clone, Debug)]
pub struct AnalysisConfig {
    pub cell_size: f64,
    pub layer_gap: f64,
    pub min_points: usize,
    pub min_planar_spread: f64,
    pub max_support_slope: f64,
    pub ground_band: f64,
    pub max_columns: usize,
    pub max_samples: usize,
    pub max_samples_per_column: usize,
}

impl Default for AnalysisConfig {
    fn default() -> Self {
        Self {
            cell_size: 0.25,
            layer_gap: 0.12,
            min_points: 6,
            min_planar_spread: 0.01,
            max_support_slope: 60_f64.to_radians(),
            ground_band: 0.08,
            max_columns: 100_000,
            max_samples: 2_000_000,
            max_samples_per_column: 4096,
        }
    }
}

impl AnalysisConfig {
    pub fn validate(&self) -> Result<(), Error> {
        if [
            self.cell_size,
            self.layer_gap,
            self.min_planar_spread,
            self.max_support_slope,
            self.ground_band,
        ]
        .into_iter()
        .any(|v| !v.is_finite() || v <= 0.)
            || self.min_points < 3
            || self.max_columns == 0
            || self.max_samples == 0
            || self.max_samples_per_column < self.min_points
            || self.max_support_slope >= std::f64::consts::FRAC_PI_2
        {
            return Err(Error::InvalidConfig);
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct ColumnKey(pub i64, pub i64);

impl ColumnKey {
    pub fn from_xy(x: f64, y: f64, size: f64) -> Result<Self, Error> {
        if !size.is_finite() || size <= 0. {
            return Err(Error::InvalidFrame);
        }
        let q = [(x / size).floor(), (y / size).floor()];
        if q.iter()
            .any(|v| !v.is_finite() || *v < i64::MIN as f64 || *v >= 9223372036854775808.)
        {
            return Err(Error::InvalidFrame);
        }
        Ok(Self(q[0] as i64, q[1] as i64))
    }
    pub fn center(self, size: f64) -> [f64; 2] {
        [(self.0 as f64 + 0.5) * size, (self.1 as f64 + 0.5) * size]
    }
}

/// A fitted observed surface, not automatically a ground or traversable floor.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceLayer {
    pub centroid: [f64; 3],
    /// Upward normal; absent for line/point/volume-degenerate samples.
    pub normal: Option<[f64; 3]>,
    pub slope: Option<f64>,
    /// RMS orthogonal plane residual in metres.
    pub roughness: Option<f64>,
    pub samples: usize,
    /// Sensor times of contributing live observations, never analysis wall time.
    pub first_observed: f64,
    pub last_observed: f64,
    pub min_z: f64,
    pub max_z: f64,
}

impl SurfaceLayer {
    pub fn height_at(&self, xy: [f64; 2]) -> Option<f64> {
        let n = self.normal?;
        if n[2].abs() < 1e-6 {
            return None;
        }
        Some(
            self.centroid[2]
                - (n[0] * (xy[0] - self.centroid[0]) + n[1] * (xy[1] - self.centroid[1])) / n[2],
        )
    }
    pub(crate) fn supports(&self, config: &AnalysisConfig) -> bool {
        self.slope.is_some_and(|s| s <= config.max_support_slope)
    }
}

#[derive(Clone, Debug)]
pub struct TerrainColumn {
    pub layers: Vec<SurfaceLayer>,
    pub(crate) points: Vec<Observation>,
}

pub(crate) fn geometry(
    snapshot: &MapSnapshot,
    config: &AnalysisConfig,
    pool: &rayon::ThreadPool,
) -> Result<BTreeMap<ColumnKey, TerrainColumn>, Error> {
    config.validate()?;
    match snapshot.surfaces.status {
        StreamStatus::Ready => (),
        StreamStatus::AwaitingReset => return Err(Error::AwaitingReset),
        StreamStatus::NeedsReset { .. } => return Err(Error::NeedsReset),
    }
    let mut groups = BTreeMap::<ColumnKey, Vec<Observation>>::new();
    let mut sample_count = 0;
    for (key, _) in snapshot.surfaces.observed() {
        for sample in snapshot.surfaces.live_samples(key) {
            sample_count += 1;
            if sample_count > config.max_samples {
                return Err(Error::Capacity);
            }
            let p = sample.endpoint;
            let key = ColumnKey::from_xy(p[0], p[1], config.cell_size)?;
            let points = groups.entry(key).or_default();
            if points.len() >= config.max_samples_per_column {
                return Err(Error::Capacity);
            }
            points.push(*sample);
            if groups.len() > config.max_columns {
                return Err(Error::Capacity);
            }
        }
    }
    let groups: Vec<_> = groups.into_iter().collect();
    let columns: Vec<_> = pool.install(|| {
        groups
            .into_par_iter()
            .map(|(key, mut points)| {
                // Full ordering makes fitting independent of hash iteration/thread schedule.
                points.sort_by(|a, b| {
                    a.endpoint[2]
                        .total_cmp(&b.endpoint[2])
                        .then(a.endpoint[0].total_cmp(&b.endpoint[0]))
                        .then(a.endpoint[1].total_cmp(&b.endpoint[1]))
                        .then(a.time.total_cmp(&b.time))
                });
                let mut layers = Vec::new();
                let mut start = 0;
                for end in 1..=points.len() {
                    if end == points.len()
                        || points[end].endpoint[2] - points[end - 1].endpoint[2] > config.layer_gap
                    {
                        layers.push(fit(&points[start..end], config));
                        start = end;
                    }
                }
                (key, TerrainColumn { layers, points })
            })
            .collect()
    });
    Ok(columns.into_iter().collect())
}

fn fit(points: &[Observation], config: &AnalysisConfig) -> SurfaceLayer {
    let centroid = points
        .iter()
        .fold(Vector3::zeros(), |sum, p| sum + Vector3::from(p.endpoint))
        / points.len() as f64;
    let mut result = SurfaceLayer {
        centroid: centroid.into(),
        normal: None,
        slope: None,
        roughness: None,
        samples: points.len(),
        min_z: points[0].endpoint[2],
        max_z: points[points.len() - 1].endpoint[2],
        first_observed: points.iter().map(|p| p.time).fold(f64::INFINITY, f64::min),
        last_observed: points
            .iter()
            .map(|p| p.time)
            .fold(f64::NEG_INFINITY, f64::max),
    };
    if points.len() < config.min_points {
        return result;
    }
    let covariance = points.iter().fold(Matrix3::zeros(), |sum, p| {
        let d = Vector3::from(p.endpoint) - centroid;
        sum + d * d.transpose()
    }) / points.len() as f64;
    let eig = SymmetricEigen::new(covariance);
    let mut order = [0, 1, 2];
    order.sort_by(|a, b| eig.eigenvalues[*a].total_cmp(&eig.eigenvalues[*b]));
    let [low, mid, _] = order;
    let variance = eig.eigenvalues[low].max(0.);
    if eig.eigenvalues[mid] < config.min_planar_spread.powi(2)
        || variance > eig.eigenvalues[mid] * 0.5
    {
        return result;
    }
    let mut normal = eig.eigenvectors.column(low).into_owned();
    if normal[2] < 0. {
        normal = -normal;
    }
    result.slope = Some(normal[2].clamp(0., 1.).acos());
    result.normal = Some(normal.into());
    result.roughness = Some(variance.sqrt());
    result
}
