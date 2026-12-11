//! Sparse local voxel mapping with bounded asynchronous admission and frame-local
//! CPU parallelism, multi-layer geometry, and conservative terrain assessment.
//!
//! Inputs are motion-compensated returns and acquisition-time ray origins in one
//! gravity-aligned metric frame. Unknown space is never treated as observed free.

mod analysis;
mod geometry;
mod grid;
mod mapper;
mod runtime;
mod surface;
mod types;
mod voxel;

pub use analysis::{
    Assessment, BlockReason, RobotConfig, TerrainSnapshot, Traversability, UnknownReason,
};
pub use geometry::{AnalysisConfig, ColumnKey, SurfaceLayer, TerrainColumn};
pub use mapper::{MapSnapshot, Mapper};
pub use runtime::{MapHandle, Receipt, RejectedFrame, RejectedUpdate, TerrainRuntime};
pub use types::{Annotation, AnnotationKind, Config, Error, Frame, MapPartition, Point3, Ray};
pub use voxel::{Occupancy, Voxel, VoxelKey, VoxelSnapshot};

pub use map_updates;
pub use surface::{StreamStatus, SurfaceSnapshot, SurfaceVoxel};

/// Geometry keys retain the producer resolution; occupancy keys are separate.
pub use map_updates::VoxelKey as SurfaceVoxelKey;

pub use grid::{MapLayer, PlanarGrid};
