//! Synthetic low-clearance demo. Dimensions below are illustrative, not chassis defaults.
use std::sync::Arc;
use terrain_map::map_updates::{
    MapUpdate, Observation, ObservationBatch, ObservationReset, Pose, SessionId,
};
use terrain_map::{AnalysisConfig, Config, RobotConfig, TerrainRuntime};

#[tokio::main(flavor = "current_thread")]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let runtime = TerrainRuntime::start(Config::default())?;
    let handle = runtime.handle();
    let reset = ObservationReset {
        session: SessionId {
            source: 1,
            epoch: 0,
        },
        next_sequence: 1,
    };
    handle
        .submit_update(MapUpdate::Reset(reset))
        .await
        .map_err(|e| e.error)?
        .wait()
        .await?;
    let mut observations = Vec::new();
    for ix in -12..=12 {
        for iy in -4..=4 {
            for dx in [-0.09, -0.03, 0.03, 0.09] {
                for dy in [-0.09, -0.03, 0.03, 0.09] {
                    for z in [0., 2.] {
                        observations.push(Observation {
                            time: 1.,
                            origin: [0.125, 0.125, 1.],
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
    for ix in -12..=12 {
        for dx in [-0.09, -0.03, 0.03, 0.09] {
            for y in [-0.875, 0.875] {
                for iz in 1..40 {
                    observations.push(Observation {
                        time: 1.,
                        origin: [0.125, 0.125, 1.],
                        endpoint: [(ix as f64 + 0.5) * 0.25 + dx, y, iz as f64 * 0.05],
                    });
                }
            }
        }
    }
    let batch = ObservationBatch::from_points(
        reset,
        0.9,
        1.,
        Pose {
            position: [0.125, 0.125, 1.],
            orientation: [0., 0., 0., 1.],
        },
        0.3,
        observations,
    )?;
    handle
        .submit_update(MapUpdate::Observations(Arc::new(batch)))
        .await
        .map_err(|e| e.error)?
        .wait()
        .await?;
    let robot = RobotConfig {
        length: 0.4,
        width: 0.4,
        height: 2.3,
        imu_height: 1.,
        safety_margin: 0.02,
        max_step: 0.1,
        max_slope: 0.3,
        max_roughness: 0.01,
        layer_tolerance: 0.4,
    };
    let terrain = handle.analyze(AnalysisConfig::default(), robot).await?;
    println!(
        "revision={}, columns={}",
        terrain.source_revision,
        terrain.columns.len()
    );
    println!("assessment={:?}", terrain.assess_at_pose()?);
    runtime.shutdown().await?;
    Ok(())
}
