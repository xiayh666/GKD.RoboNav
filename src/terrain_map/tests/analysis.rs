use std::{ops::RangeInclusive, sync::Arc};
use terrain_map::map_updates::{
    MapUpdate, Observation, ObservationBatch, ObservationReset, Pose, SessionId,
};
use terrain_map::{
    AnalysisConfig, Annotation, AnnotationKind, BlockReason, ColumnKey, Config, Error, Mapper,
    RobotConfig, TerrainRuntime, TerrainSnapshot, Traversability, UnknownReason,
};

fn robot() -> RobotConfig {
    RobotConfig {
        length: 0.4,
        width: 0.4,
        height: 0.6,
        imu_height: 1.,
        safety_margin: 0.02,
        max_step: 0.1,
        max_slope: 0.3,
        max_roughness: 0.01,
        layer_tolerance: 0.4,
    }
}
fn reset() -> ObservationReset {
    ObservationReset {
        session: SessionId {
            source: 8,
            epoch: 0,
        },
        next_sequence: 1,
    }
}
fn batch(points: Vec<[f64; 3]>, sequence: u64, time: f64) -> MapUpdate {
    MapUpdate::Observations(Arc::new(
        ObservationBatch::from_points(
            ObservationReset {
                next_sequence: sequence,
                ..reset()
            },
            time - 0.1,
            time,
            Pose {
                position: [0.125, 0.125, 1.],
                orientation: [0., 0., 0., 1.],
            },
            0.3,
            points.into_iter().map(|endpoint| Observation {
                time,
                origin: [0.125, 0.125, 1.],
                endpoint,
            }),
        )
        .unwrap(),
    ))
}
fn plane(
    x: RangeInclusive<i32>,
    y: RangeInclusive<i32>,
    height: impl Fn(f64, f64) -> f64,
) -> Vec<[f64; 3]> {
    let mut out = Vec::new();
    for ix in x {
        for iy in y.clone() {
            for dx in [-0.09, -0.03, 0.03, 0.09] {
                for dy in [-0.09, -0.03, 0.03, 0.09] {
                    let x = (ix as f64 + 0.5) * 0.25 + dx;
                    let y = (iy as f64 + 0.5) * 0.25 + dy;
                    out.push([x, y, height(x, y)]);
                }
            }
        }
    }
    out
}
fn mapper(points: Vec<[f64; 3]>, threads: usize) -> Mapper {
    let mut m = Mapper::new(Config {
        cpu_threads: threads,
        ..Config::default()
    })
    .unwrap();
    m.apply_update(&MapUpdate::Reset(reset())).unwrap();
    m.apply_update(&batch(points, 1, 1.)).unwrap();
    m
}
fn analyze(points: Vec<[f64; 3]>) -> Arc<TerrainSnapshot> {
    mapper(points, 2)
        .analyze(AnalysisConfig::default(), robot())
        .unwrap()
}
fn scene(roof: bool, left: bool, right: bool, extent: i32) -> Vec<[f64; 3]> {
    let mut points = plane(-extent..=extent, -4..=4, |_, _| 0.);
    if roof {
        points.extend(plane(-extent..=extent, -4..=4, |_, _| 2.));
    }
    for side in [-1., 1.] {
        if (side < 0. && !right) || (side > 0. && !left) {
            continue;
        }
        for ix in -extent..=extent {
            for dx in [-0.09, -0.03, 0.03, 0.09] {
                for iz in 1..40 {
                    points.push([
                        (ix as f64 + 0.5) * 0.25 + dx,
                        side * 0.875,
                        iz as f64 * 0.05,
                    ]);
                }
            }
        }
    }
    points
}

// 地面与顶棚必须保留为不同表面；没有射线自由证据不能放行。
#[test]
fn multiple_levels_and_unknown_volume() {
    let mut points = plane(-4..=4, -4..=4, |_, _| 0.);
    points.extend(plane(-4..=4, -4..=4, |_, _| 2.));
    let a = analyze(points);
    let layers = &a.columns[&ColumnKey(0, 0)].layers;
    assert_eq!(layers.len(), 2);
    assert!(layers[0].centroid[2].abs() < 1e-12);
    assert!((layers[1].centroid[2] - 2.).abs() < 1e-12);
    let q = a.assess_at_pose().unwrap();
    assert_eq!(q.status, Traversability::Unknown);
    assert!(q.reasons.is_empty());
    assert_eq!(q.unknown, vec![UnknownReason::UnobservedBodyVolume]);
    assert!((q.observed_clearance.unwrap() - 2.).abs() < 1e-12);
    assert!(
        a.assess([0.125, 0.125, 2.])
            .unwrap()
            .support_height
            .unwrap()
            > 1.9
    );
}

// 连续斜坡应由法向反映坡度，不能把坡面上相邻高度差当台阶。
#[test]
fn slope_is_not_a_step_and_robot_limits_are_configurable() {
    let m = mapper(plane(-4..=4, -4..=4, |x, _| 0.4 * x), 2);
    let a = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    let layer = &a.columns[&ColumnKey(0, 0)].layers[0];
    assert!((layer.slope.unwrap() - 0.4_f64.atan()).abs() < 1e-10);
    let q = a.assess([0.125, 0.125, 0.05]).unwrap();
    assert!(q.reasons.contains(&BlockReason::Slope));
    assert!(!q.reasons.contains(&BlockReason::Step));
    assert!(q.max_step.unwrap() < 1e-10);
    let mut capable = robot();
    capable.max_slope = 0.5;
    let b = m.analyze(AnalysisConfig::default(), capable).unwrap();
    assert!(!b
        .assess([0.125, 0.125, 0.05])
        .unwrap()
        .reasons
        .contains(&BlockReason::Slope));
    assert_eq!(a.source_revision, b.source_revision);
}

// 足迹跨台阶时阻止通行，即使查询中心仍在平地上。
#[test]
fn step_and_low_ceiling_are_blocked() {
    let a = analyze(plane(-4..=4, -4..=4, |x, _| if x >= 0. { 0.2 } else { 0. }));
    let q = a.assess([-0.125, 0.125, 0.]).unwrap();
    assert_eq!(q.status, Traversability::Blocked);
    assert!(q.reasons.contains(&BlockReason::Step));
    let mut points = plane(-4..=4, -4..=4, |_, _| 0.);
    points.extend(plane(-4..=4, -4..=4, |_, _| 0.5));
    let a = analyze(points);
    let q = a.assess_at_pose().unwrap();
    assert!(q.reasons.contains(&BlockReason::LowClearance));
    assert!(q.reasons.contains(&BlockReason::BodyObstacle));
}

// 共线与少量点不能伪装成有效支撑；未观测到的足迹保持未知。
#[test]
fn degenerate_and_missing_support_remain_unknown() {
    let a = analyze((0..16).map(|i| [0.02 + i as f64 * 0.01, 0.1, 0.]).collect());
    assert!(a.columns[&ColumnKey(0, 0)].layers[0].normal.is_none());
    assert_eq!(
        a.assess_at_pose().unwrap().unknown,
        vec![UnknownReason::NoSupport]
    );
    let a = analyze(plane(0..=0, 0..=0, |_, _| 0.));
    assert!(a
        .assess_at_pose()
        .unwrap()
        .unknown
        .contains(&UnknownReason::MissingFootprintSupport));
    assert!(a.assess([100., 100., 0.]).unwrap().support_height.is_none());
}

// 人工禁行考虑机器人足迹与三维高度，提示本身不产生禁行结论。
#[test]
fn annotations_use_footprint_and_preserve_hint_semantics() {
    let mut m = mapper(plane(-4..=4, -4..=4, |_, _| 0.), 1);
    m.upsert_annotation(Annotation {
        id: 1,
        min: [0.35, 0., 0.],
        max: [0.45, 0.2, 1.],
        kind: AnnotationKind::Forbidden,
    })
    .unwrap();
    let a = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    assert!(a
        .assess_at_pose()
        .unwrap()
        .reasons
        .contains(&BlockReason::ManualForbidden));
    m.upsert_annotation(Annotation {
        id: 1,
        min: [0.35, 0., 0.],
        max: [0.45, 0.2, 1.],
        kind: AnnotationKind::TunnelHint,
    })
    .unwrap();
    let a = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    assert!(a.assess_at_pose().unwrap().reasons.is_empty());
}

// 私有Rayon并行度不应改变拟合或隧道检测结果。
#[test]
fn serial_parallel_analysis_is_deterministic() {
    let points = scene(true, true, true, 8);
    let a = mapper(points.clone(), 1)
        .analyze(AnalysisConfig::default(), robot())
        .unwrap();
    let b = mapper(points, 4)
        .analyze(AnalysisConfig::default(), robot())
        .unwrap();
    for (key, column) in &a.columns {
        assert_eq!(column.layers, b.columns[key].layers);
    }
}

// 不识别隧道语义：同一通道仅因车体高度不同得到不同净空结论。
#[test]
fn low_passage_is_blocked_by_configured_height() {
    let m = mapper(scene(true, true, true, 8), 2);
    let mut tall = robot();
    tall.height = 2.3;
    let a = m.analyze(AnalysisConfig::default(), tall).unwrap();
    let q = a.assess_at_pose().unwrap();
    assert_eq!(q.status, Traversability::Blocked);
    assert!(q.reasons.contains(&BlockReason::LowClearance));
    assert!((q.observed_clearance.unwrap() - 2.).abs() < 1e-10);
    let a = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    let q = a.assess_at_pose().unwrap();
    assert!(q.reasons.is_empty());
    // 几何净空足够仍需自由空间证据；不伪造可通行。
    assert_eq!(q.status, Traversability::Unknown);
}

// 墙体作为普通车体碰撞阻止通行，查询中心在墙列也不能漏掉。
#[test]
fn wall_is_an_obstacle_without_tunnel_classification() {
    let a = analyze(scene(false, true, false, 8));
    let q = a.assess([0.125, 0.875, 0.]).unwrap();
    assert_eq!(q.status, Traversability::Blocked);
    assert!(q.reasons.contains(&BlockReason::BodyObstacle));
    let q = a.assess([0.125, 0.625, 0.]).unwrap();
    assert!(q.reasons.contains(&BlockReason::BodyObstacle));
}

// 只有顶棚也按净空判断；无需凑齐两面墙才承认高度碰撞。
#[test]
fn overhead_without_walls_uses_the_same_height_rule() {
    let mut points = plane(-4..=4, -4..=4, |_, _| 0.);
    points.extend(plane(-4..=4, -4..=4, |_, _| 0.5));
    let a = analyze(points);
    assert!(a
        .assess_at_pose()
        .unwrap()
        .reasons
        .contains(&BlockReason::LowClearance));
}

// 过期、Reset和丢序后的新分析不得继续使用旧几何。
#[test]
fn stale_and_reset_geometry_is_not_reused() {
    let mut m = Mapper::new(Config {
        max_age: 1.,
        ..Config::default()
    })
    .unwrap();
    assert!(matches!(
        m.analyze(AnalysisConfig::default(), robot()),
        Err(Error::AwaitingReset)
    ));
    m.apply_update(&MapUpdate::Reset(reset())).unwrap();
    m.apply_update(&batch(plane(-3..=3, -3..=3, |_, _| 0.), 1, 1.))
        .unwrap();
    let old = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    assert!(old.is_current(&m.snapshot()));
    m.apply_update(&batch(vec![], 2, 3.)).unwrap();
    let new = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    assert!(new.columns.is_empty());
    assert!(!old.columns.is_empty());
    assert!(new.source_revision > old.source_revision);
    assert!(!old.is_current(&m.snapshot()));
    assert!(matches!(
        m.apply_update(&batch(vec![], 4, 4.)),
        Err(Error::SequenceGap { .. })
    ));
    assert!(matches!(
        m.analyze(AnalysisConfig::default(), robot()),
        Err(Error::NeedsReset)
    ));
    m.apply_update(&MapUpdate::Reset(ObservationReset {
        next_sequence: 5,
        ..reset()
    }))
    .unwrap();
    assert!(m
        .analyze(AnalysisConfig::default(), robot())
        .unwrap()
        .columns
        .is_empty());
}

// 非法配置与分析预算超限不能修改原始地图或悄悄截断分析。
#[test]
fn invalid_config_and_capacity_are_transactional() {
    let m = mapper(plane(-2..=2, -2..=2, |_, _| 0.), 1);
    let revision = m.snapshot().revision;
    let mut config = AnalysisConfig {
        max_columns: 1,
        ..AnalysisConfig::default()
    };
    assert!(matches!(
        m.analyze(config.clone(), robot()),
        Err(Error::Capacity)
    ));
    config.cell_size = f64::NAN;
    assert!(matches!(
        m.analyze(config, robot()),
        Err(Error::InvalidConfig)
    ));
    let mut r = robot();
    r.height = -1.;
    assert!(matches!(
        m.analyze(AnalysisConfig::default(), r),
        Err(Error::InvalidConfig)
    ));
    assert_eq!(m.snapshot().revision, revision);
    let config = AnalysisConfig {
        max_samples: 1,
        ..AnalysisConfig::default()
    };
    assert!(matches!(m.analyze(config, robot()), Err(Error::Capacity)));
}

// 可跨越的小台阶不能被误当车体障碍；粗糙度阈值独立于坡度。
#[test]
fn allowed_step_and_roughness_are_distinct() {
    let a = analyze(plane(
        -4..=4,
        -4..=4,
        |x, _| if x >= 0. { 0.09 } else { 0. },
    ));
    let q = a.assess([-0.125, 0.125, 0.]).unwrap();
    assert!(q.reasons.is_empty(), "{:?}", q.reasons);
    let mut points = plane(-4..=4, -4..=4, |_, _| 0.);
    for (i, p) in points.iter_mut().enumerate() {
        p[2] = if (i % 4 + i / 4 % 4) % 2 == 0 {
            0.02
        } else {
            -0.02
        };
    }
    let a = analyze(points);
    assert!(a
        .assess_at_pose()
        .unwrap()
        .reasons
        .contains(&BlockReason::Roughness));
}

// 完整足迹地面和逐体素自由证据同时存在时才允许通行。
#[test]
fn full_ray_volume_is_required_for_traversable() {
    let mut m = Mapper::new(Config {
        resolution: 0.05,
        integrate_observation_rays: true,
        ..Config::default()
    })
    .unwrap();
    m.apply_update(&MapUpdate::Reset(reset())).unwrap();
    let mut points = Vec::new();
    for ix in -30..=30 {
        for iy in -30..=30 {
            let x = ix as f64 * 0.025 + 0.0125;
            let y = iy as f64 * 0.025 + 0.0125;
            points.push(Observation {
                time: 1.,
                origin: [x, y, 1.],
                endpoint: [x, y, 0.],
            });
        }
    }
    let update = ObservationBatch::from_points(
        reset(),
        0.9,
        1.,
        Pose {
            position: [0.125, 0.125, 1.],
            orientation: [0., 0., 0., 1.],
        },
        0.3,
        points,
    )
    .unwrap();
    m.apply_update(&MapUpdate::Observations(Arc::new(update)))
        .unwrap();
    let a = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    let q = a.assess_at_pose().unwrap();
    assert_eq!(
        q.status,
        Traversability::Traversable,
        "{:?} {:?}",
        q.reasons,
        q.unknown
    );
    // A larger body extends beyond the observed vertical free volume.
    let mut taller = robot();
    taller.height = 1.2;
    let q = m
        .analyze(AnalysisConfig::default(), taller)
        .unwrap()
        .assess_at_pose()
        .unwrap();
    assert_eq!(q.status, Traversability::Unknown);
    assert!(q.unknown.contains(&UnknownReason::UnobservedBodyVolume));
}

// current_thread上分析与观测/标注按FIFO执行，分析不推进地图版本。
#[tokio::test(flavor = "current_thread")]
async fn async_analysis_uses_committed_revision() {
    let runtime = TerrainRuntime::start(Config::default()).unwrap();
    let h = runtime.handle();
    h.submit_update(MapUpdate::Reset(reset()))
        .await
        .unwrap()
        .wait()
        .await
        .unwrap();
    let map = h
        .submit_update(batch(plane(-3..=3, -3..=3, |_, _| 0.), 1, 1.))
        .await
        .unwrap()
        .wait()
        .await
        .unwrap();
    let a = h.analyze(AnalysisConfig::default(), robot()).await.unwrap();
    assert_eq!(a.source_revision, map.revision);
    assert_eq!(h.latest().revision, map.revision);
    assert!(a.assess_at_pose().unwrap().support_height.is_some());
    runtime.shutdown().await.unwrap();
    assert!(matches!(
        h.analyze(AnalysisConfig::default(), robot()).await,
        Err(Error::Closed)
    ));
}

// 分析不能把旧障碍重新盖上当前时间；过期仅变未知，不制造自由证据。
#[test]
fn observation_age_survives_analysis_and_expiry_is_not_clearing() {
    let mut m = Mapper::new(Config {
        max_age: 1.5,
        ..Config::default()
    })
    .unwrap();
    m.apply_update(&MapUpdate::Reset(reset())).unwrap();
    let mut points = plane(-4..=4, -4..=4, |_, _| 0.);
    points.extend(plane(-4..=4, -4..=4, |_, _| 0.5));
    m.apply_update(&batch(points, 1, 1.)).unwrap();
    m.apply_update(&batch(vec![], 2, 2.)).unwrap();
    let old = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    assert_eq!(old.time, Some(2.));
    assert_eq!(old.columns[&ColumnKey(0, 0)].layers[0].last_observed, 1.);
    assert_eq!(
        old.assess_at_pose().unwrap().collision_time_range,
        Some([1., 1.])
    );
    m.apply_update(&batch(plane(-4..=4, -4..=4, |_, _| 0.), 3, 3.))
        .unwrap();
    let now = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    let q = now.assess_at_pose().unwrap();
    assert!(q.reasons.is_empty());
    assert_eq!(q.collision_time_range, None);
    assert_eq!(q.status, Traversability::Unknown);
    assert!(!old.is_current(&m.snapshot()));
}

// 与车体包络刚好接触也属于碰撞，不能因严格小于比较漏过。
#[test]
fn exact_height_contact_is_blocked() {
    let r = robot();
    let top = r.height + r.safety_margin;
    let mut points = plane(-4..=4, -4..=4, |_, _| 0.);
    points.extend(plane(-4..=4, -4..=4, |_, _| top));
    let a = analyze(points);
    let q = a.assess_at_pose().unwrap();
    assert!(q.reasons.contains(&BlockReason::LowClearance));
    assert!(q.reasons.contains(&BlockReason::BodyObstacle));
}

// 地面容差不可覆盖整个车体，否则会把全部碰撞样本当地面过滤。
#[test]
fn ground_band_cannot_hide_the_entire_body() {
    let m = mapper(plane(-2..=2, -2..=2, |_, _| 0.), 1);
    let mut r = robot();
    r.height = 0.04;
    r.safety_margin = 0.;
    assert!(matches!(
        m.analyze(AnalysisConfig::default(), r),
        Err(Error::InvalidConfig)
    ));
}

// 2D栅格：只反映当前存活的观测点，不做地面拟合、不膨胀；未观测处为0。
fn wall_points() -> Vec<[f64; 3]> {
    let mut points = Vec::new();
    for ix in -20..=20 {
        for iz in 1..20 {
            points.push([(ix as f64 + 0.5) * 0.05, 0.875, iz as f64 * 0.05]); // cell centres, no float edge cases
        }
    }
    points
}

#[test]
fn planar_grid_marks_wall_without_floor() {
    let a = analyze(wall_points());
    let g = a.planar_grid([0.125, 0.125], [4., 4.], 0.05).unwrap();
    assert_eq!((g.width, g.height), (80, 80));
    let at = |x: f64, y: f64| {
        let ix = ((x - g.origin[0]) / g.resolution).floor() as usize;
        let iy = ((y - g.origin[1]) / g.resolution).floor() as usize;
        g.data[iy * g.width + ix]
    };
    assert_eq!(at(0.5, 0.875), 100);
    assert_eq!(at(0.5, 0.2), 0);
    assert_eq!(at(0.5, 0.5), 0);
    // Only the wall row is occupied: no floor, no footprint, no inflation.
    let rows: std::collections::BTreeSet<usize> = g
        .data
        .iter()
        .enumerate()
        .filter(|(_, v)| **v == 100)
        .map(|(i, _)| i / g.width)
        .collect();
    assert_eq!(rows.len(), 1);
    assert!(g.data.iter().all(|v| *v == 0 || *v == 100));
}

#[test]
fn planar_grid_ignores_points_outside_and_is_lattice_aligned() {
    let mut points = wall_points();
    points.push([10., 10., 0.5]);
    let a = analyze(points);
    let g = a.planar_grid([0.13, 0.13], [4., 4.], 0.05).unwrap();
    assert_eq!(g.data.iter().filter(|v| **v == 100).count(), 41);
    let k = g.origin[0] / g.resolution;
    assert!((k - k.round()).abs() < 1e-9);
    // Moving the centre by less than one cell keeps the same lattice cells.
    let h = a.planar_grid([0.14, 0.13], [4., 4.], 0.05).unwrap();
    assert_eq!(g.origin, h.origin);
    assert_eq!(g.data, h.data);
}

#[test]
fn planar_grid_drops_stale_samples() {
    let mut m = Mapper::new(Config {
        max_age: 1.,
        ..Config::default()
    })
    .unwrap();
    m.apply_update(&MapUpdate::Reset(reset())).unwrap();
    m.apply_update(&batch(wall_points(), 1, 1.)).unwrap();
    let fresh = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    assert!(fresh
        .planar_grid([0.125, 0.125], [4., 4.], 0.05)
        .unwrap()
        .data
        .contains(&100));
    m.apply_update(&batch(vec![], 2, 3.)).unwrap();
    let later = m.analyze(AnalysisConfig::default(), robot()).unwrap();
    let g = later.planar_grid([0.125, 0.125], [4., 4.], 0.05).unwrap();
    assert!(g.data.iter().all(|v| *v == 0));
}

#[test]
fn planar_grid_rejects_bad_arguments() {
    let a = analyze(wall_points());
    assert!(matches!(
        a.planar_grid([0., 0.], [4., 4.], 0.),
        Err(Error::InvalidConfig)
    ));
    assert!(matches!(
        a.planar_grid([0., 0.], [0., 4.], 0.05),
        Err(Error::InvalidConfig)
    ));
    assert!(matches!(
        a.planar_grid([f64::NAN, 0.], [4., 4.], 0.05),
        Err(Error::InvalidFrame)
    ));
    assert!(matches!(
        a.planar_grid([0., 0.], [1000., 1000.], 0.05),
        Err(Error::Capacity)
    ));
}

// 失效必须撤销为未知，保留原栅格范围，且新观测可重新生成地图。
#[test]
fn planar_grid_withdraws_without_free_space_or_geometry_change() {
    let terrain = analyze(wall_points());
    let original = terrain.planar_grid([0.125, 0.125], [4., 4.], 0.05).unwrap();
    let mut revoked = original.clone();
    revoked.withdraw();
    assert!(revoked.data.iter().all(|v| *v == -1));
    assert_eq!(revoked.data.len(), original.data.len());
    assert_eq!(
        (
            revoked.width,
            revoked.height,
            revoked.origin,
            revoked.resolution
        ),
        (
            original.width,
            original.height,
            original.origin,
            original.resolution
        )
    );
    assert_eq!(
        terrain.planar_grid([0.125, 0.125], [4., 4.], 0.05).unwrap(),
        original
    );
}
