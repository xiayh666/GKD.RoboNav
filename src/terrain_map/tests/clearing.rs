use std::sync::Arc;
use terrain_map::{map_updates::*, Annotation, AnnotationKind, Config, Mapper, Occupancy};

fn reset() -> ObservationReset {
    ObservationReset {
        session: SessionId {
            source: 1,
            epoch: 0,
        },
        next_sequence: 1,
    }
}
fn start(max_age: f64) -> Mapper {
    let mut mapper = Mapper::new(Config {
        integrate_observation_rays: true,
        resolution: 0.1,
        max_age,
        ..Config::default()
    })
    .unwrap();
    mapper.apply_update(&MapUpdate::Reset(reset())).unwrap();
    mapper
}
fn observe(
    mapper: &mut Mapper,
    sequence: u64,
    endpoints: &[[f64; 3]],
) -> Arc<terrain_map::MapSnapshot> {
    let time = sequence as f64;
    let batch = ObservationBatch::from_points(
        ObservationReset {
            next_sequence: sequence,
            ..reset()
        },
        time - 0.1,
        time,
        Pose {
            position: [0.; 3],
            orientation: [0., 0., 0., 1.],
        },
        0.3, // Deliberately different from occupancy resolution.
        endpoints.iter().map(|endpoint| Observation {
            time,
            origin: [0.05, 0.05, 0.05],
            endpoint: *endpoint,
        }),
    )
    .unwrap();
    mapper
        .apply_update(&MapUpdate::Observations(Arc::new(batch)))
        .unwrap()
}
const BOX: [f64; 3] = [1.05, 0.05, 0.05];
const WALL: [f64; 3] = [2.05, 0.05, 0.05];
fn has_point(map: &terrain_map::MapSnapshot, point: [f64; 3]) -> bool {
    map.surfaces
        .observed()
        .any(|(key, _)| map.surfaces.live_samples(key).any(|p| p.endpoint == point))
}
fn grid_hit(map: &terrain_map::MapSnapshot, point: [f64; 3]) -> bool {
    let grid = map.planar_grid([1., 0.], [4., 2.], 0.1).unwrap();
    let x = ((point[0] - grid.origin[0]) / grid.resolution).floor() as usize;
    let y = ((point[1] - grid.origin[1]) / grid.resolution).floor() as usize;
    grid.data[y * grid.width + x] == 100
}

// 长期静止证据饱和后，足量穿越射线仍能清除旧几何及二维残影；旧快照不变。
#[test]
fn stationary_box_moves_and_all_views_revoke_it() {
    let mut mapper = start(100.);
    let mut before = observe(&mut mapper, 1, &[BOX]);
    for seq in 2..=20 {
        before = observe(&mut mapper, seq, &[BOX]);
    }
    assert!(grid_hit(&before, BOX));
    for seq in 21..=28 {
        let out = observe(&mut mapper, seq, &[WALL]);
        assert!(has_point(&out, BOX)); // zero evidence is unknown, not free
    }
    let after = observe(&mut mapper, 29, &[WALL]);
    assert_eq!(after.map.occupancy(BOX), Occupancy::Free);
    assert!(!has_point(&after, BOX));
    assert!(!grid_hit(&after, BOX));
    assert!(has_point(&after, WALL));
    assert!(has_point(&before, BOX));
}

// 近处遮挡和从上方经过的射线都不能清除未穿越的旧障碍。
#[test]
fn occluded_or_unscanned_box_is_preserved() {
    let mut mapper = start(100.);
    observe(&mut mapper, 1, &[BOX]);
    for seq in 2..=15 {
        let out = observe(&mut mapper, seq, &[[0.55, 0.05, 0.05], [2.05, 0.05, 1.05]]);
        assert!(has_point(&out, BOX));
        assert_eq!(out.map.occupancy(BOX), Occupancy::Occupied);
    }
}

// 同帧穿越与命中冲突时保护命中，交换射线顺序不能改变清除结果。
#[test]
fn hit_wins_independent_of_ray_order() {
    for endpoints in [[BOX, WALL], [WALL, BOX]] {
        let mut mapper = start(100.);
        observe(&mut mapper, 1, &[BOX]);
        for seq in 2..=12 {
            let out = observe(&mut mapper, seq, &endpoints);
            assert!(has_point(&out, BOX));
            assert_eq!(out.map.occupancy(BOX), Occupancy::Occupied);
        }
    }
}

// 观测过期退未知而非自由；清除观测障碍不会擦除人工禁行。
#[test]
fn expiry_is_unknown_and_manual_rules_survive_clearing() {
    let mut mapper = start(100.);
    mapper
        .upsert_annotation(Annotation {
            id: 1,
            min: [1., 0., 0.],
            max: [1.2, 0.2, 0.2],
            kind: AnnotationKind::Forbidden,
        })
        .unwrap();
    observe(&mut mapper, 1, &[BOX]);
    let mut out = observe(&mut mapper, 2, &[WALL]);
    for seq in 3..=4 {
        out = observe(&mut mapper, seq, &[WALL]);
    }
    assert!(!has_point(&out, BOX));
    assert!(out.manually_forbidden(BOX));
    let mut mapper = start(1.);
    observe(&mut mapper, 1, &[BOX]);
    observe(&mut mapper, 2, &[]);
    let out = observe(&mut mapper, 3, &[]);
    assert_eq!(out.map.occupancy(BOX), Occupancy::Unknown);
    assert!(!has_point(&out, BOX));
}

// 同一上游粗体素中的样本按占据细体素分别撤销，不整组误删。
#[test]
fn partial_source_voxel_is_preserved() {
    let other = [1.05, 0.15, 0.05];
    let mut mapper = start(100.);
    observe(&mut mapper, 1, &[BOX, other]);
    for seq in 2..=4 {
        observe(&mut mapper, seq, &[WALL]);
    }
    let out = mapper.snapshot();
    assert!(!has_point(&out, BOX));
    assert!(has_point(&out, other));
}

// 射线预算失败必须整批回滚，不能先清地图再返回错误。
#[test]
fn failed_ray_update_does_not_commit_geometry_or_revision() {
    let mut mapper = Mapper::new(Config {
        integrate_observation_rays: true,
        max_ray_voxels: 15,
        ..Config::default()
    })
    .unwrap();
    mapper.apply_update(&MapUpdate::Reset(reset())).unwrap();
    let before = observe(&mut mapper, 1, &[BOX]);
    let batch = ObservationBatch::from_points(
        ObservationReset {
            next_sequence: 2,
            ..reset()
        },
        1.9,
        2.,
        Pose {
            position: [0.; 3],
            orientation: [0., 0., 0., 1.],
        },
        0.3,
        [Observation {
            time: 2.,
            origin: [0.05; 3],
            endpoint: WALL,
        }],
    )
    .unwrap();
    assert!(matches!(
        mapper.apply_update(&MapUpdate::Observations(Arc::new(batch))),
        Err(terrain_map::Error::Capacity)
    ));
    let after = mapper.snapshot();
    assert_eq!(after.revision, before.revision);
    assert_eq!(after.surfaces.next_sequence, 2);
    assert_eq!(after.map.time, before.map.time);
    assert!(has_point(&after, BOX));
    assert!(!has_point(&after, WALL));
}

// 清除后重新出现的物体立即恢复几何命中，不能被历史负分再次抹掉。
#[test]
fn returning_obstacle_survives_negative_occupancy_history() {
    let mut mapper = start(100.);
    observe(&mut mapper, 1, &[BOX]);
    for seq in 2..=15 {
        observe(&mut mapper, seq, &[WALL]);
    }
    assert!(!has_point(&mapper.snapshot(), BOX));
    let out = observe(&mut mapper, 16, &[BOX, WALL]);
    assert!(has_point(&out, BOX));
    assert!(grid_hit(&out, BOX));
    assert_eq!(out.map.occupancy(BOX), Occupancy::Occupied);
}

// 地面回波虽不属于障碍几何，其真实射线仍须清除箱子旧位置；错配批次拒绝提交。
#[test]
fn filtered_out_floor_returns_still_clear_old_geometry() {
    let mut mapper = start(100.);
    observe(&mut mapper, 1, &[BOX]);
    for sequence in 2..=4 {
        let make = |endpoints: Vec<[f64; 3]>| {
            Arc::new(
                ObservationBatch::from_points(
                    ObservationReset {
                        next_sequence: sequence,
                        ..reset()
                    },
                    sequence as f64 - 0.1,
                    sequence as f64,
                    Pose {
                        position: [0.; 3],
                        orientation: [0., 0., 0., 1.],
                    },
                    0.3,
                    endpoints.into_iter().map(|endpoint| Observation {
                        time: sequence as f64,
                        origin: [0.05; 3],
                        endpoint,
                    }),
                )
                .unwrap(),
            )
        };
        let geometry = make(vec![]);
        let raw = make(vec![[2.05, 0.05, -0.01]]);
        mapper.apply_observations_with_rays(geometry, &raw).unwrap();
    }
    let out = mapper.snapshot();
    assert!(!has_point(&out, BOX));
    assert!(!grid_hit(&out, BOX));
    assert_eq!(out.surfaces.cleared_samples, 1);
    let wrong = ObservationBatch::from_points(
        ObservationReset {
            next_sequence: 5,
            ..reset()
        },
        4.9,
        5.,
        Pose {
            position: [0.; 3],
            orientation: [0., 0., 0., 1.],
        },
        0.3,
        [],
    )
    .unwrap();
    let mut mismatch = wrong.clone();
    mismatch.end_time = 5.1;
    assert!(matches!(
        mapper.apply_observations_with_rays(Arc::new(wrong), &mismatch),
        Err(terrain_map::Error::InvalidUpdate)
    ));
    assert_eq!(mapper.snapshot().revision, out.revision);
}

// 显式未命中射线可清除原位置，量程终点也必须为空，不能制造远处墙。
#[test]
fn no_return_rays_clear_without_a_far_hit() {
    let mut mapper = start(100.);
    observe(&mut mapper, 1, &[BOX]);
    for seq in 2..=4 {
        let batch = ObservationBatch::from_points(
            ObservationReset {
                next_sequence: seq,
                ..reset()
            },
            seq as f64 - 0.1,
            seq as f64,
            Pose {
                position: [0.; 3],
                orientation: [0., 0., 0., 1.],
            },
            0.3,
            [],
        )
        .unwrap();
        let free = Observation {
            time: seq as f64,
            origin: [0.05; 3],
            endpoint: WALL,
        };
        mapper
            .apply_observations_with_free_rays(Arc::new(batch.clone()), &batch, &[free])
            .unwrap();
    }
    let out = mapper.snapshot();
    assert!(!has_point(&out, BOX));
    assert_eq!(out.map.occupancy(BOX), Occupancy::Free);
    assert_eq!(out.map.occupancy(WALL), Occupancy::Free);
    assert_eq!(out.surfaces.voxel_count(), 0);
}

// 帧末时间的浮点舍入须采用与ObservationBatch相同的1ns容差；真实越界仍拒绝。
#[test]
fn free_ray_time_roundoff_matches_observation_contract() {
    let mut mapper = start(100.);
    let batch = ObservationBatch::from_points(
        reset(),
        0.5,
        0.6,
        Pose {
            position: [0.; 3],
            orientation: [0., 0., 0., 1.],
        },
        0.3,
        [],
    )
    .unwrap();
    let free = Observation {
        time: 0.5 + 0.10000000000000009,
        origin: [0.05; 3],
        endpoint: WALL,
    };
    assert!(free.time > batch.end_time);
    mapper
        .apply_observations_with_free_rays(Arc::new(batch.clone()), &batch, &[free])
        .unwrap();
    let revision = mapper.snapshot().revision;
    let next = ObservationBatch::from_points(
        ObservationReset {
            next_sequence: 2,
            ..reset()
        },
        0.6,
        0.7,
        Pose {
            position: [0.; 3],
            orientation: [0., 0., 0., 1.],
        },
        0.3,
        [],
    )
    .unwrap();
    let invalid = Observation {
        time: 0.700001,
        ..free
    };
    assert!(matches!(
        mapper.apply_observations_with_free_rays(Arc::new(next.clone()), &next, &[invalid]),
        Err(terrain_map::Error::InvalidUpdate)
    ));
    assert_eq!(mapper.snapshot().revision, revision);
}
