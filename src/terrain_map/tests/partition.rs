use std::sync::Arc;
use terrain_map::{map_updates::*, Config, Error, MapLayer, MapPartition, Mapper, Occupancy};

fn config() -> Config {
    Config {
        partition: Some(MapPartition {
            local_radius: 1.,
            global_max_age: 100.,
        }),
        max_age: 2.,
        half_extent: [0.5; 3],
        integrate_observation_rays: true,
        ..Config::default()
    }
}
fn start(config: Config) -> Mapper {
    let mut mapper = Mapper::new(config).unwrap();
    mapper
        .apply_update(&MapUpdate::Reset(ObservationReset {
            session: SessionId {
                source: 1,
                epoch: 0,
            },
            next_sequence: 1,
        }))
        .unwrap();
    mapper
}
fn observe(
    mapper: &mut Mapper,
    seq: u64,
    time: f64,
    center: [f64; 3],
    points: &[[f64; 3]],
) -> Result<Arc<terrain_map::MapSnapshot>, Error> {
    let batch = ObservationBatch::from_points(
        ObservationReset {
            session: SessionId {
                source: 1,
                epoch: 0,
            },
            next_sequence: seq,
        },
        time - 0.01,
        time,
        Pose {
            position: center,
            orientation: [0., 0., 0., 1.],
        },
        0.3,
        points.iter().map(|p| Observation {
            time,
            origin: center.map(|x| x + 0.05),
            endpoint: *p,
        }),
    )
    .unwrap();
    mapper.apply_update(&MapUpdate::Observations(Arc::new(batch)))
}
fn has(s: &terrain_map::MapSnapshot, point: [f64; 3]) -> bool {
    s.surfaces
        .observed()
        .any(|(k, _)| s.surfaces.live_samples(k).any(|p| p.endpoint == point))
}
const NEAR: [f64; 3] = [0.55, 0.05, 0.05];
const FAR: [f64; 3] = [3.05, 0.05, 0.05];

// 全局历史不被旧滚动范围/局部TTL裁掉；栅格分区互斥，合成命中不丢失。
#[test]
fn global_history_survives_local_window_and_views_are_complementary() {
    let mut m = start(config());
    let before = observe(&mut m, 1, 1., [0.; 3], &[NEAR, FAR]).unwrap();
    let out = observe(&mut m, 2, 4., [0.; 3], &[]).unwrap();
    assert!(!has(&out, NEAR));
    assert!(has(&out, FAR));
    assert_eq!(out.map.occupancy(NEAR), Occupancy::Unknown);
    assert_eq!(out.map.occupancy(FAR), Occupancy::Occupied);
    assert!(has(&before, NEAR));
    let combined = out.planar_grid([0.; 2], [8.; 2], 0.1).unwrap();
    let local = out
        .planar_layer_grid([0.; 2], [8.; 2], 0.1, MapLayer::Local)
        .unwrap();
    let global = out
        .planar_layer_grid([0.; 2], [8.; 2], 0.1, MapLayer::Global)
        .unwrap();
    for ((c, l), g) in combined
        .data
        .iter()
        .zip(local.data.iter())
        .zip(global.data.iter())
    {
        assert_ne!(*l == -1, *g == -1);
        assert_eq!(*c, if *l == -1 { *g } else { *l });
    }
}

// 局部清除共享到全局，离开窗口及再返回不能复制回旧箱子。
#[test]
fn cleared_obstacle_never_returns_after_window_handoff() {
    let mut c = config();
    c.max_age = 20.;
    let mut m = start(c);
    let old = observe(&mut m, 1, 1., [0.; 3], &[NEAR]).unwrap();
    for seq in 2..=4 {
        observe(&mut m, seq, seq as f64, [0.; 3], &[FAR]).unwrap();
    }
    assert!(!has(&m.snapshot(), NEAR));
    let out = observe(&mut m, 5, 5., [2., 0., 0.], &[]).unwrap();
    assert!(!has(&out, NEAR));
    assert_eq!(out.map.occupancy(NEAR), Occupancy::Free);
    let out = observe(&mut m, 6, 6., [0.; 3], &[]).unwrap();
    assert!(!has(&out, NEAR));
    assert!(has(&old, NEAR));
}

// 过期证据必须真正撤销；旧全局区域重入后退未知，离开时不能复活。
#[test]
fn expired_local_and_reentered_global_samples_do_not_resurrect() {
    let mut m = start(config());
    observe(&mut m, 1, 1., [0.; 3], &[NEAR, FAR]).unwrap();
    observe(&mut m, 2, 4., [0.; 3], &[]).unwrap();
    let out = observe(&mut m, 3, 4.1, [3., 0., 0.], &[]).unwrap();
    assert!(!has(&out, NEAR));
    assert!(!has(&out, FAR));
    assert_eq!(out.map.occupancy(NEAR), Occupancy::Unknown);
    assert_eq!(out.map.occupancy(FAR), Occupancy::Unknown);
    let out = observe(&mut m, 4, 4.2, [0.; 3], &[]).unwrap();
    assert!(!has(&out, FAR));
    assert!(!has(&out, NEAR));
    assert_eq!(out.map.occupancy(FAR), Occupancy::Unknown);
    let out = observe(&mut m, 5, 4.3, [0.; 3], &[NEAR, FAR]).unwrap();
    assert!(has(&out, NEAR));
    assert!(has(&out, FAR));
}

// 全局历史有独立有限TTL，不能无限保留；默认模式仍拒绝分区视图。
#[test]
fn global_expiry_and_disabled_mode_are_explicit() {
    let mut m = start(config());
    observe(&mut m, 1, 1., [0.; 3], &[FAR]).unwrap();
    let out = observe(&mut m, 2, 102., [0.; 3], &[]).unwrap();
    assert!(!has(&out, FAR));
    assert_eq!(out.map.occupancy(FAR), Occupancy::Unknown);
    let out = start(Config::default()).snapshot();
    assert_eq!(
        out.planar_layer_grid([0.; 2], [2.; 2], 0.1, MapLayer::Local),
        Err(Error::InvalidConfig)
    );
}

// 全局容量拒绝时原中心/证据/revision不变，不能先移窗口再报错。
#[test]
fn capacity_failure_rolls_back_window_and_shared_store() {
    let mut c = config();
    c.max_surface_voxels = 1;
    let mut m = start(c);
    let before = observe(&mut m, 1, 1., [0.; 3], &[FAR]).unwrap();
    assert!(matches!(
        observe(&mut m, 2, 1.1, [10., 0., 0.], &[[4.05, 0.05, 0.05]]),
        Err(Error::Capacity)
    ));
    let out = m.snapshot();
    assert_eq!(out.revision, before.revision);
    assert_eq!(out.surfaces.pose.unwrap().position, [0.; 3]);
    assert_eq!(out.map.center, before.map.center);
    assert!(has(&out, FAR));
    let mut c = config();
    c.max_blocks = 1;
    let mut m = Mapper::new(c).unwrap();
    m.update(&terrain_map::Frame {
        time: 1.,
        center: [0.; 3],
        rays: vec![terrain_map::Ray {
            origin: [0.05; 3],
            endpoint: [0.05; 3],
        }],
    })
    .unwrap();
    assert!(matches!(
        m.update(&terrain_map::Frame {
            time: 1.1,
            center: [2.; 3],
            rays: vec![terrain_map::Ray {
                origin: [2.05; 3],
                endpoint: [2.05; 3]
            }]
        }),
        Err(Error::Capacity)
    ));
    assert_eq!(m.snapshot().map.center, [0.; 3]);
    assert_eq!(m.snapshot().map.occupancy([0.05; 3]), Occupancy::Occupied);
}

// 非法半径/全局TTL启动即失败，窗口边界明确归局部。
#[test]
fn partition_configuration_and_boundary_are_checked() {
    for (radius, age) in [(0., 100.), (f64::NAN, 100.), (1., 1.)] {
        let mut c = config();
        c.partition = Some(MapPartition {
            local_radius: radius,
            global_max_age: age,
        });
        assert!(matches!(Mapper::new(c), Err(Error::InvalidConfig)));
    }
    let w = config().partition.unwrap();
    assert!(w.is_local([1., 0., 999.], [0.; 3]));
    assert!(!w.is_local([1.0001, 0., 0.], [0.; 3]));
}

// 窗口外的全局障碍同样接受真实自由射线，进入局部后不得带回已删除几何。
#[test]
fn global_obstacle_clears_before_entry_into_local_window() {
    let mut m = start(config());
    observe(&mut m, 1, 1., [0.; 3], &[FAR]).unwrap();
    for seq in 2..=4 {
        observe(&mut m, seq, seq as f64, [0.; 3], &[[4.05, 0.05, 0.05]]).unwrap();
    }
    assert!(!has(&m.snapshot(), FAR));
    assert_eq!(m.snapshot().map.occupancy(FAR), Occupancy::Free);
    let out = observe(&mut m, 5, 4.1, [3., 0., 0.], &[]).unwrap();
    assert!(!has(&out, FAR));
    assert_eq!(out.map.occupancy(FAR), Occupancy::Free);
}
