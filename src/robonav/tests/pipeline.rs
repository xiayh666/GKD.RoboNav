use robonav::{Config, Imu, Packet, Pipeline, Point};
fn packet(sequence: u64) -> Packet {
    let begin = (sequence - 1) * 100_000_000;
    Packet {
        free_rays: vec![],
        schema_version: 1,
        generation: [1; 16],
        sequence,
        sampled_ns: begin + 100_000_000,
        begin_ns: begin,
        end_ns: begin + 100_000_000,
        points: vec![],
        imu: (1..=5)
            .map(|i| Imu {
                time_ns: begin + i * 20_000_000,
                gyro_rad_s: [0.; 3],
                acceleration_g: [0., 0., 1.],
            })
            .collect(),
    }
}
// 输入包必须拒绝非有限值、越界时间、非单调IMU及超出容量。
#[test]
fn validates_packet_boundary() {
    let mut p = packet(1);
    assert!(p.validate().is_ok());
    p.points.push(Point {
        xyz_m: [f64::NAN, 0., 0.],
        offset_ns: 0,
    });
    assert!(p.validate().is_err());
    p.points[0].xyz_m = [1., 0., 0.];
    p.points[0].offset_ns = 100_000_001;
    assert!(p.validate().is_err());
    p.points.clear();
    p.imu[1].time_ns = p.imu[0].time_ns;
    assert!(p.validate().is_err());
    let mut p = packet(1);
    p.imu.pop();
    assert!(p.validate().is_err());
}
// 重复扫描拒收，丢包或仿真代次变化重新初始化，不沿用旧坐标地图。
#[test]
fn resets_on_gap_and_generation_change() {
    let mut p = Pipeline::new(Config::default()).unwrap();
    assert_eq!(p.process(packet(1)).unwrap().resets, 0);
    assert!(p.process(packet(1)).is_err());
    assert_eq!(p.process(packet(3)).unwrap().resets, 1);
    let mut next = packet(4);
    next.generation = [2; 16];
    let result = p.process(next).unwrap();
    assert_eq!(result.resets, 2);
    assert!(result.grid.is_none());
}
// 原生流水线从三面静止房间生成LIO与黑白栅格，不需要ROS或几何通行分类。
#[test]
fn stationary_room_produces_lio_and_black_white_grid() {
    let mut p = Pipeline::new(Config {
        emit_denoise_evidence: true,
        point_stride: 1,
        min_frames: 1,
        min_voxel_points: 1,
        mount_translation: [0.; 3],
        ground_height: -10.,
        ..Config::default()
    })
    .unwrap();
    let mut tracking = 0;
    for sequence in 1..=35 {
        let mut input = packet(sequence);
        for i in 0..1200 {
            let a = (i / 3 % 40) as f64 * 0.12 - 2.4;
            let b = (i / 120) as f64 * 0.12 - 0.6;
            let xyz_m = match i % 3 {
                0 => [a, b, -1.5],
                1 => [3., a, b],
                _ => [a, 3., b],
            };
            input.points.push(Point {
                xyz_m,
                offset_ns: ((i as u64 * 99_000_000) / 1200) as u32,
            });
        }
        let result = p.process(input).unwrap();
        if result.state == "tracking" {
            tracking += 1;
            let current = result.current_obstacle_grid.as_ref().unwrap();
            assert!(current.data.contains(&100));
            assert_eq!(current.data.len(), result.grid.as_ref().unwrap().data.len());
            assert!(!result.pointcloud.is_empty());
            assert!(result.pointcloud.len() <= 8000);
            assert!(!result.trajectory.is_empty());
            assert!(result.trajectory.len() <= 3000);
            let evidence = result.denoise_evidence.unwrap();
            assert!(evidence.complete);
            assert!(!evidence.points.is_empty());
            let g = result.grid.unwrap();
            // Full same-map evidence must explain every raw occupied cell.
            let mut explained = vec![false; g.data.len()];
            for p in evidence.points {
                let x = ((p[0] - g.origin[0]) / g.resolution).floor() as isize;
                let y = ((p[1] - g.origin[1]) / g.resolution).floor() as isize;
                if x >= 0 && y >= 0 && x < g.width as isize && y < g.height as isize {
                    explained[y as usize * g.width + x as usize] = true;
                }
            }
            assert!(g
                .data
                .iter()
                .zip(explained)
                .all(|(v, present)| (*v == 100) == present));
            assert!(g.data.contains(&100));
            assert!(g.data.iter().all(|v| *v == 0 || *v == 100));
            assert!(result.position_m.unwrap().iter().all(|v| v.abs() < 0.03));
        }
    }
    assert!(tracking > 5);
}
// 无效网格或安装参数必须在启动时失败。
#[test]
fn rejects_invalid_configuration() {
    assert!(Pipeline::new(Config {
        point_stride: 0,
        ..Config::default()
    })
    .is_err());
    assert!(Pipeline::new(Config {
        lidar_to_imu_rotation: [f64::NAN, 0., 0.],
        ..Config::default()
    })
    .is_err());
    assert!(Pipeline::new(Config {
        grid_resolution: 0.,
        ..Config::default()
    })
    .is_err());
}

fn history_packet(sequence: u64) -> Packet {
    let mut p = packet(sequence);
    p.schema_version = 2;
    p.imu = (sequence.saturating_sub(4).max(1)..=sequence)
        .flat_map(|seq| packet(seq).imu)
        .collect();
    for a in -6..=6 {
        for b in -6..=6 {
            let (a, b) = (a as f64 * 0.25, b as f64 * 0.25);
            for xyz_m in [[a, b, -1.5], [3., a, b], [a, 3., b]] {
                p.points.push(Point {
                    xyz_m,
                    offset_ns: 50_000_000,
                });
            }
        }
    }
    p
}

// latest-slot跳过点云时，真实连续IMU历史可衔接，不清定位和地图；重复历史不二次融合。
#[test]
fn real_imu_history_bridges_skipped_scans_without_reinitialization() {
    let mut pipeline = Pipeline::new(Config {
        min_frames: 1,
        min_voxel_points: 1,
        ground_height: -10.,
        ..Config::default()
    })
    .unwrap();
    for seq in 1..=25 {
        pipeline.process(history_packet(seq)).unwrap();
    }
    let out = pipeline.process(history_packet(28)).unwrap();
    assert_eq!(out.state, "tracking");
    assert_eq!(out.resets, 0);
    assert_eq!(out.input_skipped_scans, 2);
    assert_eq!(out.imu_bridged_gaps, 1);
    assert!(out.matched_points > 100);
    assert!(out.position_m.unwrap().iter().all(|v| v.abs() < 1e-8));
    assert_eq!(pipeline.process(history_packet(29)).unwrap().resets, 0);
}

// 缺口无法被IMU历史覆盖时仍必须重置，不能靠放宽连续性检查掩盖丢数。
#[test]
fn incomplete_imu_history_still_resets_on_scan_gap() {
    let mut pipeline = Pipeline::new(Config::default()).unwrap();
    for seq in 1..=25 {
        pipeline.process(history_packet(seq)).unwrap();
    }
    let mut input = history_packet(28);
    input.imu = packet(28).imu;
    let out = pipeline.process(input).unwrap();
    assert_eq!(out.resets, 1);
    assert_eq!(out.imu_bridged_gaps, 0);
    assert_eq!(out.state, "initializing");
}

// 定位降采样不能同步削减清除覆盖；障碍几何仍采用定位观测，避免改变过滤语义。
#[test]
fn visibility_keeps_all_returns_with_localization_stride() {
    let mut pipeline = Pipeline::new(Config {
        point_stride: 2,
        integrate_observation_rays: true,
        min_frames: 1,
        min_voxel_points: 1,
        ground_height: -10.,
        ..Config::default()
    })
    .unwrap();
    let mut tracking = 0;
    for sequence in 1..=25 {
        let input = history_packet(sequence);
        let measured = input.points.len();
        let out = pipeline.process(input).unwrap();
        if out.state == "tracking" {
            tracking += 1;
            let stats = out.clearing.unwrap();
            assert_eq!(stats.raw_rays, measured);
            assert!(stats.geometry_points <= measured.div_ceil(2));
            assert_eq!(out.resets, 0);
        }
    }
    assert!(tracking > 0);
}

// 分区开启后同一输出包含局部/全局及一致窗口；未跟踪/新会话不输出旧图。
#[test]
fn partitioned_outputs_share_pose_revision_and_withdraw_on_reset() {
    let mut p = Pipeline::new(Config {
        local_map_radius: Some(1.),
        global_map_max_age: 600.,
        integrate_observation_rays: true,
        min_frames: 1,
        min_voxel_points: 1,
        ground_height: -10.,
        ..Config::default()
    })
    .unwrap();
    let first = p.process(history_packet(1)).unwrap();
    assert!(
        first.grid.is_none()
            && first.local_grid.is_none()
            && first.global_grid.is_none()
            && first.map_window.is_none()
    );
    for seq in 2..=24 {
        p.process(history_packet(seq)).unwrap();
    }
    let out = p.process(history_packet(25)).unwrap();
    assert_eq!(out.state, "tracking");
    let w = out.map_window.unwrap();
    let position = out.position_m.unwrap();
    assert_eq!(w.center_xy, [position[0], position[1]]);
    assert_eq!(w.map_revision, out.clearing.unwrap().map_revision);
    assert_eq!(w.radius_m, 1.);
    let local = out.local_grid.unwrap();
    let global = out.global_grid.unwrap();
    assert!(local.data.contains(&100) && local.data.contains(&-1));
    assert!(global.data.contains(&100) && global.data.contains(&-1));
    let mut input = history_packet(26);
    input.generation = [2; 16];
    let out = p.process(input).unwrap();
    assert!(out.map_window.is_none() && out.local_grid.is_none() && out.global_grid.is_none());
    let mut legacy = Pipeline::new(Config::default()).unwrap();
    assert!(legacy.process(packet(1)).unwrap().map_window.is_none());
}

// 局部窗口必须能完整放入局部栅格，全局时间及总栅格预算启动时检查。
#[test]
fn rejects_invalid_partitioned_output_configuration() {
    for config in [
        Config {
            local_map_radius: Some(6.),
            ..Config::default()
        },
        Config {
            local_map_radius: Some(1.),
            global_map_max_age: 1.,
            ..Config::default()
        },
        Config {
            local_map_radius: Some(1.),
            global_grid_resolution: 0.01,
            ..Config::default()
        },
    ] {
        assert!(Pipeline::new(config).is_err());
    }
}

// 观测模式不积分地形地图：上帧独有物体在下一帧立即消失，模型证据只来自本帧。
#[test]
fn scan_only_mode_does_not_retain_previous_obstacles() {
    let mut pipeline = Pipeline::new(Config {
        accumulate_observations: false,
        emit_denoise_evidence: true,
        ground_height: -10.,
        ..Config::default()
    })
    .unwrap();
    for seq in 1..25 {
        pipeline.process(history_packet(seq)).unwrap();
    }
    let mut scan = history_packet(25);
    let object = [1.2, 0.7, 0.8];
    scan.points.push(Point {
        xyz_m: object,
        offset_ns: 50_000_000,
    });
    let before = pipeline.process(scan).unwrap();
    assert_eq!(before.state, "tracking");
    let contains = |points: &[[f64; 3]]| {
        points.iter().any(|p| {
            p.iter()
                .zip(object)
                .map(|(a, b)| (a - b).powi(2))
                .sum::<f64>()
                < 0.01
        })
    };
    assert!(contains(&before.denoise_evidence.as_ref().unwrap().points));
    let after = pipeline.process(history_packet(26)).unwrap();
    assert_eq!(after.state, "tracking");
    assert!(!contains(&after.denoise_evidence.as_ref().unwrap().points));
    assert!(!contains(&after.pointcloud));
    assert!(
        after.clearing.is_none()
            && after.map_window.is_none()
            && after.global_grid.is_none()
            && after.local_grid.is_none()
    );
    assert_eq!(
        after.denoise_evidence.as_ref().unwrap().points.len(),
        history_packet(26).points.len()
    );
    assert_eq!(before.resets, after.resets);
}
