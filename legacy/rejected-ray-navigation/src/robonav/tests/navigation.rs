use robonav::{
    navigation::{astar, inflate, Goal, NavigationConfig, Navigator},
    Grid,
};
fn grid() -> Grid {
    Grid {
        resolution: 0.1,
        origin: [-4., -4.],
        width: 80,
        height: 80,
        data: vec![0; 6400],
    }
}
fn goal(p: [f64; 2]) -> Goal {
    Goal {
        id: "one".into(),
        generation: [1; 16],
        position: p,
    }
}
// 路径必须绕过按机器人尺寸膨胀的障碍，不能斜穿墙角或穿越未知空间。
#[test]
fn plans_around_inflated_obstacle_and_rejects_unknown() {
    let mut g = grid();
    for y in 30..50 {
        g.data[y * 80 + 40] = 100;
    }
    let blocked = inflate(&g, 0.5);
    let path = astar(&g, &blocked, [-2., 0.], [2., 0.]).unwrap();
    assert!(path.iter().any(|p| p[1].abs() > 1.5));
    for y in 0..80 {
        g.data[y * 80 + 40] = -1;
    }
    assert!(astar(&g, &inflate(&g, 0.5), [-2., 0.], [2., 0.]).is_none());
}
// 持续闭环到点并停止；出现动态障碍时立即撤销速度，代次失配不能继续目标。
#[test]
fn reaches_goal_and_stops_for_obstacle_or_generation_change() {
    let g = grid();
    let mut n = Navigator::new(NavigationConfig::default());
    let mut p = [-2., 0.];
    let mut arrived = false;
    for step in 0..300 {
        let out = n.navigate(step as f64 * 0.1, [1; 16], p, &g, Some(goal([2., 0.])));
        if out.state == "arrived" {
            arrived = true;
            assert_eq!(out.velocity_world, [0.; 2]);
            break;
        }
        p[0] += out.velocity_world[0] * 0.1;
        p[1] += out.velocity_world[1] * 0.1;
    }
    assert!(arrived, "last position {p:?}");
    let mut blocked = grid();
    blocked.data.fill(100);
    let out = n.navigate(40., [1; 16], p, &blocked, Some(goal([-2., 0.])));
    assert_eq!(out.velocity_world, [0.; 2]);
    assert_eq!(out.state, "blocked");
    assert_eq!(
        n.navigate(40.1, [2; 16], p, &g, Some(goal([2., 0.]))).state,
        "idle"
    );
}
// 已观测的低矮障碍不能被高处射线清除，观测过期回到未知，重置完全清空。
#[test]
fn ray_observations_expire_and_high_rays_do_not_clear_low_obstacles() {
    let mut n = Navigator::new(NavigationConfig::default());
    n.observe(
        1.,
        [0., 0., 0.4],
        0.,
        std::iter::once(([0., 0., 0.4], [2., 0., 0.2])),
    );
    n.observe(
        1.1,
        [0., 0., 0.4],
        0.,
        std::iter::once(([0., 0., 0.4], [3., 0., 2.])),
    );
    let g = n.grid(1.1, [0., 0.]);
    let i = 160 * 320 + 180;
    assert_eq!(g.data[i], 100);
    assert_eq!(n.local_grid(5., [0., 0.]).data[40 * 80 + 60], -1);
    n.reset();
    assert!(n.grid(5., [0., 0.]).data.iter().all(|v| *v == -1));
}
// 新障碍堵塞原路线后重规划绕行，速度范数始终受上限约束。
#[test]
fn replans_when_dynamic_obstacle_enters_path() {
    let mut n = Navigator::new(NavigationConfig::default());
    let mut g = grid();
    let a = n.navigate(0., [1; 16], [-2., 0.], &g, Some(goal([2., 0.])));
    assert_eq!(a.state, "navigating");
    for y in 35..45 {
        g.data[y * 80 + 40] = 100;
    }
    let b = n.navigate(0.1, [1; 16], [-2., 0.], &g, Some(goal([2., 0.])));
    assert!(b.path.iter().any(|p| p[1].abs() > 1.));
    assert!(b.velocity_world[0].hypot(b.velocity_world[1]) <= 0.4);
}

// 新障碍不能仅因短期过期回落为旧空域，必须由更晚的低处射线清除。
#[test]
fn stale_hit_never_resurrects_older_free_space() {
    let mut n = Navigator::new(NavigationConfig::default());
    n.observe(
        0.,
        [0., 0., 0.4],
        0.,
        std::iter::once(([0., 0., 0.4], [3., 0., 0.2])),
    );
    n.observe(
        0.1,
        [0., 0., 0.4],
        0.,
        std::iter::once(([0., 0., 0.4], [2., 0., 0.2])),
    );
    assert_eq!(n.grid(2., [0., 0.]).data[160 * 320 + 180], 100);
    assert_eq!(n.local_grid(2., [0., 0.]).data[40 * 80 + 60], -1);
    n.observe(
        2.,
        [0., 0., 0.4],
        0.,
        std::iter::once(([0., 0., 0.4], [3., 0., 0.2])),
    );
    assert_eq!(n.grid(2., [0., 0.]).data[160 * 320 + 180], 0);
}
