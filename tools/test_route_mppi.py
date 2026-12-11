"""Local MPPI behaviour, not global route search."""
import copy
from pathlib import Path
import sys
import unittest
import tempfile
import json
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from route_mppi import Config, Planner
from route_dynamics import motion_step
from route_dispatch import RouteDispatch


def fixture(goal=(2., 0.)):
    grid = {'resolution': .1, 'origin': [-4., -4.], 'width': 80, 'height': 80, 'data': [0]*6400}
    frame = {'state': 'tracking', 'generation': [1]*16, 'resets': 0, 'source_epoch': 1,
             'sequence': 1, 'time_ns': 1_000_000_000, 'position_m': [0., 0., .8],
             'support_grid': copy.deepcopy(grid), 'grid': grid}
    frame['denoise'] = {'state': 'ready', 'result': {**{k: frame[k] for k in ['generation', 'resets', 'source_epoch', 'sequence', 'time_ns']},
                        'grid': copy.deepcopy(grid), 'raw_grid': copy.deepcopy(grid)}}
    mission = {'id': 'one', 'generation': frame['generation'], 'resets': 0, 'source_epoch': 1, 'route': [[0., 0.], list(goal)]}
    return frame, mission


class Tests(unittest.TestCase):
    # 优化后的连通搜索在随机地图上保留八邻域距离和禁斜穿语义。
    def test_native_connectivity_preserves_grid_distances(self):
        from collections import deque
        rng = np.random.default_rng(56)
        for _ in range(6):
            free = rng.random((17, 19)) > .25
            free[8, 9] = True
            expected = np.full(free.shape, -1, dtype=int)
            expected[8, 9] = 0
            queue = deque([(9, 8)])
            while queue:
                x, y = queue.popleft()
                for dx in [-1, 0, 1]:
                    for dy in [-1, 0, 1]:
                        nx, ny = x+dx, y+dy
                        if not (dx or dy) or not (0 <= nx < 19 and 0 <= ny < 17): continue
                        if not free[ny, nx] or expected[ny, nx] >= 0: continue
                        if dx and dy and not (free[y, nx] and free[ny, x]): continue
                        expected[ny, nx] = expected[y, x]+1
                        queue.append((nx, ny))
            actual, parent = Planner._reachable(free, [9, 8])
            np.testing.assert_array_equal(actual, expected)
            for y, x in np.argwhere(actual > 0):
                py, px = divmod(parent[y, x], 19)
                self.assertEqual(actual[py, px], actual[y, x]-1)

    # 局部A*必须绕过墙端，并遵守安全栅格而非沿直线穿墙。
    def test_local_astar_routes_around_obstacle(self):
        p = Planner(Config(samples=64, steps=16, radius=.1, margin=.2))
        safe = np.ones((20, 20), dtype=bool)
        safe[:15, 10] = False
        origin = np.zeros(2)
        clearance = np.where(safe, 1., 0.)
        path, state = p._astar(safe, [3, 5], [17, 5], clearance, origin, .1, np.array([.35, .55]), np.array([1.75, .55]), time_budget_s=1.)
        self.assertEqual(state, 'path_found')
        self.assertGreaterEqual(path[:, 1].max(), 1.5)
        self.assertTrue(p._path_is_safe(path, safe, origin, .1))

    # 斜对角夹缝不能穿过，非法起点和预算耗尽有独立结果。
    def test_local_astar_respects_corner_start_and_search_budget(self):
        p = Planner()
        safe = np.array([[True, False], [False, True]])
        path, state = p._astar(safe, [0, 0], [1, 1], np.ones((2, 2)), np.zeros(2), 1., np.array([.5, .5]), np.array([1.5, 1.5]))
        self.assertIsNone(path)
        self.assertEqual(state, 'no_local_path')
        _, state = p._astar(safe, [1, 0], [1, 1], np.ones((2, 2)), np.zeros(2), 1., np.array([1.5, .5]), np.array([1.5, 1.5]))
        self.assertEqual(state, 'invalid_start')
        _, state = p._astar(np.ones((20, 20), dtype=bool), [0, 0], [19, 19], np.ones((20, 20)), np.zeros(2), .1, np.array([.05, .05]), np.array([1.95, 1.95]), max_expansions=0)
        self.assertEqual(state, 'search_limit')

    # 首轮无安全样本时真实A*给出局部路径，第二次MPPI仍须通过最终复检。
    def test_no_safe_sample_triggers_astar_and_mppi_retry(self):
        frame, mission = fixture()
        p = Planner(Config(samples=128, steps=16, radius=.1, margin=.1))
        original = p._rollout
        calls = []
        def fail_first(controls, *args):
            output = original(controls, *args)
            calls.append(len(controls))
            if len(calls) == 1: output[2][:] = False
            return output
        p._rollout = fail_first
        result = p.plan(frame, mission)
        self.assertEqual(calls, [128, 128, 1])
        self.assertEqual(result['path_source'], 'astar')
        self.assertEqual(result['fallback_reason'], 'optimizer_no_safe_sample')
        self.assertEqual(result['reason'], 'astar_guided_plan_ready')
        self.assertTrue(result['trajectory'])
        p._rollout = original
        frame['sequence'] += 1
        frame['time_ns'] += 100000000
        frame['denoise']['result'].update(sequence=frame['sequence'], time_ns=frame['time_ns'])
        following = p.plan(frame, mission)
        self.assertEqual(following['path_source'], 'route')
        self.assertIsNone(p.astar_path)

    # 加权预测碰撞同样触发A*；回退后的轨迹必须重新接受碰撞检查。
    def test_weighted_collision_triggers_astar_retry(self):
        frame, mission = fixture()
        p = Planner(Config(samples=128, steps=16, radius=.1, margin=.1))
        original = p._rollout
        calls = []
        def fail_first_final(controls, *args):
            output = original(controls, *args)
            calls.append(len(controls))
            if len(calls) == 2: output[2][:] = False
            return output
        p._rollout = fail_first_final
        result = p.plan(frame, mission)
        self.assertEqual(calls, [128, 1, 128, 1])
        self.assertEqual(result['fallback_reason'], 'weighted_trajectory_failed_collision_check')
        self.assertEqual(result['path_source'], 'astar')
        self.assertTrue(result['trajectory'])

    # 两次安全样本加权均碰撞时，A*重试后选择最低代价安全样本并再次检查。
    def test_astar_retry_preserves_rechecked_safe_sample(self):
        frame, mission = fixture()
        p = Planner(Config(samples=128, steps=16, radius=.1))
        original = p._rollout
        calls = []
        def reject_both_averages(controls, *args):
            output = original(controls, *args)
            calls.append(len(controls))
            if len(calls) in (2, 4): output[2][:] = False
            return output
        p._rollout = reject_both_averages
        result = p.plan(frame, mission)
        self.assertEqual(calls, [128, 1, 128, 1, 1])
        self.assertEqual(result['reason'], 'safe_sample_plan_ready')
        self.assertEqual(result['path_source'], 'astar')
        self.assertTrue(result['trajectory'])
        self.assertGreater(np.linalg.norm(result['command_world'][:2]), 0)

    # 延迟期间车体仍运动，不能把旧位置当成指令立即生效的位置。
    def test_delay_sweep_vetoes_obstacle_before_braking_can_start(self):
        p = Planner(Config(samples=64, steps=8, dt=.025, acceleration=3., radius=.1))
        clearance = np.full((80, 80), 5.)
        clearance[:, 43:] = 0.
        controls = np.zeros((1, 8, 2))
        args = (controls, np.array([0., 0.]), np.array([1., 0.]), np.array([-4., -4.]), .1, clearance)
        p.prediction_delay_s = 0.
        self.assertTrue(p._rollout(*args)[2][0])
        p.prediction_delay_s = .3
        self.assertFalse(p._rollout(*args)[2][0])

    def test_prediction_uses_latest_speed_not_delayed_filter(self):
        frame, mission = fixture()
        p = Planner(Config(samples=64, steps=8))
        p.plan(frame, mission)
        frame['time_ns'] += 100000000
        frame['sequence'] += 1
        frame['position_m'][0] += .1
        frame['denoise']['result'].update(time_ns=frame['time_ns'],sequence=frame['sequence'])
        measured = []
        original = p._rollout
        def capture(controls, pose, velocity, *args):
            measured.append(velocity.copy())
            return original(controls, pose, velocity, *args)
        p._rollout = capture
        p.plan(frame, mission)
        np.testing.assert_allclose(measured[0], [1., 0.])
        self.assertLess(p.filtered_velocity[0], .5)

    # 缓存A*路线被新障碍阻断后立即撤销，不能靠旧路线绕过新帧准入。
    def test_cached_astar_is_invalidated_by_new_obstacle(self):
        p = Planner()
        p.astar_path = np.array([[.5, .5], [2.5, .5]])
        safe = np.ones((4, 4), dtype=bool)
        safe[0, 1] = False
        self.assertIsNone(p._cached_astar(np.array([.5, .5]), np.array([2.5, .5]), safe, np.zeros(2), 1., 3.))
        self.assertIsNone(p.astar_path)

    def test_cached_astar_does_not_accumulate_previous_poses(self):
        p = Planner()
        original = np.array([[.5, .5], [2.5, .5], [2.5, 2.5]])
        p.astar_path = original.copy()
        safe = np.ones((40, 40), dtype=bool)
        for x in (.55, .65, .60, .75, .70):
            path = p._cached_astar(np.array([x, .52]), np.array([2.5, 2.5]), safe, np.zeros(2), .1, 3.)
            self.assertIsNotNone(path)
            np.testing.assert_allclose(p.astar_path, original)
            self.assertLessEqual(len(path), len(original)+2)

    # 安全余量只改变路径偏好，不改变同一轨迹的实际足迹碰撞有效性。
    def test_path_margin_is_soft_and_does_not_inflate_collision_footprint(self):
        clearance = np.full((100, 100), .3)
        controls = np.tile([.2, 0.], (1, 16, 1))
        costs = []
        for margin in [0., .1, .4]:
            p = Planner(Config(samples=64, steps=16, radius=.2, margin=margin))
            _, _, valid, _ = p._rollout(controls, np.zeros(2), np.zeros(2), np.array([-5., -5.]), .1, clearance)
            self.assertTrue(valid[0])
            costs.append(p._clearance_cost(np.array([.3]))[0])
        self.assertGreater(costs[2], costs[1])
        self.assertAlmostEqual(costs[0], costs[1])
        p = Planner(Config(samples=64, steps=16, radius=.35, margin=0.))
        self.assertFalse(p._rollout(controls, np.zeros(2), np.zeros(2), np.array([-5., -5.]), .1, clearance)[2][0])

    # 仅落在期望余量带内时仍进入MPPI，不能伪报实际车体已经碰撞。
    def test_inside_preferred_margin_still_runs_mppi(self):
        frame, mission = fixture()
        frame['grid']['data'][43*80+40] = 100
        frame['denoise']['result']['grid'] = copy.deepcopy(frame['grid'])
        frame['denoise']['result']['raw_grid'] = copy.deepcopy(frame['grid'])
        p = Planner(Config(samples=128, steps=16, max_speed=.4, radius=.2, margin=.3, corridor=3.))
        result = p.plan(frame, mission)
        self.assertNotEqual(result['reason'], 'obstacle_overlaps_current_footprint')
        self.assertGreater(result['valid_samples'], 0)
        self.assertTrue(result['trajectory'])

    # 同一条靠障碍轨迹，小足迹可通过、大足迹拒绝；增大间距后的轨迹仍可通过。
    def test_footprint_radius_changes_trajectory_collision_validity(self):
        from scipy.ndimage import distance_transform_edt
        free = np.ones((100, 100), dtype=bool)
        free[65, 50] = False
        clearance = distance_transform_edt(np.pad(free, 1))[1:-1, 1:-1]*.02-.02*np.sqrt(2)/2
        controls = np.tile([.4, 0.], (1, 28, 1))
        def valid(radius, y):
            p = Planner(Config(samples=64, steps=28, max_speed=.4, radius=radius, margin=.01))
            return p._rollout(controls, np.array([-.6, y]), np.zeros(2), np.array([-1., -1.]), .02, clearance)[2][0]
        self.assertTrue(valid(.1, 0.))
        self.assertFalse(valid(.38, 0.))
        self.assertTrue(valid(.38, -.3))

    # 真正JSONL工作进程热更新后仍处于原路线段，不能按新任务从头初始化。
    def test_worker_hot_tuning_preserves_progress_with_same_mission(self):
        import subprocess
        frame, mission = fixture((2., 0.))
        mission['route'] = [[0., 0.], [1., 0.], [2., 0.]]
        mission['config'] = {'samples': 64, 'steps': 16}
        frame['position_m'][0] = 1.2
        first = {'frame': copy.deepcopy(frame), 'mission': copy.deepcopy(mission)}
        mission['config'] = {'samples': 128, 'steps': 28, 'temperature': .8}
        mission['config_revision'] = 1
        frame['position_m'][0] = .8
        frame['sequence'] += 1
        frame['time_ns'] += 100000000
        frame['denoise']['result'].update(sequence=frame['sequence'], time_ns=frame['time_ns'])
        payload = '\n'.join(json.dumps(v) for v in [first, {'frame': frame, 'mission': mission}])+'\n'
        process = subprocess.run([sys.executable, str(Path(__file__).parent/'route_worker.py')], input=payload, text=True, capture_output=True, timeout=10, check=True)
        results = [json.loads(line) for line in process.stdout.splitlines()]
        self.assertEqual([r['segment'] for r in results], [1, 1])
        self.assertEqual(results[1]['config_revision'], 1)
        self.assertEqual(results[1]['config']['samples'], 128)
        self.assertEqual(results[1]['mission_id'], results[0]['mission_id'])

    # 在线改采样时域不重置路线进度、观测速度和任务身份。
    def test_reconfigure_preserves_route_and_resamples_warm_start(self):
        from dataclasses import replace
        p = Planner(Config(samples=64, steps=16))
        p.segment = 2
        p.route_progress = 3.5
        p.identity = ((1,)*16, 0, 1, 'same-mission')
        p.last_time_ns = 1000000000
        p.velocity = np.array([.2, .1])
        p.nominal[:, 0] = np.arange(16)*.01
        updated = p.reconfigure(replace(p.config, samples=128, steps=28, dt=.05, path_weight=8.))
        self.assertEqual(updated.identity, p.identity)
        self.assertEqual(updated.segment, 2)
        self.assertEqual(updated.route_progress, 3.5)
        self.assertEqual(updated.nominal.shape, (28, 2))
        self.assertAlmostEqual(updated.nominal[2, 0], .01)
        np.testing.assert_array_equal(updated.velocity, p.velocity)
        self.assertEqual(updated.config.path_weight, 8.)
        self.assertEqual(updated.noise_factor.shape, (28, 28))

    # 同任务改变配置后，结果回显真实配置版本并使用新的实际采样数量。
    def test_tuned_config_changes_actual_planning_and_echo(self):
        from dataclasses import replace
        frame, mission = fixture()
        p = Planner(Config(samples=64, steps=16))
        p.plan(frame, mission)
        p = p.reconfigure(replace(p.config, samples=128, temperature=.8))
        mission['config_revision'] = 2
        frame['sequence'] += 1
        frame['time_ns'] += 100000000
        frame['denoise']['result'].update(sequence=frame['sequence'], time_ns=frame['time_ns'])
        result = p.plan(frame, mission)
        self.assertEqual(result['mission_id'], mission['id'])
        self.assertEqual(result['config_revision'], 2)
        self.assertEqual(result['total_samples'], 128)
        self.assertEqual(result['config']['temperature'], .8)

    # 完成临时点不能替机器人提前切段，选点方向仍依据实际所在路线段。
    def test_temporary_completion_does_not_advance_physical_segment(self):
        p = Planner()
        route = np.array([[0., 0.], [1., 0.], [1., 2.]])
        p._target(route, np.array([.4, -.25]), 1.5)
        pose = np.array([.6, 0.])
        p.temporary_point = pose.copy()
        new = p._target(route, pose, 1.5)
        self.assertTrue(p.temporary_completed)
        self.assertEqual(p.segment, 0)
        self.assertLess(p.route_progress, 1.)
        self.assertGreater(new[1], 0.)

    # 重选是每帧行为，无需等待旧临时点进入完成范围。
    def test_temporary_point_updates_before_old_point_is_completed(self):
        p = Planner()
        route = np.array([[0., 0.], [5., 0.]])
        first = p._target(route, np.array([0., 0.]), 1.5)
        second = p._target(route, np.array([.2, 0.]), 1.5)
        self.assertFalse(p.temporary_completed)
        self.assertGreater(second[0], first[0]+.1)

    # 转角前前瞻点进入下一段，但路线进度仍按实际位置推进。
    def test_near_corner_target_looks_past_corner(self):
        p = Planner()
        route = np.array([[0., 0.], [1., 0.], [1., 2.]])
        for x in [.7, .85, .95, .99]:
            pose = np.array([x, 0.])
            target = p._target(route, pose, 1.5)
            self.assertEqual(p.segment, 0)
            self.assertGreater(target[1], 0.)
        target = p._target(route, np.array([1., .05]), 1.5)
        self.assertEqual(p.segment, 1)
        self.assertGreater(target[1], .05)

    # 在拐角内侧平滑切入下一段时，不要求经过折线顶点才推进。
    def test_corner_cut_advances_without_visiting_control_point(self):
        p = Planner()
        route = np.array([[0., 0.], [1., 0.], [1., 2.]])
        p._target(route, np.array([.5, 0.]), 1.5)
        p._target(route, np.array([.78, .28]), 1.5)
        self.assertEqual(p.segment, 1)
        self.assertGreater(p.route_progress, 1.)

    # 临时引导点不生成末端零速参考，真正终点仍生成减速参考。
    def test_temporary_point_reference_is_pass_through(self):
        p = Planner()
        path = np.array([[0., 0.], [.3, 0.]])
        through = p._reference(path, .25, stop_at_end=False)
        stopping = p._reference(path, .18, stop_at_end=True)
        self.assertGreater(through[-1, 0], .5)
        self.assertLess(stopping[-1, 0], .05)

    def test_astar_reference_follows_turn_and_stays_within_local_path(self):
        planner = Planner(Config(steps=28, dt=.1, max_speed=3., acceleration=2.))
        path = np.array([[0., 0.], [0., .6], [.6, .6], [.6, .3]])
        reference = planner._reference(path, stop_at_end=False, speed_limit=.6, extrapolate=False)
        positions = np.cumsum(reference * planner.config.dt, axis=0)
        self.assertLess(np.max(planner._path_distance(positions, path)), 1e-8)
        self.assertLessEqual(np.linalg.norm(reference, axis=1).max(), .6 + 1e-8)
        np.testing.assert_allclose(positions[-1], path[-1], atol=1e-8)
        np.testing.assert_allclose(reference[-1], [0., 0.], atol=1e-8)

    # 短前瞻低速仍滚动更新临时点，宽松区不能覆盖全部引导范围。
    def test_short_horizon_target_rolls_before_stopping(self):
        p = Planner(Config(max_speed=.1, steps=16))
        route = np.array([[0., 0.], [2., 0.], [2., 2.]])
        first = p._target(route, np.array([0., 0.]), .25)
        second = p._target(route, np.array([.12, 0.]), .25)
        self.assertGreater(second[0], first[0]+.1)

    # 连续两个转角时临时点必须持续推进，只有原终点附近停稳才完成。
    def test_multiple_bends_keep_planning_until_original_goal(self):
        p = Planner(Config(samples=128, steps=16, max_speed=.4, radius=.1, margin=.01, corridor=3.))
        frame, mission = fixture((2., 1.))
        mission['route'] = [[0., 0.], [1., 0.], [1., 1.], [2., 1.]]
        segments = set()
        for _ in range(180):
            result = p.plan(frame, mission)
            segments.add(p.segment)
            if result['state'] == 'reached':
                break
            self.assertIn(result['state'], ['following_route', 'approaching'])
            if result['reason'] == 'braking_for_goal':
                self.assertLessEqual(result['remaining_distance'], p.config.tolerance)
                self.assertEqual(p.segment, 2)
            else:
                self.assertTrue(result['trajectory'])
            frame['position_m'][:2] = (np.array(frame['position_m'][:2])+np.array(result['command_world'][:2])*.1).tolist()
            frame['sequence'] += 1
            frame['time_ns'] += 100_000_000
            frame['denoise']['result'].update(sequence=frame['sequence'], time_ns=frame['time_ns'])
        self.assertEqual(result['state'], 'reached')
        self.assertEqual(segments, {0, 1, 2})
        self.assertLessEqual(result['remaining_distance'], p.config.tolerance)

    # 近目标即使采到持续高速指令，也应逐渐收速而不是再次冲向精确坐标。
    def test_near_goal_rollout_limits_speed_and_settles(self):
        p = Planner(Config(samples=64, steps=28, radius=.1, margin=.01))
        p.approach_goal = (np.array([.35, 0.]), .18)
        path, commands, valid, _ = p._rollout(np.tile([.8, 0.], (1, 28, 1)), np.zeros(2), np.zeros(2), np.array([-5., -5.]), .1, np.full((100, 100), 5.))
        speed = np.linalg.norm(commands[0], axis=1)
        self.assertTrue(valid[0])
        self.assertLess(speed.max(), .27)
        self.assertLess(speed[-1], speed.max()*.3)
        self.assertLess(np.linalg.norm(path[0, -1]-[.35, 0.]), .18)

    # 目标宽松区不能盖过碰撞约束，即使障碍位于目标容差之内也必须拒绝。
    def test_goal_region_does_not_relax_obstacle_veto(self):
        p = Planner(Config(samples=64, steps=28, radius=.01, margin=.01))
        p.approach_goal = (np.array([.35, 0.]), .18)
        clearance = np.full((100, 100), 5.)
        clearance[:, 52:] = 0.
        _, _, valid, _ = p._rollout(np.tile([.8, 0.], (1, 28, 1)), np.zeros(2), np.zeros(2), np.array([-5., -5.]), .1, clearance)
        self.assertFalse(valid[0])

    # 容差内的几厘米差异没有额外位置收益，容差外仍提供连续的目标吸引。
    def test_goal_region_does_not_reward_centimetre_chasing(self):
        points = np.array([[0., 0.], [.03, .04], [.17, 0.], [.25, 0.]])
        error = Planner._goal_error(points, np.zeros(2), .18)
        np.testing.assert_allclose(error[:3], 0.)
        self.assertAlmostEqual(error[3], .07)

    # 直线中段不应因远离路径端点被误罚，插入顶点不改变几何距离。
    def test_path_distance_is_independent_of_vertex_spacing(self):
        positions = np.array([[[.5, 0.], [1., .04], [1.5, .2]]])
        sparse = np.array([[0., 0.], [2., 0.]])
        dense = np.array([[0., 0.], [.5, 0.], [1., 0.], [2., 0.]])
        expected = np.array([[0., .04, .2]])
        np.testing.assert_allclose(Planner._path_distance(positions, sparse), expected)
        np.testing.assert_allclose(Planner._path_distance(positions, dense), expected)

    # 接近终点的速度参考逐步收小，停靠位置在容差内部，避免停在边缘之外。
    def test_near_goal_reference_slows_before_arrival(self):
        p = Planner()
        far = p._reference(np.array([[0., 0.], [3., 0.]]), .18)
        near = p._reference(np.array([[0., 0.], [.35, 0.]]), .18)
        self.assertLess(np.linalg.norm(near[0]), np.linalg.norm(far[0]))
        self.assertTrue(np.all(np.diff(np.linalg.norm(near, axis=1)) <= 1e-9))
        travel = near.sum(axis=0)*p.config.dt
        self.assertLess(np.linalg.norm(np.array([.35, 0.])-travel), .18)

    # 无障碍近目标缩小实际扰动，已观测障碍靠近路径时仍保留完整绕障探索。
    def test_near_goal_exploration_depends_on_real_obstacles(self):
        from unittest.mock import patch
        c = Config(samples=128, steps=16, radius=.1, margin=.01)
        frame, mission = fixture((.35, 0.))
        p = Planner(c)
        with patch.object(p, '_sample_noise', wraps=p._sample_noise) as sample:
            result = p.plan(frame, mission)
            quiet_scale = sample.call_args.args[1]
        self.assertLess(quiet_scale, .8)
        self.assertTrue(result['sample_trajectories'])
        frame['grid']['data'][43*80+41] = 100
        frame['denoise']['result']['grid'] = copy.deepcopy(frame['grid'])
        frame['denoise']['result']['raw_grid'] = copy.deepcopy(frame['grid'])
        p = Planner(c)
        with patch.object(p, '_sample_noise', wraps=p._sample_noise) as sample:
            p.plan(frame, mission)
            self.assertAlmostEqual(sample.call_args.args[1], 1.)

    # 动态缩小协方差后，重要性修正仍匹配实际高斯分布而非旧尺度。
    def test_conservative_sampling_density_correction(self):
        p = Planner(Config(samples=64, steps=8))
        p.nominal = np.tile([.15, .02], (8, 1))
        reference = np.tile([.2, 0.], (8, 1))
        scale = .3
        noise, correction = p._sample_noise(reference, scale)
        covariance = p.noise_factor@p.noise_factor.T
        sigma = np.array([.8*.35, .8*.25])*scale
        expected = np.zeros(64)
        for axis in range(2):
            expected += p.config.temperature*np.einsum('t,nt->n', np.linalg.solve(covariance*sigma[axis]**2, (p.nominal-reference)[:, axis]), noise[:, :, axis])
        np.testing.assert_allclose(correction, expected, rtol=1e-10, atol=1e-10)

    # 直线上方向相同，选择搜索范围内路线进展最大的点，并随位置更新。
    def test_temporary_route_point_advances_and_updates(self):
        p = Planner()
        route = np.array([[0., 0.], [5., 0.]])
        first = p._target(route, np.array([0., 0.]), 1.5)
        second = p._target(route, np.array([.4, 0.]), 1.5)
        np.testing.assert_allclose(first, [1.5, 0.])
        np.testing.assert_allclose(second, [1.9, 0.])
        self.assertGreater(second[0], p.route_progress)

    # 前瞻沿整条路线跨过顶点，顶点不是需要到达的目标。
    def test_temporary_route_point_looks_past_corner(self):
        p = Planner()
        route = np.array([[0., 0.], [.5, 0.], [.5, 3.]])
        np.testing.assert_allclose(p._target(route, np.array([0., 0.]), 1.5), [.5, 1.])
        # 实际进入下一段才切换方向，不以临时点完成或顶点容差提前切段。
        before = p._target(route, np.array([.48, 0.]), 1.5)
        self.assertEqual(p.segment, 0)
        self.assertGreater(before[1], 1.)
        after = p._target(route, np.array([.5, .05]), 1.5)
        self.assertEqual(p.segment, 1)
        self.assertAlmostEqual(after[0], .5)
        self.assertGreater(after[1], 1.)

    # 终点欧氏距离增大的绕行仍是路线进展；偏离路线时目标仍精确位于路线。
    def test_temporary_point_follows_route_even_away_from_endpoint(self):
        p = Planner()
        route = np.array([[0., 0.], [3., 0.], [3., 2.], [0., 2.]])
        pose = np.array([.3, .4])
        target = p._target(route, pose, 1.5)
        self.assertAlmostEqual(target[1], 0.)
        self.assertGreater(target[0], pose[0])
        self.assertGreater(np.linalg.norm(target-route[-1]), np.linalg.norm(pose-route[-1]))

    # 轻微倒退不回退已通过的路线进度，自交处也不能跳过有序路段。
    def test_temporary_point_keeps_progress_at_retreat_and_crossing(self):
        p = Planner()
        route = np.array([[0., 0.], [3., 0.], [3., 2.], [1., 0.], [0., 2.]])
        p._target(route, np.array([1., 0.]), .5)
        target = p._target(route, np.array([.8, 0.]), .5)
        self.assertAlmostEqual(p.route_progress, 1.)
        self.assertEqual(p.segment, 0)
        np.testing.assert_allclose(target, [1.5, 0.])

    # 重复顶点可跳过，临近终点时保持精确终点且不会越过路线末端。
    def test_temporary_point_handles_duplicates_and_endpoint(self):
        p = Planner()
        route = np.array([[0., 0.], [0., 0.], [2., 0.], [2., 0.]])
        np.testing.assert_allclose(p._target(route, np.array([.3, .2]), 1.), [1.3, 0.])
        np.testing.assert_allclose(p._target(route, np.array([1.95, 0.]), 1.), [2., 0.])

    # 实测超速属于状态：预测其惯性，但发往电控的设定值不能超过限速。
    def test_observed_overspeed_is_not_an_overspeed_command(self):
        p=Planner(Config(samples=64,steps=8,max_speed=.2,radius=.1,margin=.01))
        clearance=np.full((200,200),10.)
        path,commands,valid,_=p._rollout(np.full((1,8,2),.2),np.zeros(2),np.array([1.,0.]),np.array([-10.,-10.]),.1,clearance)
        self.assertLessEqual(np.linalg.norm(commands,axis=2).max(),.200001)
        self.assertGreater(path[0,0,0],commands[0,0,0]*p.config.dt)
        self.assertTrue(valid[0])

    # 同一仿真帧重试不能重复推进暖启动或重新随机改变正在执行的计划。
    def test_duplicate_frame_does_not_advance_optimizer(self):
        frame,mission=fixture();p=Planner(Config(samples=64,steps=8))
        first=p.plan(frame,mission);nominal=p.nominal.copy()
        self.assertEqual(first,p.plan(frame,mission));np.testing.assert_array_equal(nominal,p.nominal)

    # 暖启动移位以秒计算：半个模型步只插值半步，而非丢掉整格。
    def test_warm_start_uses_fractional_simulation_time(self):
        p=Planner(Config(samples=64,steps=8));p.nominal[:,0]=np.arange(8)
        p._shift(.05);self.assertAlmostEqual(p.nominal[0,0],.5)
        self.assertAlmostEqual(p.nominal[3,0],3.5)

    # 低速经过窄区、随后进入开阔区加速并能刹停，不能被全局最小间隙误杀。
    def test_braking_tail_is_checked_at_terminal_location(self):
        p=Planner(Config(samples=64,steps=16,radius=.2,margin=.03))
        clearance=np.full((100,100),2.);clearance[:,:23]=.3
        controls=np.zeros((1,16,2));controls[:,:,0]=.8
        _,_,valid,_=p._rollout(controls,np.zeros(2),np.zeros(2),np.array([-2.,-5.]),.1,clearance)
        self.assertTrue(valid[0])
        # 在末端前方放墙，制动尾部仍必须拒绝；并非取消制动安全检查。
        clearance[:,30:]=0.
        _,_,valid,_=p._rollout(controls,np.zeros(2),np.zeros(2),np.array([-2.,-5.]),.1,clearance)
        self.assertFalse(valid[0])

    # 采样失败是优化恢复，不是已经证明物理通路受阻。
    def test_no_safe_sample_is_optimizer_recovery(self):
        frame,mission=fixture();p=Planner(Config(samples=64,steps=8));original=p._rollout
        def fail(*args):
            output=original(*args);output[2][:]=False;return output
        p._rollout=fail;result=p.plan(frame,mission)
        self.assertEqual(result['state'],'recovering')
        self.assertEqual(result['reason'],'optimizer_no_safe_sample')
        self.assertEqual(result['command_world'],[0.,0.,0.])

    # 未观测前沿即使停留多帧也不是障碍证据，不能误报接近完成或受阻。
    def test_unknown_frontier_does_not_stop_planning(self):
        frame,mission=fixture();frame['position_m'][0]=.55
        support=np.asarray(frame['support_grid']['data']).reshape(80,80)
        support[:,49:]=-1;frame['support_grid']['data']=support.ravel().tolist()
        p=Planner(Config(samples=64,steps=16,radius=.2,margin=.03))
        for _ in range(25):
            result=p.plan(frame,mission)
            self.assertEqual(result['state'],'following_route')
            self.assertGreater(result['valid_samples'],0)
            frame['time_ns']+=100_000_000;frame['sequence']+=1
            frame['denoise']['result'].update(time_ns=frame['time_ns'],sequence=frame['sequence'])

    # 已观测墙体限制当前位置时需要持续确认，不能单帧宣判；未知前沿不参与此判定。
    def test_observed_wall_requires_persistent_stopped_limit(self):
        frame,mission=fixture();frame['position_m'][0]=.6
        for y in range(80):frame['grid']['data'][y*80+50]=100
        frame['denoise']['result']['grid']=copy.deepcopy(frame['grid'])
        frame['denoise']['result']['raw_grid']=copy.deepcopy(frame['grid'])
        p=Planner(Config(samples=64,steps=16,radius=.2,margin=.03))
        for step in range(20):
            result=p.plan(frame,mission)
            if step<15:self.assertEqual(result['state'],'recovering')
            frame['time_ns']+=100_000_000;frame['sequence']+=1
            frame['denoise']['result'].update(time_ns=frame['time_ns'],sequence=frame['sequence'])
        self.assertEqual(result['state'],'approached')
        self.assertGreater(result['remaining_distance'],1.)

    # 已在原始目标并静止时，临时支撑层缺失不能把到达改判为受阻。
    def test_arrival_uses_original_goal_not_candidate_availability(self):
        frame,mission=fixture((1.,0.));frame['position_m'][0]=1.
        frame['support_grid']['data']=[-1]*6400
        self.assertEqual(Planner().plan(frame,mission)['state'],'reached')

    # 局部前瞻与预测范围匹配，低限速时不追逐固定1.5米外的点。
    def test_slow_command_has_horizon_bounded_route_target(self):
        frame,mission=fixture((20.,0.))
        result=Planner(Config(samples=64,steps=16,max_speed=.1)).plan(frame,mission)
        self.assertLessEqual(result['local_goal'][0],.250001)
        self.assertNotIn(result['state'],['approached','reached'])

    # 八邻域路径不得从两个被占据的正交格之间斜穿过去。
    def test_local_connectivity_does_not_cut_diagonal_corners(self):
        distance,_=Planner._reachable(np.array([[True,False],[False,True]]),(0,0))
        self.assertEqual(distance[1,1],-1)

    # 开放直线路线的实际采样应形成向前、平滑的一簇，而非每步乱变方向。
    def test_actual_proposals_are_coherent_in_route_frame(self):
        p=Planner(Config(samples=512,steps=28))
        reference=np.tile([.8,0.],(28,1));p.nominal=reference.copy()
        noise,_=p._sample_noise(reference)
        velocity=reference[None]+noise
        self.assertGreater(np.mean(velocity[:,:,0]>0),.99)
        self.assertLess(np.std(np.diff(noise[:,:,1],axis=1)),.06)
        self.assertGreater(np.std(noise[:,-1,1]),.15)

    # 平滑高斯的重要性修正必须匹配完整协方差逆，不能沿用旧AR(1)公式。
    def test_smooth_gaussian_density_correction_matches_covariance(self):
        p=Planner(Config(samples=64,steps=8));p.nominal=np.tile([.4,.1],(8,1))
        reference=np.tile([.8,0.],(8,1));noise,correction=p._sample_noise(reference)
        covariance=p.noise_factor@p.noise_factor.T
        sigma=[.8*.35,.8*.25]
        expected=np.zeros(64)
        for axis in range(2):
            expected+=p.config.temperature*np.einsum('t,nt->n',np.linalg.solve(covariance*sigma[axis]**2,(p.nominal-reference)[:,axis]),noise[:,:,axis])
        np.testing.assert_allclose(correction,expected,rtol=1e-10,atol=1e-10)

    # 观测窗边缘是未知边界，不能因足迹膨胀把它当成已观测墙体。
    def test_window_edge_is_not_an_observed_obstacle(self):
        frame,mission=fixture((3.95,0.));frame['position_m'][0]=3.6
        p=Planner(Config(samples=64,steps=16,radius=.2,margin=.03))
        for _ in range(20):
            result=p.plan(frame,mission)
            self.assertEqual(result['state'],'waiting_for_observation')
            frame['time_ns']+=100_000_000;frame['sequence']+=1
            frame['denoise']['result'].update(time_ns=frame['time_ns'],sequence=frame['sequence'])

    # 路线走廊只约束中心，不能再膨胀足迹，把2m通道额外缩窄。
    def test_corridor_is_not_inflated_as_physical_obstacle(self):
        frame,mission=fixture((2.,0.));frame['position_m'][1]=.65
        p=Planner(Config(samples=128,steps=16,corridor=2.))
        result=p.plan(frame,mission)
        self.assertNotEqual(result['reason'],'insufficient_observed_footprint')
        self.assertIn(result['state'],['following_route','approaching'])
        self.assertTrue(all(abs(point[1])<=1. for point in result['trajectory']))

    # 已知平地却偏出走廊，应报告路线限制，不能谎称地面不可见。
    def test_outside_corridor_is_not_missing_ground(self):
        frame,mission=fixture((2.,0.));frame['position_m'][1]=1.2
        result=Planner(Config(samples=64,steps=8,corridor=2.)).plan(frame,mission)
        self.assertEqual(result['state'],'recovering')
        self.assertEqual(result['reason'],'outside_route_corridor')
        self.assertGreater(result['constraint_diagnostics']['ground_clearance_m'],.46)

    # 关闭走廊只取消路线边界，实际障碍仍然使当前位置不可通行。
    def test_disabled_corridor_allows_off_route_without_disabling_obstacles(self):
        frame,mission=fixture((2.,0.));frame['position_m'][1]=1.2
        config=Config(samples=64,steps=8,corridor=2.,corridor_enabled=False)
        result=Planner(config).plan(frame,mission)
        self.assertNotEqual(result['reason'],'outside_route_corridor')
        self.assertTrue(result['config']['corridor_enabled'] is False)
        frame['denoise']['result']['grid']['data'][52*80+40]=100
        result=Planner(config).plan(frame,mission)
        self.assertEqual(result['reason'],'obstacle_overlaps_current_footprint')

    # 当前足迹重叠障碍必须报告物理冲突，不得归因于缺少地面点。
    def test_current_obstacle_overlap_has_its_own_reason(self):
        frame,mission=fixture();frame['grid']['data'][40*80+42]=100
        frame['denoise']['result']['grid']=copy.deepcopy(frame['grid'])
        frame['denoise']['result']['raw_grid']=copy.deepcopy(frame['grid'])
        result=Planner(Config(samples=64,steps=8)).plan(frame,mission)
        self.assertEqual(result['reason'],'obstacle_overlaps_current_footprint')
        self.assertEqual(result['state'],'recovering')

    # 实际独立工作进程能返回规划；取消任务后不能复用仍在完成的旧轨迹。
    def test_real_dispatch_and_cancellation(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'mission.json'
            frame, mission = fixture()
            mission.update(enabled=True, config={'samples':128, 'steps':16})
            path.write_text(json.dumps(mission))
            dispatch = RouteDispatch(path)
            try:
                deadline = time.monotonic()+5
                result = None
                while time.monotonic() < deadline:
                    result = dispatch.update(frame)
                    if result['state'] != 'planning': break
                    time.sleep(.02)
                self.assertIn(result['state'], ['following_route','approaching'])
                path.write_text(json.dumps({'enabled':False}))
                self.assertEqual(dispatch.update(frame)['state'], 'idle')
                time.sleep(.05)
                self.assertEqual(dispatch.update(frame)['state'], 'idle')
            finally:
                dispatch.close()
            self.assertFalse(dispatch.thread.is_alive())

    # 开放道路在真实滚动优化闭环中接近并到达目标，速度和加速度受限。
    def test_open_route_closed_loop(self):
        planner = Planner(Config(samples=128, steps=16, radius=.2, margin=.03, corridor=3.))
        frame, mission = fixture((1., 0.))
        previous = np.zeros(2)
        physical_velocity = np.zeros(2)
        for step in range(120):
            result = planner.plan(frame, mission)
            if result['state'] == 'reached':
                break
            velocity = np.array(result['command_world'][:2])
            self.assertLessEqual(np.linalg.norm(velocity), .800001)
            self.assertLessEqual(np.linalg.norm(velocity-previous), .100001)
            delta, physical_velocity = motion_step(physical_velocity, velocity, planner.config.acceleration, .1)
            frame['position_m'][:2] = (np.array(frame['position_m'][:2])+delta).tolist()
            previous = velocity
            frame['sequence'] += 1
            frame['time_ns'] += 100_000_000
            frame['denoise']['result'].update(sequence=frame['sequence'], time_ns=frame['time_ns'])
        self.assertEqual(result['state'], 'reached', result['reason'])

    # 同一直线增加中间控制点，闭环在控制点附近仍能保持前进并最终停车。
    def test_intermediate_control_points_do_not_require_stopping(self):
        planner = Planner(Config(samples=128, steps=16, radius=.2, margin=.03, corridor=3.))
        frame, mission = fixture((2.8, 0.))
        mission['route'] = [[0., 0.], [.7, 0.], [1.4, 0.], [2.1, 0.], [2.8, 0.]]
        physical_velocity = np.zeros(2)
        near = {point: [] for point in (.7, 1.4, 2.1)}
        for _ in range(150):
            result = planner.plan(frame, mission)
            if result['state'] == 'reached':
                break
            self.assertEqual(result['state'], 'following_route', result['reason'])
            position = frame['position_m'][0]
            for point in near:
                if abs(position-point) < .1:
                    near[point].append(float(np.linalg.norm(physical_velocity)))
            delta, physical_velocity = motion_step(physical_velocity, result['command_world'][:2], planner.config.acceleration, .1)
            frame['position_m'][:2] = (np.array(frame['position_m'][:2])+delta).tolist()
            frame['sequence'] += 1
            frame['time_ns'] += 100_000_000
            frame['denoise']['result'].update(sequence=frame['sequence'], time_ns=frame['time_ns'])
        self.assertEqual(result['state'], 'reached')
        for samples in near.values():
            self.assertTrue(samples)
            self.assertGreater(min(samples), .2)

    # 隔墙目标只能选择机器人这一侧的局部接近点。
    def test_wall_substitute_stays_in_connected_component(self):
        frame, mission = fixture()
        for y in range(80):
            frame['grid']['data'][y*80+50] = 100
        pair = frame['denoise']['result']
        pair['grid'] = copy.deepcopy(frame['grid']); pair['raw_grid'] = copy.deepcopy(frame['grid'])
        result = Planner(Config(samples=128, steps=16, radius=.2, margin=.03)).plan(frame, mission)
        self.assertIsNotNone(result['effective_goal'])
        self.assertLess(result['effective_goal'][0], .8)
        self.assertNotEqual(result['state'], 'reached')
        for trajectory in [result['trajectory'], *[p for p,ok in zip(result['sample_trajectories'],result['sample_validity']) if ok]]:
            self.assertTrue(all(point[0] < .8 for point in trajectory))

    # 封闭目标的滚动闭环应停在局部接近位置，不能把它报告成原目标到达。
    def test_closed_loop_approaches_blocked_goal(self):
        frame, mission = fixture()
        for y in range(80): frame['grid']['data'][y*80+50] = 100
        frame['denoise']['result']['grid'] = copy.deepcopy(frame['grid'])
        frame['denoise']['result']['raw_grid'] = copy.deepcopy(frame['grid'])
        planner = Planner(Config(samples=256, steps=20, radius=.2, margin=.03, corridor=3.))
        physical_velocity = np.zeros(2)
        for _ in range(120):
            result = planner.plan(frame, mission)
            if result['state'] == 'approached': break
            velocity = np.asarray(result['command_world'][:2])
            delta, physical_velocity = motion_step(physical_velocity, velocity, planner.config.acceleration, .1)
            frame['position_m'][:2] = (np.array(frame['position_m'][:2])+delta).tolist()
            frame['sequence'] += 1;frame['time_ns'] += 100_000_000
            frame['denoise']['result'].update(sequence=frame['sequence'],time_ns=frame['time_ns'])
        self.assertEqual(result['state'], 'approached', result['reason'])
        self.assertLess(frame['position_m'][0], .8)
        self.assertGreater(result['remaining_distance'], 1.)

    # 用户指定未知地面不构成禁行条件；仍执行MPPI与已观测障碍碰撞检查。
    def test_unknown_support_does_not_stop(self):
        frame, mission = fixture()
        frame['support_grid']['data'] = [-1]*6400
        result = Planner().plan(frame, mission)
        self.assertEqual(result['state'], 'following_route')
        self.assertGreater(result['valid_samples'], 0)
        self.assertTrue(result['trajectory'])

    def test_missing_support_uses_obstacle_window(self):
        frame, mission = fixture()
        del frame['support_grid']
        result = Planner().plan(frame, mission)
        self.assertEqual(result['state'], 'following_route')
        self.assertGreater(result['valid_samples'], 0)

    def test_unknown_ground_keeps_observed_obstacle_collision(self):
        frame, mission = fixture()
        frame['support_grid']['data'] = [-1]*6400
        frame['grid']['data'][40*80+40] = 100
        frame['denoise']['result']['grid'] = copy.deepcopy(frame['grid'])
        result = Planner().plan(frame, mission)
        self.assertEqual(result['reason'], 'obstacle_overlaps_current_footprint')
        self.assertEqual(result['command_world'], [0., 0., 0.])

    # 远目标局部前沿停止不能被报告为已完成局部接近。
    def test_window_boundary_does_not_complete_distant_goal(self):
        frame, mission = fixture((20., 0.))
        result = Planner(Config(samples=128, steps=16)).plan(frame, mission)
        self.assertNotIn(result['state'], ['reached', 'approached'])
        self.assertLessEqual(result['local_goal'][0], 1.50001)

    # 失去定位会话时立即撤销控制；旧模型身份或过期结果均不能规划。
    def test_session_and_model_freshness(self):
        frame, mission = fixture()
        planner = Planner()
        frame['source_epoch'] = 2
        self.assertEqual(planner.plan(frame, mission)['state'], 'localization_lost')
        frame['source_epoch'] = 1
        frame['denoise']['result']['time_ns'] -= 400_000_000
        result = planner.plan(frame, mission)
        self.assertEqual(result['command_world'], [0., 0., 0.])
        self.assertEqual(result['reason'], 'waiting_for_fresh_denoised_obstacles')

    # 左右两条安全样本的平均轨迹也必须独立碰撞检测。
    def test_weighted_rollout_collision_is_vetoed(self):
        frame, mission = fixture()
        planner = Planner(Config(samples=128, steps=16, radius=.2, margin=.03))
        original = planner._rollout
        calls = []
        def rollout(controls, *args):
            output = original(controls, *args)
            calls.append(len(controls))
            if len(controls) == 1:
                output[2][:] = False
            return output
        planner._rollout = rollout
        result = planner.plan(frame, mission)
        self.assertEqual(calls, [128, 1, 128, 1, 1])
        self.assertEqual(result['reason'], 'weighted_trajectory_failed_collision_check')
        self.assertEqual(result['command_world'], [0., 0., 0.])

    # 路线先向上绕行时，不能直接追逐右侧最终目标而跳过路线段。
    def test_route_bend_is_followed_before_final_goal(self):
        frame, mission = fixture()
        mission['route'] = [[0., 0.], [0., 2.], [2., 2.], [2., 0.]]
        result = Planner(Config(samples=128, steps=16)).plan(frame, mission)
        self.assertAlmostEqual(result['local_goal'][0], 0.)
        self.assertGreater(result['local_goal'][1], .5)
        self.assertLessEqual(result['local_goal'][1], .900001)
        self.assertEqual(result['segment'], 0)


if __name__ == '__main__':
    unittest.main()
