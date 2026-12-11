"""SAC adapter invariants; these tests do not certify sim-to-sim navigation."""
import copy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from route_mppi import Config
from route_dispatch import RouteDispatch
from route_sac import Policy, SACPlanner, SAMPLING, lidar_sectors
from test_route_mppi import fixture


class ConstantPolicy:
    sha256 = 'test-policy'

    def predict(self, observation):
        self.observation = observation
        return np.array([.3, .2, 1.])


def inputs():
    frame, mission = fixture()
    frame['orientation_xyzw'] = [0., 0., 0., 1.]
    return frame, mission


def advance(frame):
    frame['time_ns'] += 100000000
    frame['sequence'] += 1
    frame['denoise']['result']['time_ns'] = frame['time_ns']
    frame['denoise']['result']['sequence'] = frame['sequence']


class Tests(unittest.TestCase):
    # 走廊开关只控制路线边界；SAC动作不再被额外几何复查否决。
    def test_corridor_toggle_disables_only_route_boundary(self):
        f, m = inputs()
        f['position_m'][1] = 1.5
        enabled = SACPlanner(Config(corridor=2), policy=ConstantPolicy()).plan(f, m)
        disabled = SACPlanner(Config(corridor=2, corridor_enabled=False), policy=ConstantPolicy()).plan(f, m)
        self.assertEqual(enabled['reason'], 'sac_command_outside_corridor')
        self.assertEqual(disabled['state'], 'following_route')
        f['sequence'] += 1
        f['grid']['data'][55*80+40] = 100
        policy = SACPlanner(Config(corridor_enabled=False), policy=ConstantPolicy()).plan(f, m)
        self.assertEqual(policy['reason'], 'sac_policy_ready')

    # 每个用户路点都是固定模型目标；未完成前不能跳到终点或下一段。
    def test_waypoints_are_visited_in_order_without_rolling_targets(self):
        f, m = inputs()
        m['route'] = [[0., 0.], [0., 3.], [2., 0.]]
        policy = ConstantPolicy()
        p = SACPlanner(Config(corridor_enabled=False, lookahead=.5), policy=policy)
        p._target = lambda *args: self.fail('SAC must not select rolling targets')
        r = p.plan(f, m)
        self.assertEqual(r['goal'], [2., 0.])
        self.assertEqual(r['controller_goal'], [0., 3.])
        np.testing.assert_allclose(policy.observation[10:12], [3., math.pi/2])
        # Even at the final point, an unvisited waypoint must not be skipped.
        advance(f)
        f['position_m'][:2] = [2., 0.]
        r = p.plan(f, m)
        self.assertNotEqual(r['state'], 'reached')
        self.assertEqual(r['controller_goal'], [0., 3.])
        advance(f)
        f['position_m'][:2] = [0., 2.9]
        r = p.plan(f, m)
        self.assertEqual(r['controller_goal'], [2., 0.])
        self.assertNotEqual(r['state'], 'reached')
        advance(f)
        f['position_m'][:2] = [2., 0.]
        self.assertEqual(p.plan(f, m)['state'], 'reached')

    def test_first_authored_waypoint_is_not_assumed_to_be_robot_position(self):
        f, m = inputs()
        m['route'] = [[0., 1.], [2., 0.]]
        p = SACPlanner(Config(corridor_enabled=False), policy=ConstantPolicy())
        r = p.plan(f, m)
        self.assertEqual(r['controller_goal'], [0., 1.])
        self.assertEqual(r['waypoint_index'], 0)
        self.assertAlmostEqual(r['remaining_distance'], 1.+math.sqrt(5.))

    def test_current_waypoint_distance_is_clipped_to_original_policy_range(self):
        f, m = inputs()
        m['route'] = [[0., 0.], [12., 5.], [2., 0.]]
        policy = ConstantPolicy()
        SACPlanner(Config(corridor_enabled=False), policy=policy).plan(f, m)
        np.testing.assert_allclose(policy.observation[10:12], [10., math.atan2(5., 12.)])

    def test_near_current_waypoint_brakes_and_then_switches_without_finishing(self):
        f, m = inputs()
        m['route'] = [[0., 0.], [.181, 0.], [0., 3.]]
        f['applied_command_world'] = [.3, .2]
        p = SACPlanner(Config(corridor_enabled=False, acceleration=.1, tolerance=.18), policy=ConstantPolicy())
        r = p.plan(f, m)
        self.assertLess(np.linalg.norm(r['command_world'][:2]), math.hypot(.3, .2))
        advance(f)
        f['position_m'][:2] = [.181, 0.]
        r = p.plan(f, m)
        self.assertEqual(r['controller_goal'], [0., 3.])
        self.assertNotEqual(r['state'], 'reached')
        advance(f)
        f['position_m'][:2] = [0., 3.]
        f['measured_velocity_world'] = [.2, 0.]
        r = p.plan(f, m)
        self.assertEqual(r['reason'], 'braking_for_goal')
        self.assertEqual(r['command_world'], [0., 0., 0.])

    def test_duplicate_waypoints_and_hot_tuning_preserve_progress(self):
        f, m = inputs()
        m['route'] = [[0., 0.], [0., 0.], [0., 2.], [1., 2.]]
        p = SACPlanner(Config(corridor_enabled=False), policy=ConstantPolicy())
        self.assertEqual(p.plan(f, m)['waypoint_index'], 2)
        p.reconfigure(Config(corridor_enabled=False, max_speed=.4))
        self.assertEqual(p.waypoint_index, 2)
        advance(f)
        self.assertEqual(p.plan(f, m)['controller_goal'], [0., 2.])
        m = {**m, 'id': 'new-mission', 'route': [[1., 0.], [2., 0.]]}
        advance(f)
        self.assertEqual(p.plan(f, m)['controller_goal'], [1., 0.])

    # 空闲场景发布新模型训练约束供UI初始化，不创建任务或下发速度。
    def test_posttrained_model_idle_defaults_do_not_start_motion(self):
        f, _ = inputs()
        model = Path(__file__).resolve().parents[1]/'models/sac-sentry-3mps/actor.npz'
        with tempfile.TemporaryDirectory() as directory:
            dispatcher = RouteDispatch(Path(directory)/'missing-mission.json', controller='sac', model=model)
            try:
                result = dispatcher.update(f)
                self.assertEqual(result['state'], 'idle')
                self.assertEqual(result['command_world'], [0., 0., 0.])
                self.assertEqual([result['config'][k] for k in ['max_speed', 'acceleration', 'radius', 'tolerance']], [3., 2., .312, .3])
                self.assertIsNone(dispatcher.process)
            finally:
                dispatcher.close()

    # 固定导出的真实actor有界、确定，不执行checkpoint中的Python元数据。
    def test_frozen_actor_is_deterministic_and_bounded(self):
        p = Policy()
        observation = [2.]*10+[1.5, .4, .1, -.1, .2, math.sqrt(.02)]
        a = p.predict(observation)
        np.testing.assert_array_equal(a, p.predict(observation))
        self.assertTrue(np.all(np.abs(a) <= [.75, .75, 1.5]))
        with self.assertRaises(ValueError):
            p.predict([float('nan')]*16)

    # 新训练模型的动作单位来自manifest，不能继续按原模型.75写死。
    def test_action_scale_is_taken_from_model_manifest(self):
        p = Policy()
        observation = [2.]*10+[1.5, .4, .1, -.1, .2, math.sqrt(.02)]
        original = p.predict(observation)
        root = Path(__file__).resolve().parents[1]/'models/sac-mecanum'
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)
            (target/'actor.npz').write_bytes((root/'actor.npz').read_bytes())
            manifest = json.loads((root/'manifest.json').read_text())
            manifest['action_scale'] = [3., 3., 1.5]
            (target/'manifest.json').write_text(json.dumps(manifest))
            np.testing.assert_allclose(Policy(target/'actor.npz').predict(observation), original*[4., 4., 1.])
            manifest['action_scale'] = [3., -1., 1.5]
            (target/'manifest.json').write_text(json.dumps(manifest))
            with self.assertRaisesRegex(ValueError, 'action scale'):
                Policy(target/'actor.npz')

    # 禁止篡改部署模型后仍加载，即便文件可以被NumPy打开。
    def test_actor_checksum_mismatch_is_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root/'actor.npz').write_bytes(b'broken')
            (root/'manifest.json').write_text(json.dumps({'actor_sha256': 'wrong', 'algorithm': 'SAC'}))
            with self.assertRaisesRegex(ValueError, 'checksum'):
                Policy(root/'actor.npz')

    # 扇区顺序遵循上游[-pi,pi)，旋转观测必须把同一堵墙转到相应扇区。
    def test_virtual_scan_sector_order_and_rotation(self):
        f, _ = inputs()
        grid = copy.deepcopy(f['grid'])
        for y in range(80):
            grid['data'][y*80+50] = 100  # x in [1,1.1]
        front = lidar_sectors([grid], [0., 0.], 0.)
        right = lidar_sectors([grid], [0., 0.], math.pi/2)
        self.assertIn(int(front.argmin()), [4, 5])
        self.assertIn(int(right.argmin()), [2, 3])
        self.assertAlmostEqual(float(front.min()), 1.1, delta=.1)
        self.assertEqual(float(front[0]), 10.)

    # 未知地面不能重新引入用户已要求移除的禁行条件。
    def test_unknown_is_absent_hit_not_an_obstacle(self):
        f, _ = inputs()
        f['grid']['data'] = [-1]*6400
        np.testing.assert_array_equal(lidar_sectors([f['grid']], [0, 0], 0), [10]*10)

    # 模型角速度只旋转虚拟坐标，世界速度随之旋转，未伪造原生角速度。
    def test_policy_turn_rotates_virtual_frame_and_world_translation(self):
        f, m = inputs()
        policy = ConstantPolicy()
        p = SACPlanner(Config(acceleration=3), policy=policy)
        first = p.plan(f, m)
        advance(f)
        f['applied_policy_turn_rate'] = 1.
        f['applied_command_world'] = first['command_world'][:2]
        second = p.plan(f, m)
        self.assertAlmostEqual(p.virtual_yaw, .1)
        self.assertGreater(second['command_world'][1], first['command_world'][1])
        self.assertEqual(second['command_world'][2], 0.)
        np.testing.assert_allclose(policy.observation[12:14],
                                   np.array(first['command_world'][:2]))

    # 上游prev_action保留发布时的机体系数值，不能随下一帧朝向重新旋转。
    def test_previous_command_preserves_publication_frame(self):
        f, m = inputs()
        policy = ConstantPolicy()
        p = SACPlanner(policy=policy)
        p.plan(f, m)
        advance(f)
        f['applied_command_world'] = [.4, 0.]
        f['applied_policy_turn_rate'] = 1.
        f['applied_policy_command'] = [.4, 0., 1.]
        p.plan(f, m)
        np.testing.assert_allclose(policy.observation[12:], [.4, 0., 1., .4])

    # dispatcher反馈发布时的策略坐标指令；取消必须清零该历史，不能反馈原始网络动作。
    def test_dispatch_feedback_keeps_published_body_command_and_clears_on_cancel(self):
        f, m = inputs()
        m.update(enabled=True, config=vars(Config()))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'mission.json'
            path.write_text(json.dumps(m))
            dispatcher = RouteDispatch(path, controller='sac')
            dispatcher.close()  # Drive publication synchronously, without a child worker.
            try:
                dispatcher.update(f)
                plan = {'mission_id': m['id'], 'generation': f['generation'], 'source_epoch': f['source_epoch'],
                        'resets': 0, 'time_ns': f['time_ns'], 'state': 'following_route',
                        'command_world': [.1, .2, 0.], 'policy_command_body': [.2, -.1, .3], 'policy_turn_rate': .3}
                dispatcher.completed = (plan, time.monotonic())
                dispatcher.update(f)
                advance(f)
                dispatcher.update(f)
                task = dispatcher.pending.get_nowait()
                self.assertEqual(task['frame']['applied_policy_command'], [.2, -.1, .3])
                self.assertEqual(task['frame']['applied_command_world'], [.1, .2])
                m['enabled'] = False
                path.write_text(json.dumps(m))
                dispatcher.update(f)
                np.testing.assert_array_equal(dispatcher.last_policy_command, [0., 0., 0.])
            finally:
                dispatcher.close()

    # 真实底盘朝向在初始化后变化不会打断策略自洽的虚拟坐标系。
    def test_physical_yaw_does_not_overwrite_integrated_virtual_yaw(self):
        f, m = inputs()
        p = SACPlanner(policy=ConstantPolicy())
        p.plan(f, m)
        advance(f)
        f['orientation_xyzw'] = [0, 0, 1., 0]
        f['applied_policy_turn_rate'] = 0.
        r = p.plan(f, m)
        self.assertEqual(p.virtual_yaw, 0.)
        self.assertGreater(r['command_world'][0], 0.)

    # 倒装MID360的安装旋转只在初始化姿态时补偿一次。
    def test_inverted_lidar_initial_frame(self):
        f, m = inputs()
        f['orientation_xyzw'] = [1., 0, 0, 0]
        p = SACPlanner(mount_rotation=[math.pi, 0, 0], policy=ConstantPolicy())
        p.plan(f, m)
        self.assertAlmostEqual(p.virtual_yaw, 0.)

    # 无新鲜去噪观测时不得用旧图或模型速度继续运动。
    def test_stale_denoise_withdraws_command(self):
        f, m = inputs()
        f['denoise']['result']['time_ns'] -= 400000000
        r = SACPlanner(policy=ConstantPolicy()).plan(f, m)
        self.assertEqual(r['reason'], 'waiting_for_fresh_denoised_obstacles')
        self.assertEqual(r['command_world'], [0, 0, 0])
        f['denoise'] = None
        r = SACPlanner(policy=ConstantPolicy()).plan(f, m)
        self.assertEqual(r['state'], 'waiting_for_observation')

    # 原始命中仍进入模型观测，但不能在推理后另行把模型指令归零。
    def test_latest_raw_hit_is_observed_without_rejecting_policy(self):
        f, m = inputs()
        f['sequence'] += 1
        f['grid']['data'][40*80+42] = 100
        r = SACPlanner(Config(radius=.38), policy=ConstantPolicy()).plan(f, m)
        self.assertEqual(r['reason'], 'sac_policy_ready')
        self.assertGreater(np.linalg.norm(r['command_world'][:2]), 0.)
        self.assertLess(min(r['policy_observation'][:10]), .5)
        self.assertEqual(r['policy_turn_rate'], 1.)

    # 发布端同样不能重新否决SAC；MPPI原有发布复查保持有效。
    def test_dispatch_collision_recheck_applies_only_to_mppi(self):
        for controller in ['sac', 'mppi']:
            with self.subTest(controller=controller), tempfile.TemporaryDirectory() as directory:
                f, m = inputs()
                f['sequence'] += 1
                f['grid']['data'][40*80+40] = 100
                m.update(enabled=True, config=vars(Config()))
                path = Path(directory)/'mission.json'
                path.write_text(json.dumps(m))
                dispatcher = RouteDispatch(path, controller=controller)
                dispatcher.close()
                dispatcher.update(f)
                plan = {'mission_id': m['id'], 'generation': f['generation'], 'source_epoch': f['source_epoch'],
                        'resets': 0, 'time_ns': f['time_ns'], 'state': 'following_route',
                        'command_world': [.1, .2, 0.]}
                dispatcher.completed = (plan, time.monotonic())
                result = dispatcher.update(f)
                if controller == 'sac':
                    self.assertEqual(result['command_world'], [.1, .2, 0.])
                    np.testing.assert_array_equal(dispatcher.last_command, [.1, .2])
                else:
                    self.assertEqual(result['reason'], 'latest_observation_rejects_command')
                    self.assertEqual(result['command_world'], [0., 0., 0.])

    # 过期定位会话、已到达终点均撤回运动，重复帧不重复积分。
    def test_session_arrival_and_duplicate_frame(self):
        f, m = inputs()
        p = SACPlanner(policy=ConstantPolicy())
        first = p.plan(f, m)
        self.assertEqual(first, p.plan(f, m))
        advance(f)
        f['position_m'][:2] = m['route'][-1]
        self.assertEqual(p.plan(f, m)['state'], 'reached')
        f['resets'] += 1
        self.assertEqual(p.plan(f, m)['state'], 'localization_lost')

    # 热更新只改共用约束，保留原任务的虚拟朝向与路线进度。
    def test_reconfigure_keeps_frame_and_route_progress(self):
        f, m = inputs()
        p = SACPlanner(policy=ConstantPolicy())
        p.plan(f, m)
        p.virtual_yaw = .7
        p.route_progress = .5
        self.assertIs(p.reconfigure(Config(max_speed=.4)), p)
        self.assertEqual((p.virtual_yaw, p.route_progress), (.7, .5))

    # 真实JSONL进程必须加载SAC权重并返回身份，不能悄悄跑MPPI。
    def test_real_worker_loads_frozen_policy(self):
        f, m = inputs()
        r = subprocess.run([sys.executable, str(Path(__file__).with_name('route_worker.py')), '--controller', 'sac'],
                           input=json.dumps({'frame': f, 'mission': m})+'\n', text=True, capture_output=True, timeout=10, check=True)
        result = json.loads(r.stdout)
        self.assertEqual(result['sampling'], SAMPLING)
        self.assertEqual(result['mission_id'], m['id'])
        self.assertEqual(len(result['policy_observation']), 16)
        self.assertEqual(result['sample_trajectories'], [])


if __name__ == '__main__':
    unittest.main()
