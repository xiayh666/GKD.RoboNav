import math
import tempfile
import unittest
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from gymnasium.utils.env_checker import check_env
from sac_training.environment import ArenaEnv, World


class Tests(unittest.TestCase):
    # 短墙、有限物体与入口/出口必须是真实几何，不能继续生成封闭长通道。
    def test_finite_passages_are_open_and_body_clear(self):
        from sac_training.behavior import passage_case
        for family in ['short_passage','partial_wall','wall_object']:
            for seed in range(24):
                case = passage_case(np.random.default_rng(seed),family=family)
                world = World(**case['world'])
                line = np.array(case['centerline'])
                self.assertGreater(world.swept_clearance(line[0],line[-1]),.312)
                self.assertGreater(world.clearance(np.array(case['start'])),.312)
                self.assertLessEqual(len(case['world']['boxes']),2)
                self.assertEqual(len(case['route']),3)  # Entry, exit, final open-space goal.
                env = ArenaEnv(case=case,randomize=False,behavior=True)
                observation,_ = env.reset(seed=seed)
                self.assertEqual(observation.shape,(16,))
                self.assertTrue(np.isfinite(env.step([0.,0.,0.])[1]))

    # 空地目标覆盖近远距离和任意朝向，没有内部墙或伪造中线塑形。
    def test_open_goal_has_no_internal_obstacles_or_center_penalty(self):
        from sac_training.behavior import passage_case, corridor_case, BASE_FAMILIES, PASSAGE_FAMILIES
        distances = []
        for seed in range(48):
            case = passage_case(np.random.default_rng(seed),family='open_goal')
            self.assertEqual(case['world'],{})
            self.assertNotIn('centerline',case)
            distances.append(np.linalg.norm(np.array(case['route'][0])-case['start']))
            env = ArenaEnv(case=case,behavior=True)
            env.reset(seed=seed)
            _,_,_,_,info=env.step([0.,0.,0.])
            self.assertNotIn('mean_center_offset_m',info)
        self.assertLess(min(distances),1.)
        self.assertGreater(max(distances),7.)
        rng=np.random.default_rng(73)
        families={corridor_case(rng,expanded=True)['name'] for _ in range(140)}
        self.assertEqual(families,set(BASE_FAMILIES+PASSAGE_FAMILIES))

    # 保留训练只锚定已记录的父模型动作，不加载pickle或另加线上控制器。
    def test_retention_actions_and_optimizer(self):
        from stable_baselines3 import SAC
        from sac_training.retention import Retention
        import torch
        torch.set_num_threads(2)
        model=SAC('MlpPolicy',ArenaEnv(),buffer_size=16,device='cpu',seed=19,
                  policy_kwargs={'net_arch':[256,256]})
        observations=np.zeros((16,16),dtype=np.float32)
        with torch.no_grad(): actions=model.actor(torch.as_tensor(observations),deterministic=True).numpy()
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'anchors.npz'
            np.savez(path,observations=observations,actions=actions)
            anchors=Retention(path,1)
            self.assertLess(anchors.step(model),1e-10)
            with torch.no_grad(): model.actor.mu.bias.add_(.2)
            before=anchors.step(model)
            self.assertGreater(before,0.)
            self.assertLess(anchors.step(model),before)

    # 带速度的转角初态必须可在最差随机加速度下刹住，并正确反馈上一发布帧。
    def test_incoming_corner_states_are_recoverable_and_keep_history(self):
        from sac_training.behavior import corridor_case
        from sac_training.environment import rotation
        count = 0
        for seed in range(24):
            case = corridor_case(np.random.default_rng(seed),family='center_turn',incoming=True)
            if 'initial_velocity_world' not in case:
                continue
            count += 1
            env = ArenaEnv(case=case,randomize=False,behavior=True)
            observation, _ = env.reset(seed=seed)
            speed = np.linalg.norm(env.velocity)
            end = env.position+env.velocity*(.15+speed/3)
            self.assertGreater(env.world.swept_clearance(env.position,end),.352)
            expected = rotation(env.yaw-case['initial_policy_turn_rate']*.1).T@env.command
            np.testing.assert_allclose(observation[12:14],expected,atol=1e-6)
            self.assertEqual(env.index,case['initial_waypoint_index'])
        self.assertGreater(count,0)

    # 专项塑形仅应用于通道，通用障碍任务应保持v3的原始奖励以防遗忘。
    def test_generic_task_keeps_original_reward(self):
        case = {'start':[0.,0.], 'route':[[3.,0.]], 'world':{'boxes':[[.6,-1.,.8,1.]]}}
        original = ArenaEnv(case=case, randomize=False)
        special = ArenaEnv(case=case, randomize=False, behavior=True)
        original.reset(seed=1)
        special.reset(seed=1)
        for _ in range(5):
            a = original.step([1.,0.,0.])
            b = special.step([1.,0.,0.])
            self.assertEqual(a[1], b[1])
            np.testing.assert_array_equal(a[0], b[0])

    # 中线奖励对左右偏离对称；不能靠向某侧才获得更高奖励。
    def test_center_shaping_is_symmetric_and_prefers_middle(self):
        from sac_training.behavior import corridor_boxes, shaping
        line = [[-5., 0.], [5., 0.]]
        world = World(boxes=corridor_boxes(line, .55))
        costs = [shaping(world, np.array([0., y]), np.zeros(2), .312, 2., .1, line, .55)['cost'] for y in [0., -.1, .1]]
        self.assertEqual(costs[0], 0.)
        self.assertAlmostEqual(costs[1], costs[2])
        self.assertGreater(costs[1], costs[0])

    # 高速平行侧墙无需制动；同样速度朝墙运动必须被风险奖励区分。
    def test_braking_risk_distinguishes_parallel_motion_and_wall_approach(self):
        from sac_training.behavior import corridor_boxes, shaping
        world = World(boxes=corridor_boxes([[-5., 0.], [5., 0.]], .55))
        parallel = shaping(world, np.zeros(2), np.array([3., 0.]), .312, 2., .1)
        approach = shaping(world, np.zeros(2), np.array([0., 3.]), .312, 2., .1)
        self.assertEqual(parallel['braking_risk'], 0.)
        self.assertGreater(approach['braking_risk'], 0.)

    # L形/连续转角按自由空间并集构造，中线与起终点必须容得下真实车体。
    def test_random_corridors_have_valid_body_clearance(self):
        from sac_training.behavior import corridor_case
        for family in ['center_straight', 'center_turn', 'center_zigzag']:
            for seed in range(12):
                case = corridor_case(np.random.default_rng(seed), family=family)
                world = World(**case['world'])
                self.assertGreater(world.clearance(np.asarray(case['start'])), .312)
                for a,b in zip(case['centerline'][:-1], case['centerline'][1:]):
                    self.assertGreater(world.swept_clearance(np.asarray(a), np.asarray(b)), .312)

    # 专项奖励不改变线上观测维数，且新随机任务可确定性复现。
    def test_behavior_training_preserves_observation_contract(self):
        check_env(ArenaEnv(behavior=True), skip_render_check=True)

    # 薄墙和圆柱之间的整步扫掠不能只检查末端而穿透。
    def test_sweep_detects_thin_obstacles(self):
        world = World(boxes=[[-.01, -1., .01, 1.]])
        self.assertLessEqual(world.swept_clearance(np.array([-2., 0.]), np.array([2., 0.])), 0.)
        circle = World(circles=[[0., 0., .2]])
        self.assertAlmostEqual(circle.swept_clearance(np.array([-2., .5]), np.array([2., .5])), .3)
        self.assertAlmostEqual(world.clearance(np.array([.31, 0.])), .3)

    # 正确半径在碰撞体接触时终止，不能用激光的中心距离.17代替。
    def test_actual_body_radius_controls_collision(self):
        case = {'start': [0., 0.], 'route': [[3., 0.]], 'world': {'boxes': [[.3, -1., .4, 1.]]}}
        env = ArenaEnv(radius=.312, case=case, randomize=False)
        env.reset(seed=1)
        _, _, terminated, _, info = env.step([0., 0., 0.])
        self.assertTrue(terminated)
        self.assertTrue(info['collision'])

    # 命令/实际速度按向量限速3m/s及2m/s²，不能让对角运动超限。
    def test_speed_and_acceleration_limits(self):
        env = ArenaEnv(case={'start': [-6., -6.], 'route': [[6., 6.]]}, randomize=False)
        env.reset(seed=2)
        old = env.command.copy()
        for _ in range(30):
            observation, _, done, _, _ = env.step([1., 1., 0.])
            self.assertFalse(done)
            self.assertLessEqual(np.linalg.norm(env.command-old), .200001)
            self.assertLessEqual(np.linalg.norm(env.command), 3.000001)
            np.testing.assert_allclose(observation[12:15], [*env.command, 0.], atol=1e-6)
            old = env.command.copy()
        self.assertGreater(env.max_velocity, 2.9)

    # 虚拟朝向变化后，历史输入仍保留上次发布时机体系数值。
    def test_previous_command_uses_publication_frame(self):
        env = ArenaEnv(case={'start': [0., 0.], 'route': [[4., 0.]]}, randomize=False)
        env.reset(seed=3)
        observation, *_ = env.step([.2, 0., 1.])
        self.assertAlmostEqual(env.yaw, .15)
        np.testing.assert_allclose(observation[12:], [.2, 0., 1.5, .2], atol=1e-6)

    # 连续路点不会因中间到达而终止整段任务。
    def test_waypoint_switch_is_nonterminal(self):
        env = ArenaEnv(case={'start': [0., 0.], 'route': [[0., 0.], [2., 0.]]}, randomize=False)
        env.reset(seed=4)
        _, _, done, _, _ = env.step([0., 0., 0.])
        self.assertFalse(done)
        self.assertEqual(env.index, 1)

    # 训练候选导出后必须保持Torch和线上NumPy一致，并带独立动作尺度。
    def test_candidate_export_matches_training_actor(self):
        from stable_baselines3 import SAC
        from sac_training.train import export
        from route_sac import Policy
        model = SAC('MlpPolicy', ArenaEnv(), buffer_size=16, device='cpu', seed=9,
                    policy_kwargs={'net_arch': [256, 256]})
        with tempfile.TemporaryDirectory() as directory:
            result = export(model, Path(directory), {'radius_m': .312}, {'training_steps': 0})
            self.assertLess(result['export_max_abs_error'], 2e-5)
            np.testing.assert_array_equal(Policy(Path(directory)/'actor.npz').action_scale, [3., 3., 1.5])

    # 同一seed可复现观测与动力学，独立Gymnasium检查应通过。
    def test_environment_contract(self):
        check_env(ArenaEnv(), skip_render_check=True)


if __name__ == '__main__':
    unittest.main()
