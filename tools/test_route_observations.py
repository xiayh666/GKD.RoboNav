"""Current collision evidence is independent of historical reconstruction."""
import copy
import unittest
from test_route_mppi import fixture
from route_mppi import Config, Planner
from route_execution import command_is_clear
from route_observations import current_grid


class Tests(unittest.TestCase):
    # 历史残影不能覆盖当前碰撞观测，禁用降噪时也能运行MPPI。
    def test_live_clear_scan_does_not_inherit_historical_ghosts(self):
        frame, mission = fixture()
        frame['current_obstacle_grid'] = copy.deepcopy(frame['grid'])
        frame['grid']['data'] = [100]*6400
        frame.pop('denoise')
        out = Planner(Config(samples=64)).plan(frame, mission)
        self.assertEqual(out['obstacle_source'], 'current_returns')
        self.assertEqual(out['state'], 'following_route')
        self.assertTrue(command_is_clear(frame, {'radius': .2, 'acceleration': 2.}, [0.2,0.], [0.,0.], .1))

    # 本批真实障碍立即约束优化与执行，历史降噪不能删掉它。
    def test_live_obstacle_vetoes_clean_history(self):
        frame, mission = fixture()
        frame.pop('denoise')
        frame['current_obstacle_grid'] = copy.deepcopy(frame['grid'])
        frame['current_obstacle_grid']['data'][40*80+40] = 100
        out = Planner(Config(samples=64)).plan(frame, mission)
        self.assertEqual(out['command_world'], [0.,0.,0.])
        self.assertFalse(command_is_clear(frame, {'radius': .2, 'acceleration': 2.}, [0.2,0.], [0.,0.], .1))

    # 显式损坏输入不能回退历史图，旧生产者缺字段则保留兼容语义。
    def test_invalid_current_input_stops_instead_of_falling_back(self):
        frame, mission = fixture()
        self.assertIsNone(current_grid(frame))
        frame.pop('denoise')
        for bad in (None, {}, {**frame['grid'], 'data': [0]}):
            frame['current_obstacle_grid'] = bad
            out = Planner(Config(samples=64)).plan(frame, mission)
            self.assertEqual(out['reason'], 'invalid_current_collision_observations')
            self.assertEqual(out['command_world'], [0.,0.,0.])
            self.assertFalse(command_is_clear(frame, {'radius': .2, 'acceleration': 2.}, [0.2,0.], [0.,0.], .1))

    # 已配置网络时，当前原始观测不能绕过待完成或有效的模型结果。
    def test_neural_stage_cannot_be_bypassed_by_raw_current_grid(self):
        frame, mission = fixture()
        frame['current_obstacle_grid'] = copy.deepcopy(frame['grid'])
        frame['current_obstacle_grid']['data'] = [100]*6400
        self.assertIsNone(current_grid(frame))
        out = Planner(Config(samples=64)).plan(frame, mission)
        self.assertEqual(out['state'], 'following_route')
        frame['denoise'] = {'state': 'pending', 'result': None}
        out = Planner(Config(samples=64)).plan(frame, mission)
        self.assertEqual(out['reason'], 'waiting_for_fresh_denoised_obstacles')
        self.assertEqual(out['command_world'], [0.,0.,0.])

    # 新帧原始占据与滤波图冲突时，足迹判定及执行只认新鲜滤波结果。
    def test_new_raw_hits_cannot_override_filtered_footprint(self):
        frame, mission = fixture()
        frame['sequence'] += 1
        frame['time_ns'] += 100_000_000
        frame['grid']['data'] = [100]*6400
        out = Planner(Config(samples=64)).plan(frame, mission)
        self.assertEqual(out['state'], 'following_route')
        self.assertTrue(command_is_clear(frame, {'radius': .2, 'acceleration': 2.}, [.2,0.], [0.,0.], .1))
        frame['time_ns'] += 400_000_000
        out = Planner(Config(samples=64)).plan(frame, mission)
        self.assertEqual(out['reason'], 'waiting_for_fresh_denoised_obstacles')
        self.assertFalse(command_is_clear(frame, {'radius': .2, 'acceleration': 2.}, [.2,0.], [0.,0.], .1))
