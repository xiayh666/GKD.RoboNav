import copy
import sys
from pathlib import Path
import unittest
sys.path.insert(0, str(Path(__file__).parent))
from route_execution import command_is_clear
from test_route_mppi import fixture


class Tests(unittest.TestCase):
    # 滤波后的墙仍约束制动轨迹。
    def test_latest_wall_rejects_forward_command_but_braking_remains_clear(self):
        frame, _ = fixture()
        frame['grid']['resolution'] = .05
        frame['grid']['origin'] = [-2., -2.]
        frame['sequence'] += 1
        frame['time_ns'] += 100000000
        for y in range(80): frame['grid']['data'][y*80+50] = 100
        frame['denoise']['result']['grid'] = copy.deepcopy(frame['grid'])
        config = {'radius': .2, 'acceleration': 2.}
        self.assertFalse(command_is_clear(frame, config, [1., 0.], [1., 0.], .1))
        self.assertTrue(command_is_clear(frame, config, [0., 0.], [1., 0.], .1))

    # 原始新帧中的噪点不能重新否决滤波结果。
    def test_current_denoiser_can_remove_same_frame_noise(self):
        frame, _ = fixture()
        frame['grid']['data'][40*80+40] = 100
        frame['denoise']['result']['raw_grid'] = copy.deepcopy(frame['grid'])
        self.assertTrue(command_is_clear(frame, {'radius': .2, 'acceleration': 2.}, [1., 0.], [0., 0.], .1))
        frame['sequence'] += 1
        self.assertTrue(command_is_clear(frame, {'radius': .2, 'acceleration': 2.}, [1., 0.], [0., 0.], .1))

    def test_unknown_ground_is_not_an_execution_obstacle(self):
        frame, _ = fixture()
        frame['support_grid']['data'] = [-1]*6400
        self.assertTrue(command_is_clear(frame, {'radius': .39, 'acceleration': 2.}, [.8, 0.], [.8, 0.], .1))
