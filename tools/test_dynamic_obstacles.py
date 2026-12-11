import unittest
import numpy as np
from dynamic_obstacles import ObstacleTracker, moving_tracks
from dynamic_risk import collision_probability, predict_tracks


def scan(points):
    data = np.zeros((80, 80), dtype=int)
    for x, y in points:
        data[y:y+2, x:x+2] = 100
    return {'width':80, 'height':80, 'resolution':.1, 'origin':[-4.,-4.], 'data':data.ravel().tolist()}


class TestTracker(unittest.TestCase):
    # 连续世界坐标观测估计移动方向，短时遮挡保持轨迹并在过期后删除。
    def test_motion_occlusion_and_expiration(self):
        tracker=ObstacleTracker(max_age=.5)
        first=tracker.update(scan([(30,30)]),1_000_000_000)
        tracker.update(scan([(31,30)]),1_100_000_000)
        tracker.update(scan([(32,30)]),1_200_000_000)
        tracker.update(scan([(33,30)]),1_300_000_000)
        second=tracker.update(scan([(34,30)]),1_400_000_000)
        self.assertEqual(first[0]['id'],second[0]['id'])
        self.assertGreater(second[0]['velocity'][0],0.)
        self.assertEqual(len(tracker.update(scan([]),1_600_000_000)),1)
        self.assertEqual(tracker.update(scan([]),2_000_000_000),[])

    # 长墙不被当成小型移动障碍，原始障碍栅格仍由上游保留。
    def test_large_component_is_not_tracked(self):
        data=scan([])
        cells=np.asarray(data['data']).reshape(80,80)
        cells[20,10:60]=100
        data['data']=cells.ravel().tolist()
        self.assertEqual(ObstacleTracker().update(data,1_000_000_000),[])

    # 时间倒退不得混合轨迹并错误计算速度。
    def test_nonmonotonic_time_rejected(self):
        tracker=ObstacleTracker()
        tracker.update(scan([(30,30)]),1_000_000_000)
        with self.assertRaises(ValueError):tracker.update(scan([(31,30)]),1_000_000_000)

    # 由静止转为横向移动后，连续观测应产生非零速度和未来相遇风险。
    def test_stopped_object_starts_moving_and_predicts_crossing(self):
        tracker=ObstacleTracker()
        tracks=[]
        for i in range(10):
            column=30+max(0,i-4)
            tracks=tracker.update(scan([(column,30)]),1_000_000_000+i*100_000_000)
        self.assertEqual(len(tracks),1)
        self.assertGreater(tracks[0]['velocity'][0],.25)
        self.assertEqual(len(moving_tracks(tracks)),1)
        future=np.array([.1,.5])
        prediction=predict_tracks(tracks,1_900_000_000,future)
        self.assertGreater(prediction[0]['mean'][1,0],prediction[0]['mean'][0,0])
        path=np.array([[prediction[0]['mean'][0],prediction[0]['mean'][1]]])
        self.assertTrue((collision_probability(path,prediction,.2) > .05).all())

    # 静止物体继续由原占据格检查，不以包围圆重复施加动态碰撞风险。
    def test_stationary_track_is_not_dynamic_prediction(self):
        self.assertEqual(moving_tracks([{'hits':10,'velocity':[0.,0.]}]),[])
