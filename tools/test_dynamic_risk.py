import unittest
import numpy as np
from dynamic_risk import collision_probability, risk_cost
from route_execution import command_is_clear
from test_route_mppi import fixture


class TestDynamicRisk(unittest.TestCase):
    # 横穿障碍的未来相遇时刻应比同一位置的不同时刻风险高。
    def test_crossing_and_time_alignment(self):
        positions=np.array([[[0.,0.],[0.,0.]],[[2.,0.],[2.,0.]]])
        obstacle={'mean':[[0.,-1.],[0.,0.]],'sigma':[.2,.2],'radius':.2}
        p=collision_probability(positions,[obstacle],.3)
        self.assertGreater(p[0,1],.9)
        self.assertLess(p[0,0],.02)
        self.assertLess(p[1,1],.001)

    # 独立目标联合概率遵循并集关系，阈值项对每个未来时刻计费。
    def test_joint_probability_and_threshold(self):
        positions=np.zeros((1,2,2))
        o={'mean':[[0.,0.],[0.,0.]],'sigma':[.5,.5],'radius':.1}
        single=collision_probability(positions,[o],.2)
        joint=collision_probability(positions,[o,o],.2)
        np.testing.assert_allclose(joint,1-(1-single)**2)
        np.testing.assert_allclose(risk_cost(np.array([[.02,.08]]),2.,10.,.05),[10.2])

    # 不完整或非有限的概率模型不能静默变成无障碍。
    def test_invalid_predictions_are_rejected(self):
        with self.assertRaises(ValueError):
            collision_probability(np.zeros((1,2,2)),[{'mean':[[0,0],[0,0]],'sigma':[0,.2],'radius':.2}],.2)
        with self.assertRaises(ValueError):risk_cost(np.array([[float('nan')]]),1.,1.,.05)

    # 当前栅格空白时，横穿障碍仍会阻止未来制动尾迹相撞。
    def test_execution_rejects_crossing_during_braking(self):
        frame,_=fixture()
        frame['dynamic_tracks']=[{'position':[.45,-.8],'velocity':[0.,1.],
                                  'radius':.15,'observed_ns':frame['time_ns'],'hits':3}]
        self.assertFalse(command_is_clear(frame,{'acceleration':1.,'radius':.2},[1.,0.],[1.,0.],.1))
        frame['dynamic_tracks']=[]
        self.assertTrue(command_is_clear(frame,{'acceleration':1.,'radius':.2},[1.,0.],[1.,0.],.1))

    # 跟踪无效或过期时，不允许按零动态风险执行。
    def test_unavailable_or_stale_tracks_stop_execution(self):
        frame,_=fixture()
        config={'acceleration':1.,'radius':.2}
        frame['dynamic_tracks']=None
        self.assertFalse(command_is_clear(frame,config,[.2,0.],[.2,0.],.1))
        frame['dynamic_tracks']=[{'position':[2.,0.],'velocity':[0.,0.],
                                  'radius':.1,'observed_ns':frame['time_ns']-600_000_000,'hits':2}]
        self.assertFalse(command_is_clear(frame,config,[.2,0.],[.2,0.],.1))
