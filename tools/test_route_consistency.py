"""Regression scenarios for response, collision, full stopping and route ordering."""
import copy
import json
from pathlib import Path
import tempfile
import time
import unittest
import numpy as np
from scipy.ndimage import distance_transform_edt
from route_dynamics import motion_step
from route_mppi import Config, Planner
from route_execution import command_is_clear
from route_dispatch import RouteDispatch
from test_route_mppi import fixture


class Tests(unittest.TestCase):
    # 匀加速到达目标后匀速，积分可拆分且不能直接等于目标速度乘时长。
    def test_response_integral_is_exact_and_composable(self):
        delta,v=motion_step([0.,0.],[1.,0.],2.,1.)
        np.testing.assert_allclose(delta,[.75,0.]);np.testing.assert_allclose(v,[1.,0.])
        position=np.zeros(2);velocity=np.zeros(2)
        for _ in range(100):
            d,velocity=motion_step(velocity,[1.,0.],2.,.01);position+=d
        np.testing.assert_allclose(position,delta,atol=1e-12)
        d,v=motion_step([1.,0.],[0.,0.],.1,10.)
        np.testing.assert_allclose(d,[5.,0.]);np.testing.assert_allclose(v,[0.,0.],atol=1e-12)

    # 相同指令与测得初速度下，预测每步位置等于共享执行响应积分。
    def test_rollout_matches_acceleration_limited_closed_loop(self):
        p=Planner(Config(samples=64,steps=8,dt=.1,radius=.1))
        p.velocity=np.array([.2,0.]);p.control_period=.1
        controls=np.tile([.8,.1],(1,8,1))
        path,applied,safe,_=p._rollout(controls,np.zeros(2),np.array([.05,0.]),np.array([-10.,-10.]),.1,np.full((200,200),10.))
        position=np.zeros(2);velocity=np.array([.05,0.])
        for i,target in enumerate(applied[0]):
            delta,velocity=motion_step(velocity,target,p.config.acceleration,.1);position+=delta
            np.testing.assert_allclose(path[0,i],position,atol=1e-12)
        self.assertTrue(safe[0])

    # 初始车体已重叠，即使第一步能离开，也必须报告碰撞。
    def test_initial_footprint_overlap_is_not_skipped(self):
        p=Planner(Config(samples=64,steps=8,acceleration=100.,radius=.38))
        clearance=np.full((100,100),10.);clearance[50,50]=.37
        _,_,safe,_=p._rollout(np.tile([3.,0.],(1,8,1)),np.zeros(2),np.array([3.,0.]),np.array([-5.,-5.]),.1,clearance)
        self.assertFalse(safe[0])
        f,_=fixture();f['denoise']['result']['grid']['data'][40*80+40]=100
        self.assertFalse(command_is_clear(f,{'radius':.38,'acceleration':100.},[3.,0.],[3.,0.],.1))

    # 低加速度需5m才能停，4m处墙必须被完整尾迹拒绝，不能用固定步数截断。
    def test_full_five_meter_braking_tail_rejects_wall(self):
        p=Planner(Config(samples=64,steps=8,dt=.025,max_speed=.1,acceleration=.001,radius=.38))
        p.velocity=np.array([.1,0.])
        free=np.ones((80,200),dtype=bool);free[:,60]=False
        clearance=distance_transform_edt(np.pad(free,1))[1:-1,1:-1]*.1-.1*np.sqrt(2)/2
        _,_,safe,_=p._rollout(np.tile([.1,0.],(1,8,1)),np.zeros(2),np.array([.1,0.]),np.array([-2.,-4.]),.1,clearance)
        self.assertFalse(safe[0])
        _,_,open_safe,_=p._rollout(np.tile([.1,0.],(1,8,1)),np.zeros(2),np.array([.1,0.]),np.array([-2.,-4.]),.1,np.full((80,200),10.))
        self.assertTrue(open_safe[0])
        f,_=fixture();g={'width':200,'height':80,'resolution':.1,'origin':[-2.,-4.],'data':np.where(free,0,100).ravel().tolist()}
        f['denoise']['result']['grid']=g
        self.assertFalse(command_is_clear(f,{'radius':.38,'acceleration':.001},[.1,0.],[.1,0.],.1))
        f['denoise']['result']['grid']={**g,'data':[0]*16000}
        self.assertTrue(command_is_clear(f,{'radius':.38,'acceleration':.001},[.1,0.],[.1,0.],.1))

    # 无去噪实际子进程路径不得被调度器补出的空字段阻塞。
    def test_dispatch_without_denoising_reaches_worker(self):
        f,m=fixture();f.pop('denoise');f['current_obstacle_grid']=copy.deepcopy(f['grid'])
        m.update(enabled=True,config={'samples':64,'steps':8})
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'mission.json';path.write_text(json.dumps(m))
            dispatch=RouteDispatch(path)
            try:
                deadline=time.monotonic()+6
                while time.monotonic()<deadline:
                    result=dispatch.update(f)
                    if result['state']=='following_route':break
                    time.sleep(.02)
                self.assertEqual(result['state'],'following_route',result)
            finally:dispatch.close()

    # 同样贴近路径的后退/回折轨迹须比有序推进代价更大。
    def test_ordered_cost_penalizes_reversal_without_vertex_bias(self):
        path=np.array([[0.,0.],[1.,0.],[2.,0.]])
        forward=np.array([[[.2,0.],[.4,0.],[.6,0.],[.8,0.]]])
        reverse=np.array([[[.2,0.],[.4,0.],[.2,0.],[0.,0.]]])
        self.assertLess(Planner._ordered_path_cost(forward,path,np.zeros(2))[0],
                        Planner._ordered_path_cost(reverse,path,np.zeros(2))[0])
        dense=np.column_stack((np.linspace(0,2,41),np.zeros(41)))
        np.testing.assert_allclose(Planner._ordered_path_cost(forward,path,np.zeros(2)),
                                   Planner._ordered_path_cost(forward,dense,np.zeros(2)),atol=1e-12)

    # 无法按空间精度完成检查时必须拒绝，不能截断后返回安全。
    def test_sampling_budget_exhaustion_is_not_safe(self):
        p=Planner(Config(samples=64,steps=8))
        _,_,safe,_=p._rollout(np.zeros((1,8,2)),np.zeros(2),np.array([1000.,0.]),np.array([-10.,-10.]),.1,np.full((200,200),10.))
        self.assertFalse(safe[0])
