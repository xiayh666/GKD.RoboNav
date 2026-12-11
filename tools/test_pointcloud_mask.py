import copy
import unittest
from pointcloud_mask import exclude_near_returns, filter_density


def fixture():
    points=[[.05,.05,1.],[1.05,.05,1.],[1.06,.05,1.],[1.07,.05,1.],[2.05,.05,1.]]
    grid={'resolution':.1,'origin':[0.,0.],'width':30,'height':2,'data':[0]*60}
    for p in points: grid['data'][int(p[0]/.1)]=100
    return {'state':'tracking','position_m':[0.,0.,0.],'orientation_xyzw':[0.,0.,0.,1.],
            'grid':grid,'pointcloud':copy.deepcopy(points),
            'denoise_evidence':{'complete':True,'map_revision':1,'points':points}}


class Tests(unittest.TestCase):
    # 排除以底盘中心为基准，未知不改自由，原输入不可变。
    def test_ignore_radius_preserves_outside_and_original(self):
        f=fixture();out=exclude_near_returns(f,.2)
        self.assertEqual(len(out['denoise_evidence']['points']),4)
        self.assertEqual(out['grid']['data'][0],-1)
        self.assertEqual(f['grid']['data'][0],100)
        self.assertEqual(exclude_near_returns(f,0),f)
        shifted=exclude_near_returns(f,.2,[-1.,0.,0.])
        self.assertEqual(len(shifted['denoise_evidence']['points']),2)

    # 三维邻域不含自身，孤立噪点撤销而簇保留；输入不修改。
    def test_density_removes_isolated_returns(self):
        f=fixture();out=filter_density(f,.1,2)
        self.assertEqual(len(out['denoise_evidence']['points']),3)
        self.assertEqual(out['grid']['data'][0],-1)
        self.assertEqual(out['grid']['data'][10],100)
        self.assertEqual(out['grid']['data'][20],-1)
        self.assertEqual(len(f['denoise_evidence']['points']),5)
        self.assertEqual(filter_density(f,.1,0),f)

    # 非法参数拒绝，过大门槛可清空但不能伪造自由证据。
    def test_invalid_parameters_and_all_removed(self):
        f=fixture()
        for r,n in [(0.,2),(.1,1.5),(.1,101)]:
            with self.assertRaises(ValueError):filter_density(f,r,n)
        with self.assertRaises(ValueError):exclude_near_returns(f,float('nan'))
        out=filter_density(f,.1,10)
        self.assertEqual(out['denoise_evidence']['points'],[])
        self.assertNotIn(100,out['grid']['data'])

    # 后处理只统计网络保留点，不能让网络剔除的邻居帮助噪点通过密度阈值。
    def test_filters_run_after_network_without_changing_its_input(self):
        from pointcloud_mask import postprocess_neural
        f=fixture();original=copy.deepcopy(f)
        grid=copy.deepcopy(f['grid'])
        # Split three nearby points into distinct fine cells for this test.
        grid.update(resolution=.01,width=300,height=20,data=[0]*6000)
        for p in f['denoise_evidence']['points']:
            grid['data'][int(p[1]/.01)*300+int(p[0]/.01)]=100
        raw=copy.deepcopy(grid)
        grid['data'][5*300+107]=-1
        value={'state':'ready','_input_frame':f,'result':{'grid':grid,'raw_grid':raw,
               'raw_hit_cells':5,'kept_hit_cells':4,'removed_cells':1}}
        out=postprocess_neural(value,.2,.1,2)
        self.assertEqual(out['result']['kept_hit_cells'],0)
        self.assertEqual(out['result']['raw_grid'],raw)
        self.assertEqual(f,original)
        self.assertNotIn('_input_frame',out)
        self.assertEqual(value['result']['kept_hit_cells'],4)
