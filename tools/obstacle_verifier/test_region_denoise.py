import unittest
import numpy as np
import torch
from scipy.spatial import cKDTree
from unittest.mock import patch
from region_denoise import raster,RES,SAMPLES,scene
from region_denoise import extract,targets,metrics,RegionDenoiser,reachable

def reference_extract(points,origin,shape):
    """Query each 2D candidate in same noisy frame. No support plane or height cut."""
    hit,cells=raster(points,origin,shape)
    if not len(points):return np.empty((0,SAMPLES,6),np.float32),np.empty((0,4),np.float32),[],hit
    tree=cKDTree(points)
    distances=tree.query(points,k=min(9,len(points)))[0]
    if distances.ndim==1:distances=distances[:,None]
    d3=distances[:,min(3,distances.shape[1]-1)]
    d8=distances[:,-1]
    xy=cKDTree(points[:,:2]);features=[];stats=[];records=[]
    for y,x in np.argwhere(hit):
        center=origin+(np.array([x,y])+.5)*RES
        ids=np.asarray(xy.query_ball_point(center,.3),int)
        in_cell=(cells[ids]==[x,y]).all(1)
        inside=ids[in_cell];outside=ids[~in_cell]
        # Preserve central evidence while bounding context. Deterministic sampling.
        def pick(a,n):return a[np.linspace(0,len(a)-1,n).astype(int)] if len(a) else np.empty(0,int)
        take=min(SAMPLES//2,max(1,len(inside)))
        chosen=np.concatenate((pick(inside,take),pick(outside,SAMPLES-take)))
        if len(chosen)<SAMPLES:chosen=np.resize(chosen,SAMPLES)
        z0=np.median(points[ids,2])
        f=np.column_stack((points[chosen,:2]-center,points[chosen,2]-z0,
                           np.log1p(d3[chosen]/RES),np.log1p(d8[chosen]/RES),
                           (cells[chosen]==[x,y]).all(1)))
        features.append(f)
        central=points[inside]
        stats.append([np.log1p(len(inside)),np.log1p(len(ids)),np.ptp(central[:,2]),np.median(d3[inside])])
        records.append({'x':int(x),'y':int(y),'ids':chosen,'evidence_count':len(ids),'central_count':len(inside)})
    return np.array(features,np.float32),np.array(stats,np.float32),records,hit

class RegionTests(unittest.TestCase):
    # 批量/native优化必须保持原始采样顺序和浮点特征语义。
    def test_feature_equivalence_and_fallback(self):
        for seed in [3301,3302]:
            clean,_,points,origin=scene(seed,True)
            expected=reference_extract(points,origin,clean.shape)
            actual=extract(points,origin,clean.shape)
            np.testing.assert_allclose(actual[0],expected[0],atol=1e-7,rtol=1e-7)
            np.testing.assert_allclose(actual[1],expected[1],atol=1e-7,rtol=1e-7)
            self.assertTrue(all(np.array_equal(a['ids'],b['ids']) for a,b in zip(actual[2],expected[2])))
            with patch('native_features.kernel',return_value=None):fallback=extract(points,origin,clean.shape)
            np.testing.assert_array_equal(fallback[0],expected[0]);np.testing.assert_array_equal(fallback[1],expected[1])

    # 单点候选没有外部上下文时，重复采样仍须保持原始特征语义。
    def test_single_point_context(self):
        points=np.array([[.05,.05,.4]])
        expected=reference_extract(points,np.zeros(2),(2,2));actual=extract(points,np.zeros(2),(2,2))
        np.testing.assert_array_equal(actual[0],expected[0]);np.testing.assert_allclose(actual[1],expected[1],rtol=1e-7)

    # 障碍内部的人工噪点仍以区域为正标签，不强迫逐点删除。
    def test_internal_noise_is_positive(self):
        clean=np.zeros((8,8),bool);clean[2:6,2:6]=True
        points=np.array([[.25,.25,.3],[.25,.25,1.3],[.05,.05,.3]])
        _,_,records,_=extract(points,np.zeros(2),clean.shape)
        labels={(r['x'],r['y']):t for r,t in zip(records,targets(clean,records))}
        self.assertEqual(labels[(2,2)],1);self.assertEqual(labels[(0,0)],0)

    # 整块高台提高高度不能改变去噪特征；这里不拟合地面或判通行性。
    def test_elevated_platform_has_same_features(self):
        rng=np.random.default_rng(3);points=np.column_stack((rng.uniform(.2,.6,(90,2)),np.full(90,.3)))
        a,s,records,_=extract(points,np.zeros(2),(10,10))
        points[:,2]+=1.7;b,t,again,_=extract(points,np.zeros(2),(10,10))
        np.testing.assert_allclose(a,b,atol=1e-6);np.testing.assert_allclose(s,t,atol=1e-6)
        clean=np.zeros((10,10),bool);clean[2:6,2:6]=True
        self.assertTrue(targets(clean,records).all())

    # 只删除原有障碍内部噪点不计收益；扩张到外部则增加假障碍面积。
    def test_region_metrics_ignore_internal_noise(self):
        clean=np.zeros((5,5),bool);clean[1:4,1:4]=True
        noisy=clean.copy();noisy[0,0]=True
        m=metrics(clean,clean,noisy)
        self.assertEqual(m['false_obstacle_area_m2'],0);self.assertEqual(m['true_obstacle_retention'],1)
        expanded=clean.copy();expanded[0,1]=True
        self.assertAlmostEqual(metrics(clean,expanded,noisy)['false_obstacle_area_m2'],.01)

    # 真正的细墙仍被保留为正标签，不能靠面积小就标为噪声。
    def test_thin_wall_is_real(self):
        clean=np.zeros((8,8),bool);clean[3,:]=True
        points=np.array([[x*.1+.05,.35,.4] for x in range(8)])
        _,_,records,_=extract(points,np.zeros(2),clean.shape)
        self.assertTrue(targets(clean,records).all())

    # 区域网络不依赖点的输入排列。
    def test_set_invariance(self):
        torch.manual_seed(3);net=RegionDenoiser().eval();points=torch.randn(2,48,6);stats=torch.randn(2,4)
        with torch.no_grad():torch.testing.assert_close(net(points,stats),net(points[:,torch.randperm(48)],stats))

    # 通道被假障碍封死必须反映在区域评价中。
    def test_corridor_blockage(self):
        clean=np.zeros((10,10),bool);self.assertTrue(reachable(clean));clean[:,5]=True;self.assertFalse(reachable(clean))

if __name__=='__main__':unittest.main()
