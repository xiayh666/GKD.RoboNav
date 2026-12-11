"""Real frozen model, same-frame mapping, bounded dispatch and invalidation tests."""
import copy
from pathlib import Path
import sys
import time
import unittest
from unittest.mock import patch
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).parent/'obstacle_verifier'))
from online_denoise import initialize, infer, MODEL_SHA256
from denoise_dispatch import DenoiseDispatch
from region_denoise import scene


def frame():
    _, _, points, origin = scene(3000, True)
    xy = np.floor((points[:, :2]-origin)/.05).astype(int)
    data = np.zeros((80,80), dtype=int)
    valid = (xy>=0).all(1)&(xy<80).all(1)
    data[xy[valid,1],xy[valid,0]] = 100
    return {'state':'tracking','generation':[1]*16,'resets':2,'source_epoch':1,'sequence':9,'time_ns':900_000_000,
            'grid':{'resolution':.05,'origin':origin.tolist(),'width':80,'height':80,'data':data.ravel().tolist()},
            'denoise_evidence':{'complete':True,'map_revision':3,'points':points.tolist()}}


class ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.context=initialize(Path(__file__).resolve().parents[1]/'models/region-denoiser-v2.pt')

    # 轻量计算图必须与冻结PyTorch原模型数值一致，不得靠重训练或换阈值。
    def test_numpy_graph_matches_pytorch(self):
        import torch
        from region_denoise import RegionDenoiser,predict,extract
        source=frame();points=np.array(source['denoise_evidence']['points'])
        f,s,_,_=extract(points,np.array([-2.,-2.]),(40,40))
        saved=torch.load(Path(__file__).resolve().parents[1]/'models/region-denoiser-v2.pt',map_location='cpu',weights_only=True)
        model=RegionDenoiser().eval();model.load_state_dict(saved['state_dict'])
        expected=predict(model,f,s);actual=self.context[1].predict(f,s)
        np.testing.assert_allclose(actual,expected,atol=2e-6,rtol=2e-5)
        np.testing.assert_array_equal(actual>=self.context[5],expected>=saved['threshold'])

    # 五厘米输入保持几何/身份，不新增命中；删除只置未知，输入不被修改。
    def test_same_frame_subset_and_fixed_model(self):
        source=frame();original=copy.deepcopy(source);result=infer(self.context,source)
        self.assertEqual(source,original)
        self.assertEqual(result['model_sha256'],MODEL_SHA256)
        for key in ['generation','resets','source_epoch','sequence','time_ns']:
            self.assertEqual(result[key],source[key])
        self.assertEqual(result['grid']['resolution'],.05)
        self.assertEqual(result['raw_grid'],source['grid'])
        raw=result['raw_grid']['data'];clean=result['grid']['data']
        removed=sum(a==100 and b==-1 for a,b in zip(raw,clean))
        self.assertGreater(removed,0)
        self.assertEqual(removed,result['removed_cells'])
        self.assertTrue(all(b==a or a==100 and b==-1 for a,b in zip(raw,clean)))

    # 高度平移不是地面分类，整云抬高不应改变区域去噪判断。
    def test_elevated_structure_invariance(self):
        source=frame();first=infer(self.context,source)
        for point in source['denoise_evidence']['points']:point[2]+=2
        second=infer(self.context,source)
        self.assertEqual(first['grid'],second['grid'])

    # 证据缺失或截断不可伪造去噪图，错误栅格必须拒绝。
    def test_missing_evidence_and_bad_grid_rejected(self):
        source=frame();source['denoise_evidence']['complete']=False
        with self.assertRaises(ValueError):infer(self.context,source)
        source=frame();source['grid']['data'].pop()
        with self.assertRaises(ValueError):infer(self.context,source)

    # 实际常驻工作进程返回冻结模型结果，并能在关闭时退出。
    def test_real_worker_roundtrip(self):
        dispatch=DenoiseDispatch(Path(__file__).resolve().parents[1]/'models/region-denoiser-v2.pt')
        source=frame()
        try:
            dispatch.submit(source);deadline=time.monotonic()+12
            while time.monotonic()<deadline:
                value=dispatch.view(source)
                if value['state']=='ready':break
                time.sleep(.02)
            self.assertEqual(value['state'],'ready',value)
            self.assertEqual(value['result']['model_sha256'],MODEL_SHA256)
            process=dispatch.process
        finally:dispatch.close()
        self.assertFalse(dispatch.thread.is_alive())
        self.assertIsNotNone(process.poll())

    # 同身份短暂失效后，失效前尚在运行的任务也不得重新发布。
    def test_invalidated_inflight_job_cannot_reappear(self):
        with patch('threading.Thread.start'):
            dispatch=DenoiseDispatch('unused')
        source=frame();dispatch.submit(source);old=dispatch.pending.get_nowait()
        dispatch.invalidate();dispatch.submit(source)
        result={'state':'ready','result':infer(self.context,source)}
        dispatch._publish(old,result)
        self.assertIsNone(dispatch.completed)
        fresh=dispatch.pending.get_nowait();dispatch._publish(fresh,result)
        self.assertEqual(dispatch.view(source)['state'],'ready')

    # 最新队列只保留一帧；重置/进程重启与过期结果不得进入当前画面。
    def test_dispatch_latest_only_and_source_identity(self):
        with patch('threading.Thread.start'):
            dispatch=DenoiseDispatch('unused')
        first=frame();dispatch.submit(first)
        next_frame=copy.deepcopy(first);next_frame['sequence']+=1;dispatch.submit(next_frame)
        self.assertEqual(dispatch.pending.qsize(),1)
        self.assertEqual(dispatch.pending.get_nowait()['sequence'],10)
        result=infer(self.context,first)
        with dispatch.lock:dispatch.completed=({'state':'ready','result':result},time.monotonic())
        self.assertEqual(dispatch.view(next_frame)['state'],'ready')
        next_frame['source_epoch']+=1
        self.assertNotEqual(dispatch.view(next_frame)['state'],'ready')
        dispatch.submit(next_frame)
        self.assertIsNone(dispatch.completed)
        dispatch.invalidate()
        self.assertIsNone(dispatch.session)
        self.assertEqual(dispatch.pending.qsize(),0)


if __name__=='__main__':unittest.main()
