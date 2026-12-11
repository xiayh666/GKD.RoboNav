import unittest
import numpy as np
import torch
from core import Frame, Verifier, draw, outline, support_plane

class VerificationTests(unittest.TestCase):
    # 不同会话或序号的二维图不能回查旧点云。
    def test_rejects_mixed_evidence(self):
        f=Frame(np.zeros((0,3)),np.zeros((2,2)),np.zeros(2),.1,'a','b',1,1)
        with self.assertRaises(ValueError):draw(f)
        f.grid_session='a';f.grid_sequence=2
        with self.assertRaises(ValueError):draw(f)

    # 竖墙缺少地面支持时必须拒判，不能以绝对高度直接确认。
    def test_wall_without_support_is_unknown(self):
        p=np.column_stack((np.zeros(100),np.linspace(-.3,.3,100),np.linspace(.1,.8,100)))
        self.assertIsNone(support_plane(p))
        f=Frame(p,np.array([[100]]),np.array([-.05,-.05]),.1,'a','a',1,1)
        self.assertEqual(draw(f)['data'][0,0],-1)

    # 连续斜坡及薄层不应因绝对高度而被当成墙。
    def test_ramp_and_thin_layer(self):
        rng=np.random.default_rng(8);xy=rng.uniform(-.4,.4,(300,2))
        z=.4+.2*xy[:,0]+.1*xy[:,1]
        z[np.all(np.abs(xy)<.2,axis=1)]+=.01
        p=np.column_stack((xy,z));plane=support_plane(p)
        self.assertIsNotNone(plane)
        self.assertLess(np.linalg.norm(plane[:2]-[.2,.1]),.04)
        f=Frame(p,np.array([[100]]),np.array([-.05,-.05]),.1,'a','a',1,1)
        self.assertEqual(draw(f)['data'][0,0],0)

    # 实际支持的竖直结构可以确认，但无二维候选的位置不得被绘制。
    def test_wall_draw_requires_proposal(self):
        rng=np.random.default_rng(9);xy=rng.uniform(-.4,.4,(600,2));ground=np.column_stack((xy,np.zeros(600)))
        wall=np.column_stack((rng.uniform(-.04,.04,100),rng.uniform(-.04,.04,100),rng.uniform(.1,.6,100)))
        f=Frame(np.concatenate([ground,wall]),np.array([[100,0]]),np.array([-.05,-.05]),.1,'a','a',1,1)
        out=draw(f)['data'];self.assertEqual(out[0,0],100);self.assertEqual(out[0,1],-1)

    # 模型与几何确认有分歧时保持未知，不把低置信度当作可通行。
    def test_model_disagreement_stays_unknown(self):
        rng=np.random.default_rng(19);xy=rng.uniform(-.4,.4,(600,2));ground=np.column_stack((xy,np.zeros(600)))
        wall=np.column_stack((rng.uniform(-.04,.04,100),rng.uniform(-.04,.04,100),rng.uniform(.1,.6,100)))
        f=Frame(np.concatenate([ground,wall]),np.array([[100]]),np.array([-.05,-.05]),.1,'a','a',1,1)
        net=Verifier().eval()
        with torch.no_grad():
            for param in net.parameters():param.zero_()
            net.mask[-1].bias.fill_(-100)
        self.assertEqual(draw(f,net)['data'][0,0],-1)

    # 边界绘制保留凹形及洞，不把障碍取凸包封死通道。
    def test_outline_preserves_hole(self):
        mask=np.ones((3,3),bool);mask[1,1]=False
        self.assertEqual(len(outline(mask)),16)

    # 无序点集的输出对排列保持对应，验证集合模型结构。
    def test_permutation_equivariance(self):
        torch.manual_seed(5);net=Verifier().eval();p=torch.randn(1,32,3);perm=torch.randperm(32)
        with torch.no_grad():
            a=net(p);b=net(p[:,perm])
        torch.testing.assert_close(a[:,perm],b)

if __name__=='__main__':unittest.main()
