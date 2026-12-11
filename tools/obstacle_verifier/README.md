> 2026-11-30：当前实验为region_denoise.py，任务是区域去噪。旧core.py/experiment.py为已撤回的局部高度分类实验，保留历史复现。区域实验用干净区域监督，内部噪点不单独惩罚，不拟合地面。说明及报告见Arena doc/obstacle-map/experiment-v2/README.md。

# 局部三维验证器：离线实验

二维候选 → 同源完整三维邻域 → 局部支撑面与米制特征 → 小型PointNet式点级验证 → 独立网格/边界绘制。此目录仅是研究实验，不注册到正式JSONL定位管线，不发送控制，不依赖ROS，不修改官方MID360包。

## 复现

需要Python、numpy、scipy、torch（CPU可用）、matplotlib；当前环境已具备，不会由脚本自动安装。

```bash
OPENBLAS_NUM_THREADS=2 OMP_NUM_THREADS=2 python3 -m unittest discover -s tools/obstacle_verifier -p 'test_*.py' -v
OPENBLAS_NUM_THREADS=2 OMP_NUM_THREADS=2 python3 tools/obstacle_verifier/experiment.py \
  --output /tmp/obstacle-experiment \
  --field /absolute/path/to/field.stl
```

输出权重verifier.pt、结构化report.json、合成样例patches.png、场地对照field.png，以及原始数组和格边界。STL需为米制、Z向上的世界坐标二进制STL。

## 实验契约

`core.Frame`持有完整三维证据、二维命中图及双方session/sequence，二者必须一致；不接受网页抽稀后的展示点云作为完整证据。二维图仅提供候选，不推断空域。候选按8邻接组成区域，每格回查局部证据以避免一个大包围盒填死凹形通道。20k候选、500k点为离线容量上限，不承诺在线耗时。

`draw`在独立画布输出100确认障碍、0局部几何驳回的候选、-1未确认。0不是规划自由空间。缺少支撑面或模型与几何分歧时保持-1。边界为格网外露线段，保留洞和凹陷，不是拟合完的连续语义多边形。当前输出不支持悬崖/负障碍。

候选上下文半径0.45m、支撑拟合15mm、最大坡度35°、残差80mm、每格3点等均为首轮实验参数，不是已标定的机器人通行标准。支撑面算法为自写低包络RANSAC试验基线，不冒充Patchwork++实现；网络为PointNet式共享MLP与max池化，不冒充原论文复现。

## 验证边界

训练/测试为独立种子生成的几何实例；测试的墙高、杆半径和坡度范围与训练不同。它们仍来自同一个程序生成器，不能称为跨场景泛化。另有未参与训练与选阈值的孤立高回波压力测试。80mm高度语义由本实验定义，含义不是对所有机器人通行性的判定。

场地检查从现有视觉STL按面积采样完整表面，栅格是高度筛选的离线代理，不是Webots扫描、LIO输出，也未执行正式密度/跨帧过滤。完整模型包含现实不可见面且无真实噪声，因此只证明候选回查与绘图流程能运行。场地没有独立标注，不报告其精度。当前模型权重不作为正式导航决策依据。
