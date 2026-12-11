# Arena SAC 后训练

训练依赖与线上运行隔离，线上仍只需 NumPy/SciPy。保留原模型 `models/sac-mecanum`，候选不会自动切换现场。

```bash
python3 -m venv --system-site-packages .venv-sac-training
.venv-sac-training/bin/pip install stable-baselines3==2.9.0 gymnasium==1.2.3
OPENBLAS_NUM_THREADS=2 .venv-sac-training/bin/python tools/sac_training/train.py \
  --footprint /home/xiayh/gkd/gkd_arena/.worktrees/main/doc/navigation-sac-posttraining/sentry-footprint.json \
  --output training-runs/my-sentry-run --steps 160000 --envs 8 --device cuda
```

输出目录必须不存在。固定上游 checkpoint SHA256，`weights_only=True` 读入完整 policy tensors，变换 critic 动作尺度并蒸馏 actor 以减小扩展动作范围的初始偏移；重新建立优化器与回放池，因此不是恢复上游完整训练会话。先以正确半径适应1m/s，再2、3m/s；半径始终不缩小。

训练：16维上游布局、当前固定用户路点、发布帧历史指令、虚拟yaw、世界平移、向量限速/加速度、控制周期与效率/延迟扰动。碰撞是平面真实圆形足迹对墙/矩形/圆柱的扫掠，不是激光中心阈值。半径来源是当前PROTO中立姿态碰撞几何，不是视觉包围盒，也没有叠加安全余量；未覆盖全关节扫掠。

候选 `candidate/{actor.npz,manifest.json}` 包含动作尺度 `[3,3,1.5]`、训练半径/来源和数值导出误差。`baseline.json` 和 `candidate-evaluation.json` 是同一18例固定任务（6几何×标称及两个扰动种子）。对比同时查看完成率、碰撞率、同成功任务耗时和峰值速度，不能仅看平均回报。训练碰撞/成功率来自随机训练回合，不是留出评测指标。

`stage-*.zip`、`replay-buffer.pkl` 保留用于后续迭代；可用 `--resume-policy training-runs/<previous>/stage-3mps.zip` 从本工具上次候选完整policy tensors继续后训练（需同目录candidate manifest证明动作单位一致），重新建立优化器与回放池；不是完整断点恢复。原上游完整 checkpoint 仅作 tensor 初始化，禁止使用不受信任的 SB3 cloudpickle 元数据。

真正接入候选需要显式配置 `--sac-model /opt/robot/GKD.RoboNav/models/<candidate>/actor.npz`，并把任务速度/加速度/半径设为训练规格（3m/s、2m/s²、当前0.312m）。新训练权重没有通过Webots验收前不自动替换。实际物理速度还受电控和电机能力制约。

## 窄道居中与转角后训练

从已启用的v3继续，保持实际半径、动作空间与16维输入不变。训练奖励使用真实通道中心线（仅训练可见）、近壁间隙和方向性制动扫掠；部署时没有额外中心线输入或手写居中控制器。默认55%随机直通道/L/连续折弯任务、45%原随机障碍任务；额外塑形仅作用于带通道标注任务，原任务保持原奖励，包含偏心起点、镜像/朝向/宽度和时序扰动。

```bash
OPENBLAS_NUM_THREADS=2 OMP_NUM_THREADS=2 .venv-sac-training/bin/python tools/sac_training/train_behavior.py \
  --footprint /home/xiayh/gkd/gkd_arena/.worktrees/main/doc/navigation-sac-posttraining/sentry-footprint.json \
  --resume-policy training-runs/sentry-sac-3mps-v3/stage-3mps.zip \
  --reference-model models/sac-sentry-3mps/actor.npz \
  --output training-runs/my-center-turn-run --steps 200000 --device cuda
```

每40000步评估开发18例及原18例，完成/碰撞优先，再兼顾原任务与居中指标，保存所有checkpoint并选择最好一版。停止或超时不能靠居中指标胜出；原任务完成率不下降且碰撞率不增加才允许入选。与当前v3数值核对后才开始训练，不修改运行场景或已启用权重。

独立评测（与开发seed不同）：

```bash
OPENBLAS_NUM_THREADS=2 .venv-sac-training/bin/python tools/sac_training/behavior_eval.py \
  --reference-model models/sac-sentry-3mps/actor.npz \
  --model training-runs/my-center-turn-run/candidate/actor.npz \
  --output training-runs/my-center-turn-run/independent-test --seed 14200 --per-family 20
```

统计平均偏离中线（米及按可横移余量归一化）、贴边时间比例、转角最小车体间隙、完成/碰撞/超时和速度/耗时；同时给双方都成功任务的配对比较，避免成功集合不同导致假改进。新候选不会自动覆盖当前模型。

`--incoming-curriculum` 会在部分L/连续转角任务中采样路点切换前后的非零来速、原方向命令和发布帧历史，训练“先收住旧方向速度再转弯”。初态经最差随机加速度1.5m/s²和0.15s反应时间的制动扫掠筛查，保证物理可恢复；并非用不可能避开的初态训练。可结合`--initial-model <parent>/candidate/actor.npz`从后训练父权重继续，而参考基线仍指定当前已部署v3。父checkpoint和actor数值必须一致。

2026-11-30专项交付：`models/sac-sentry-center-turn`，SHA256 `25d60a59bad1ead92dba71a7334bc0d15e894325f4ba3d60b5b738d9d32b3257`。第三轮90000步由13200/14200开发验证选出；14200已参与反馈，不能继续称最终独立集。冻结后15200专项59/60、零碰撞、1超时，16300通用59/60、零碰撞、1超时。开发选模集仍有碰撞，完整结果/回退/仿真启用记录见Arena `doc/navigation-sac-posttraining/behavior-results.md`。用户明确要求后已配置navigation-denoise现场试用，尚无Webots物理避障独立验收。

## 有限通道与空地目标

`train_behavior.py --expanded-passages --behavior-probability .65 --incoming-curriculum`在旧直通道/L/连续转角之外加入有限双墙、长墙+短墙、长墙+盒/圆柱及空地目标七族。有限墙体前后是开放区域；空地内部无障碍，目标距离包含0.4m量级近点到8m以上远点，方位和初始yaw独立随机，保留原终点减速/低速到达。空地不使用中线塑形，开发评测独立统计，并将其完成/碰撞不回退加入checkpoint准入。其余35%仍为原通用任务。

扩展独立测试加`behavior_eval.py --expanded-passages --seed <新种子> --per-family 20`，共140例；开放目标的居中/贴边指标为空，而非伪造零值。所有原观测/速度单位不变。SAC运行时已按用户要求去掉推理及发布两层几何制动否决，训练环境的真实扫掠碰撞仍保留；MPPI不变。

有限墙专项以入口→出口→开阔区终点三个顺序固定路点定义任务，防止绕到墙外再到最终点被误记为学会穿越。可用`retention.py --reference-model <父actor> --output <新npz>`在新训练种子收集父模型成功动作，再给`train_behavior.py --retention-anchors <npz> --learning-rate .00005`；每32环境步一次训练期actor均值锚定，线上不加载教师或改16维输入。教师数据不使用独立测试轨迹，导出manifest记录数据/实现SHA。
