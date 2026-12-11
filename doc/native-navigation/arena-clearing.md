# Arena交互地图清除验收

本工具启动独立Arena runtime及真实Webots场景。点云来自场景MID-360，经过当前原生Point-LIO、观测过滤和terrain_map；不把物体真值写进地图，不靠重启或手动删除体素模拟清除。机器人保持静止，不启动电控、不发送导航任务，不修改正式Arena项目。

## 启动

Arena主服务17900需可读取sentry定义。工程根目录执行：

```sh
cargo build --release -p robonav
python3 tools/arena_clearing_lab.py
```

默认Arena源码目录为`../gkd_arena/.worktrees/main`对应本机绝对路径，可通过`--arena`指定。独立runtime端口17904，地图窗口http://127.0.0.1:17905。Webots窗口自动出现，地图窗口可自行在浏览器打开。终端Ctrl-C停止本次实验及其物理场景。

`--prepare-only`只生成临时配置；`--headless --seconds 8`可检查启动/退出，但不能代替人工交互验收。临时配置与日志目录启动时打印。不会启动任何模型训练或SAC推理。

## 操作

在Webots选择橙色`move-box`，Shift＋左键拖动沿地面移动，也可以展开左侧场景树对应Solid的translation精确修改坐标；蓝色`occluder`同理。无需停止或重新加载场景。官方说明：https://cyberbotics.com/doc/guide/the-3d-window 。不要拖动雷达机器人，否则定位变化会干扰本次地图实验。

1. 保持箱子静止，确认地图出现其回波，且状态tracking、sequence递增。
2. 移开箱子，观察旧位置是否在TTL过期之前清除，新位置是否出现。
3. 将箱子放回；将蓝板移到雷达与箱子之间，检查被遮挡部分不会因没有命中立即清除。
4. 移开蓝板或箱子，重复慢移、快速换位、长时间静止后再移动。

地图黑格是实际命中投影，白色仅表示无命中，不是已知自由；蓝点为估计IMU位置。当前未叠加物体真值；Webots画面与地图坐标系不同，比较时用机器人与物体相对位置。网页暂停只暂停显示，不暂停物理或算法；恢复后取最新输出。

## 实验专用配置

只在临时native.json中启用integrate_observation_rays；max_age=120秒、min_voxel_points=1、min_frames=1，避免默认跨帧持续性门槛掩盖新目标。保留原高度过滤。神经降噪关闭，不启动底盘控制。正式sentry配置不变。自由证据沿用+2/-1、[-8,8]，占据饱和后最多需要9批有效自由穿越转为自由；不会因静止历史无限增加等待时间。

过滤后仍必须有命中后方的有效射线才会清除；只有空点云不能证明自由。当前占据分辨率0.1m、没有额外端点保护带，真实噪声及性能还需评估。只在主机本地监听；不提供外部远程访问控制。

## 本次验证边界

已检查GUI场景含箱体/遮挡板、真实输入tracking及非空栅格；浏览器轮询和暂停无JS错误；正常headless启动/退出通过。人工拖动后的清除质量待用户验收，不能以这些检查宣称通过。见checklists/arena-clearing.md。

## 当前运行契约补充

实验复制雷达PROTO，令minRange=near=0.01；仅此实验配置的可信+inf输出schema2 free_rays，普通配置不假定所有无回波为空。未命中射线不参与LIO匹配或建图。schema2另携带最近500ms真实IMU样本；重复历史不二次融合，点云跳帧但IMU覆盖完整时不断开定位。v1仍保留原连续性要求。

地图页显示clearing的enabled/raw_rays/free_rays/cleared_samples，以及resets、input_skipped_scans、imu_bridged_gaps。页面每100ms拉取紧凑地图/诊断，同帧不重画；物理/传感器没有新帧时不插值伪造。

新free接口的时间校验已统一为1ns容差，避免浮点帧末舍入触发InvalidUpdate及反复初始化。12秒真实记录89帧tracking、零重置，证据results/input-continuity/live.json。重新加载浏览器可看到新诊断字段。

定位默认隔点采样，但清除启用时已独立保留被抽样跳过的有效命中射线，`raw_rays`统计完整有效命中，而非定位点数。高度过滤后的`geometry_points`仍可能远少于射线数。当前修正需人工再移动箱体复验；仅重启导航造成的清空不算通过。

## 路线与电控验收
`python3 tools/arena_clearing_lab.py --with-control`启用既有RoboCtrl及导航执行链，仍只作用于独立仿真机器人。进入http://127.0.0.1:17904的Arena导航窗口编辑路线和MPPI参数。不开该参数仍是纯地图实验。电控在线与底盘实际获力/行驶须分开验收，无任务时no_force/command_enabled=false属于待接管状态，不能据此声称物理运动正常。

当前runner已按用户要求恢复已有神经网络滤波，不再传--no-denoise；模型读取原有累计地图3D证据，Arena默认去噪显示。此前纯地图实验“神经降噪关闭”的描述仅代表历史实验配置。
