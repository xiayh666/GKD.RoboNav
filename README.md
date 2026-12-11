# GKD.RoboNav

原生 Rust 激光雷达与 IMU 定位建图。主工作区不依赖 ROS2、Nav2、RViz 或 colcon。

```bash
cargo build --release -p robonav
cargo test --workspace --release --lib --test fusion
cargo test --release -p robonav -p terrain-map -p observation-filter -p map-updates
cargo clippy --workspace --all-targets -- -D warnings
```

## 模块

- `src/point_lio`：Point-LIO融合定位和在线点云建图。
- `src/map_updates`：带源会话、序号、时间及逐点射线原点的共享观测协议。
- `src/observation_filter`：高度、密度和跨帧持续性过滤。
- `src/terrain_map`：局部观测地图和黑白二维投影，保留已有库接口。
- `src/robonav`：配置、输入校验、会话管理、上述模块的原生运行管线及可执行入口。

当前主线是 LIO → 观测过滤 → 三维观测地图与二维命中栅格，并通过 Python 适配器提供人工路线引导和 MPPI 局部控制。早期被否决的射线导航实验保存在 `legacy/rejected-ray-navigation`，不参与构建。

## 原生输入输出

```bash
target/release/robonav --config configs/sentry.json < scans.jsonl > results.jsonl
```

每行输入一个schema_version=1扫描包，包含generation、sequence、begin_ns/end_ns、points（xyz_m/offset_ns）和imu（time_ns/gyro_rad_s/acceleration_g）。这是传感器时间，不是墙钟；IMU必须覆盖扫描末端。程序输出每个扫描的状态、源时间、IMU位姿及栅格。详细字段见[运行契约](doc/native-core/使用说明.md)。

`grid`中100表示点云命中、0表示无命中；无命中不代表已知可通行。原生程序不伪造时间、位姿或未采样点。来源停更由传输适配器显式撤销旧输出。

## Arena 仿真

Arena通过`tools/arena_source.py`在机器人隔离环境内读取已声明的雷达接口，直接驱动原生robonav。无需Docker镜像或ROS桥，也不接管Webots步进和轮电机。`configs/sentry.json`对应Arena当前顶部倒置MID-360安装；更换安装时需相应修改配置。

Arena现有navigation-debug场景已切换到此入口。接入与验收说明见[原生提纯记录](doc/native-core/log.md)。

## MID-360 官方包

`src/livox_ros_driver2`官方子模块原样保留；已有固定SDK位于`build/livox-vendor/Livox-SDK2`，同样未修改。官方driver2本身是ROS包，保留它不代表主工作区依赖ROS，也不代表本轮已实现独立SDK实机采集器。后续硬件接入在官方SDK外部适配，不能改写官方包冒充原生实现。

本地旧ROS适配代码和所有未提交成果保存在[legacy/ros2](legacy/ros2/README.md)，不参与当前构建。官方源码与迁移文件一致性记录见[preservation.json](doc/native-core/preservation.json)。

历史滤波基准与真实数据验收边界仍见[核心库说明](src/point_lio/README.md)；本轮未修改滤波算法，也不宣称实车导航完成。

## 当前导航方式

导航运行入口仅允许`--local-controller mppi`（默认），暂时禁用SAC强化学习导航；旧`--local-controller sac`参数会明确报错，不静默切换。模型和训练代码保留供研究对照。当前传统基线为在线局部栅格搜索与全向MPPI，并在发布前检查最新观测下的动作及制动轨迹。此开关不改变既有感知去噪模型，不代表避障效果已经验收。

导航使用人工路线引导 MPPI；普通规划失败时使用局部 A* 作为备选，动作发布前复查碰撞和制动。地图清除已有仿真实验，动态目标预测尚未接入当前主线。设计与阶段记录见[原生导航设计](doc/native-navigation/design.md)。

交互清除验收：`python3 tools/arena_clearing_lab.py`，在Webots中拖动箱体、在本地页面观察真实地图，详见[Arena验收说明](doc/native-navigation/arena-clearing.md)。
