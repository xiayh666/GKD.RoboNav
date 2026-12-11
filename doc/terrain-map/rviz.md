# RViz地形验收

> 历史方案：本文描述旧C++适配器及已废弃的红黄绿通行分类，不作为当前开发或验收要求。现行Rust链路见[导航调试记录](../navigation-debug/goal.md)。2026-11-29明确保留历史资料，不恢复分类显示。

## 启动

在ros2容器的Bash、工程根目录执行：

```sh
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch gkd_nav_bringup terrain_map.launch.py
```

会同时启动官方MID-360驱动、Point-LIO及后台terrain_map服务、RViz。雷达初始化时保持静止。先停止旧的Point-LIO/驱动launch，避免两个发布者同时占用雷达或同一TF；如果单独驱动已经提供CustomMsg点云和IMU，可追加`start_driver:=false`。不要同时再启动一套Point-LIO。

仅运行后台：追加`rviz:=false`。原`point_lio.launch.py`仍默认关闭地形，可通过`terrain:=true rviz_config:=...`手动启用。

雷达当前倒置安装：Point-LIO在静止初始化时根据内置IMU的重力方向对齐世界坐标，odom的Z轴仍向上。雷达和内置IMU一起倒置，不改变二者固有外参，不能额外将`lidar_to_imu_quaternion`旋转180°。`imu_height`仍填IMU到支撑面的正高度，不取负。当前发布的是IMU位姿，尚无底盘`base_link`安装变换；底盘朝向需要独立配置，不能仅凭重力确定。

## 必须核对的参数

配置：[terrain_map.yaml](../../src/gkd_nav_bringup/config/terrain_map.yaml)。当前长0.6m、宽0.6m、高1.0m、IMU离地0.8m只是示例，窗口标注EXAMPLE。请替换实际机器人长宽高、IMU距支撑面的高度、安全裕量、台阶/坡度/粗糙度限值，然后将`robot_parameters_are_examples`设false。未装到底盘时可先验收体素和表面显示，不能据示例红格判定底盘通行性。

源配置修改后可只构建bringup，或启动时直接传入源文件以免误读旧安装副本：

```sh
ros2 launch gkd_nav_bringup terrain_map.launch.py \
  terrain_params:=/workspace/GKD.RoboNav/src/gkd_nav_bringup/config/terrain_map.yaml
```

距离/高度单位米；配置里的坡度使用度，进入Rust后转为弧度。默认分析间隔1秒，ROS显示轮询2Hz；私有Rayon线程2个，输入FIFO容量4。`input_capacity`在这个桥接服务中至少2，以容纳显式Reset及首批观测。地形计算不会在LIO线程中执行。

## 画面含义

| 显示项 | 含义 |
|---|---|
| Observed terrain voxels | `/terrain_map/voxels`，观测体素的质心点云，按相对高度辅助着色 |
| Terrain assessment and status | `/terrain_map/markers`，三态格、法向、足迹和图例 |
| 红格 | 存在坡度、粗糙度、台阶、净空、车体碰撞或人工禁行原因 |
| 黄格 | 支撑面、足迹或车体自由空间证据不足；不是可通行 |
| 绿格 | 当前几何检查通过，且射线地图观测到了车体体积自由空间 |
| 蓝色短线 | 拟合表面法向；采样不足/退化不强行画法向 |
| 蓝色圆圈 | 覆盖矩形所有偏航角的保守外接圆足迹，不是实际矩形边界 |
| Motion trajectory / Current pose | 原有Point-LIO轨迹与当前位姿 |

图例显示当前版本/会话、红黄绿数量、台阶/净空/碰撞格数、分析与渲染耗时、更新拒绝数和显示裁剪数量，以及实际使用的机器人参数。法向和图例可在MarkerArray的Namespaces中分别关闭。Fixed Frame为odom。

墙体按普通车体碰撞判断；顶棚净空相对当地支撑面计算，接触安全包络也算碰撞。不识别“隧道”形状。地形格目前围绕当前IMU高度推算的支撑高度查询；高度差大于关联容差、远处不同楼层或长坡高差可能保持未知，不强选最低/最高表面。

默认只显示半径5m内最多40000观测体素、2500地形列，截断在图例中标明；显示预算不删除源地图。观测质心的颜色不等于地形格通行状态。没有显示的区域也是未知，不是空闲。

## 数据和失效行为

Point-LIO通过不透明C ABI句柄转交已有ObservationBatch Arc，保留逐点时间和原点，Rust内直接共享到terrain_map。后台按序融合，异步分析后才导出固定布局显示数组；C++只做ROS消息与图形元素。

`/terrain_map/voxels`是累计观测的可视化快照，不是原始扫描，消息头时间表示源地图时间，不表示每个历史点都刚刚观测到。它不携带清除所需全部射线信息，不能直接拿来作为Nav2动态清除源。Nav2后续适配继续遵守[动态环境边界](dynamic-obstacles.md)。

队列满/融合拒绝使当前显示失效，下一批显式重同步，不假称所有批次均已融合。LIO时钟回退或重置撤销旧会话显示；输入停更超过max_input_age（默认2秒）发布空点云并删除旧Marker，只保留状态提示。丢失的观测不补造，地图窗口/TTL退未知也不等于动态清除。

`/point_lio/diagnostics`新增`terrain_map/analysis`条目，含状态、源版本、generation、接收计数、拒绝/失效计数、分析显示耗时及裁剪数量。`compute_ms`包含分析排队及渲染，不是完整LIO到导航延迟。

## 可复验检查

```sh
# 仅向隔离测试话题发布，验证C ABI、体素/格、时戳、重置与停更撤销
python3 tools/test_point_lio_bridge.py --terrain
# 观察正在运行的实机显示话题，不记录原始传感器数据
python3 tools/terrain_map_probe.py --seconds 12
```

合成数据与实机记录见results/rviz。人工最终验收见[清单](checklists/T6-rviz.md)；本轮不承诺动态残影已解决，也未输出Nav2代价地图。
