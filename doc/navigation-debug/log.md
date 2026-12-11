# 记录

## 2026-11-29
- 查明：Rust point_lio_ros已有地形输出；Arena sentry当前仅加载point_lio.yaml。旧sim.launch.py直接持有Webots和轮电机，不能与Arena控制器并用。
- 发现：point_lio_ros失效分支只清空点云和Marker，未撤销grid。
- 当前范围：复用既有算法，补外部输入启动入口和调试地图失效处理。停止的T4压力测试不恢复。

- N1完成：新增external_sensors.launch.py，无真实驱动、无Webots控制器；二维grid输入失效撤销为同范围全未知。曾误将旧C++分类Marker视作缺失，用户明确这是废稿，已撤掉本轮新增分类，保留现行体素/二维命中投影。
- 验证：22项地形分析回归通过；隔离Docker Release构建通过；Rust ROS合成测试通过两次坐标会话、10批地图输出、原扫描时间戳、停更grid全未知和Marker撤销。旧验证日志/tmp/arena-nav-final-ros.log含误恢复分类，不作为最终现行方案验收。最终验证另存。原测试按C++里程计时间验证；Rust为IMU频率输出，改为核对实际输入扫描结束时间。

- 纠正范围：以当前Rust输出与最新用户约束为准；红黄绿通行分类不恢复。撤销本轮新增Cell、分类渲染、2500格分类预算和新猜测的车体长宽高；保留外部输入启动、倒置IMU安装、二维grid停更撤销。

- 最终验证：移除废稿分类后重新Release构建并安装，隔离ROS两会话各460里程计、10批非空地图、无分类Marker、停更grid全未知、原时间戳与重置回归通过（/tmp/arena-nav-current-ros.log）。地形/观测过滤/协议64项Rust测试通过；复制的ROS工具链没有clippy组件，未完成Clippy，不宣称通过。
- N2完成：完整sentry临时场景15批非空体素和grid，地图诊断dropped_updates=0，探针通过，未运行原生电控。Arena只更新sentry程序及navigation-debug模板快照，正式场景保持停止；证据在Arena doc/navigation-debug/verification.json。
- 下一步：当前主线的二维投影/过滤到规划器接口与底盘速度接口仍未实现；不能根据旧Nav2模板或废稿分类宣称可自主导航。

## 2026-12-02 / N3 传统导航限定
- 按用户最新要求，暂时禁用强化学习导航；Arena及worker只接受mppi，Dispatch拒绝sac，不加载策略或静默替换。保留模型与训练文件，未改动外部Arena场景和正在运行的进程。
- 保留传统规划发布前的最新观测动作/制动检查；未更改感知去噪模型。
- 验证：MPPI及执行相关64项unittest通过，三个修改脚本编译及diff检查通过；直接构造SAC Dispatch明确报错。未进行物理场景效果验收。
- 后续仅评估传统在线环境表示、局部路径搜索、全向控制及障碍响应，不继续训练SAC。外部启动参数若仍指定sac，须改为mppi。
