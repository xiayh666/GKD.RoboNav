# T6 RViz验收清单

- [x] 合成CustomMsg/IMU输入后，Point-LIO位姿及terrain体素/地形格均出现。
  - 证据：results/rviz/synthetic-summary.json，两会话各23个位姿、11批非空体素及地形显示。
- [x] 自动检查输出frame/stamp/有限值、三态编码及配置图例。
  - 证据：results/rviz/rust-tests.log及synthetic-summary.json；实机记录live.json中无自由空间证据时未出现绿色。
- [x] 重置/时钟回退撤销旧会话显示；背压不伪装完整地形。
  - 证据：Rust桥接测试、合成terrain_epoch_reset及terrain_stale_withdrawal通过。
- [x] 容器标准colcon构建与launch安装/参数检查通过。
  - 证据：results/rviz/build.log，5 packages finished；launch-args.log。
- [x] RViz配置可加载，观测体素、三态地形、法向、轨迹和当前位姿显示项存在。
  - 证据：results/rviz/rviz-load.log；当前配置加载无错误，初次实机消息记录initial-live-summary.json及live.json。
- [x] 倒置初始化保持世界Z向上，地面/顶棚高度与净空正确，固有外参不额外翻转。
  - 证据：results/rviz/inverted-init.log，对MID-360平移外参及上下表面增加断言。

技术接入验证通过。下项属于用户实际场地验收，尚未完成：

- [ ] 用户确认：按实际机器人尺寸配置后，平地、墙体、低顶、台阶显示与场景对应。

本次恢复时ROS容器已停止、主机未出现原有线网卡；已恢复容器并完成合成测试及RViz配置加载，未重新取得雷达实时数据。此前实机记录不替代本次重新验收。
