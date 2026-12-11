# 开发记录

## 2026-11-12 / 骨架
- Scope：先搭建库和构建入口，再讨论算法；不加入未经讨论的地图或通行性实现。

- Done：创建terrain-map空库、普通CMake构建入口，加入Cargo工作区及README；不引入算法、ROS封装或Point-LIO依赖。
- Verify：宿主Cargo release、fmt和workspace clippy通过；实际ros2容器colcon全工程构建成功，3 packages finished，terrain_map编译0.50s。
- Requirements：全向轮底盘，需考虑车体净空和台阶；隧道明确禁止通行，独立于几何通过能力。具体识别来源与机器人参数待讨论。
- Next：骨架构建完成；讨论三维地图表达、通行性分层与隧道禁行规则，不擅自确定识别算法。

## 2026-11-12 / T2 体素与异步并行底座
- Done：同步Mapper、8³稀疏块、逐射线DDA、未知/自由/占用证据与老化/局部窗口；帧内私有Rayon池并行、块位图合并、命中优先的确定性提交；COW快照。
- Done：调用方Tokio runtime、有界mpsc、非阻塞拒绝返还原帧、回执、watch完整版本快照、人工提示/强制禁行框管理、关闭排空。最多一个blocking计算在途，内部CPU工作并行，不创建全局runtime或全局Rayon池。
- Fix：吞吐场景发现精确负方向格边界端点可能被DDA跨越，增加归一化t=1终止并补充回归。
- Verify：9地图+4运行测试在宿主及实际ros2容器均通过；fmt/workspace clippy -D warnings通过；online示例及colcon3包构建通过。无修改Point-LIO算法。
- Performance：容器独立Release测量，5个稳态样本：10000射线1/2/4线程中位38.986/22.287/15.322ms；20000射线75.109/41.132/27.208ms。完整测试范围和限制见validation.md，原始记录在results/。
- Decision：Tokio负责调度，Rayon负责帧内计算，提交保持串行。当前Tokio最低Rust要求1.85，更新terrain-map元数据，容器1.99.1满足。队列不静默丢帧，超限整帧回滚；人工提示不是自动隧道判断。
- Next：本阶段底座完成；后续扩展表面几何统计、地形与隧道识别，以及Point-LIO射线原点适配。尚未输出自动通行结论，未完成整个地形分析功能。

## 2026-11-12 / T3 Point-LIO观测增量接入
- Done：新增纯std map-updates协议；Point-LIO按源体素分组全部距离接受回波，在插点筛选前导出逐点世界原点/终点、帧末位姿、会话及序号。失败不消费序号，reset推进epoch。
- Done：terrain_map主入口MapUpdate，直接复用源键和Arc样本，独立表面几何视图；射线占据积分默认关闭。丢序显式失效并要求Reset；旧源回滚与排队旧会话人工标注受保护。同会话重同步保留标注，新坐标系清空旧标注。
- Verify：宿主48项相关回归、fmt/clippy通过；实际ros2容器27项协议/地形测试及colcon3包构建通过；5格iVox示例地形视图49/91/133格。静止/旋转/饱和旋转/恢复4场景回放与既有基线字节一致，filter.rs/map.rs未改。详见observation-interface.md与results/observations-*。
- Decision：上游导出观测，不把LRU淘汰作为环境删除。保留legacy world_points及低层射线接口，不假称整个生产流程零拷贝或已经完成隧道分析。
- Next：接口阶段完成，后续实现表面几何、地形与隧道识别；真实传感器接入及本次额外导出开销仍需验证。

## 2026-11-12 / T4 接入链路性能验收（进行中）
- Scope：新增独立Release合成压力入口及Linux进程资源采样工具，不改生产算法。固定节拍累计滞后、处理耗时及提交回执独立记录。
- Interim：ros2容器1k/10k点各600帧10Hz已完成；20k点输入已确认无法维持10Hz，后续完整结果统一记入chain-stress报告。正在进行3000帧持续旋转和隔离/背压/窗口/容量测试。

- 用户停止测试：T4停止后转入MID-360接入；已保存10组测量，capacity_stress仅编写未执行，不宣称完整性能验收完成。

## 2026-11-12 / T5 配置化地形与车体碰撞

- 完成：纯Rust派生多层水平网格、协方差平面拟合、退化/采样不足判断，输出法向、坡度、正交残差、支撑层及净空；矩形外接圆足迹检查台阶、墙体、低顶和人工禁行。连续坡面在相邻平面边界比较，不按格中心高度差误报台阶。
- 配置：AnalysisConfig管理几何/预算；RobotConfig显式给出长宽高、IMU高度、安全裕量和通过能力，不预设真实机器人尺寸。同步Mapper::analyze和异步handle.analyze复用私有Rayon池，分析不改变原始地图，不隐式每帧重算。
- 决策调整：最初实现了双墙顶棚/朝向/连续长度检测；用户明确机器人高于场地低通道后，删除专用隧道检测与所有相关参数、接口及测试，统一按普通墙体与车体净空判断。TunnelHint保留旧接口兼容但仅为提示元数据，人工Forbidden继续独立生效。
- 动态架构：用户明确动态环境问题本轮无需实现，但需为后处理和Nav2留空间。新增dynamic-obstacles.md，区分可更新几何、带时间障碍证据、人工规则；明确主动清除、旧几何失效、遮挡、未知、层合并、增量撤销、版本和坐标时钟要求。未实现目标跟踪、射线主动清除旧表面或Nav2插件。
- 时间契约：派生列继续保存完整Observation；表面保留first_observed/last_observed，碰撞查询保留collision_time_range，不用分析时刻刷新旧障碍。source_revision/session/time及is_current支持识别旧结果。
- 验证：宿主terrain-map/map-updates 42项测试通过（含15项新分析测试）；workspace all-targets clippy -D warnings及fmt通过；容器terrain_map colcon构建通过。合成示例顶棚2m、车高2.3m，输出Blocked及LowClearance/BodyObstacle。测试覆盖墙列缺地面、低顶无需双墙、配置变化、允许台阶、完整自由体积放行、过期退未知及旧证据时间不刷新。
- 边界：默认不积分射线时，平整无障碍观测仍可能Unknown，不能直接用于导航放行。当前surface按窗口/TTL维护，不能据此声称解决动态残影。实机ROS地形输出与Nav2后处理尚未接入。T4压力测试未恢复，本轮未提交commit。

- 最终复核：容器terrain-map/map-updates同样42项通过；日志保存results/analysis/。标准colcon构建1包通过（1.95s）；当前Cargo编译进度写到stderr属于正常输出。T5完成，动态障碍仅完成架构约束，未进行动态导航验收。

## 2026-11-12 / T5 收尾复核
- 回到导航工程主线，未修改另一个项目。
- 修正顶棚与车体安全包络恰好接触时的比较边界，拒绝地面容差覆盖整个车体的无效配置；实际自由空间查询增加逐体素预算计数。
- 补充两项回归后宿主及容器均44项通过（17项分析测试），fmt/workspace clippy通过。最终日志更新results/analysis。
- 地形几何与碰撞库阶段完成；动态障碍仅保留架构边界与观测时间，不提前实现跟踪/动态清除/导航插件。实时ROS地形输出尚未接入，本轮改动未提交。
- 最终容器colcon复核：terrain_map构建成功，1 package finished [1.81s]。

## 2026-11-12 / T6 实时地形与RViz技术接入
- 完成：Point-LIO通过不透明C ABI观测句柄共享原生Arc到terrain_map；Tokio有界调度及私有Rayon执行融合/分析，C++仅转换ROS消息。增加体素PointCloud2、三态Marker、法向、保守足迹、配置图例及诊断；提供统一terrain_map.launch.py和RViz配置。
- 失效行为：背压/丢序使显示失效并显式重同步；会话重置撤销旧显示；停更超时清空旧点云及Marker。源时间/版本保留，显示预算裁剪不删除地图。
- 倒置安装：检查现有重力初始化，未改滤波算法及固有外参。补强倒置回归，验证世界Z向上、MID-360平移外参及地面/顶棚净空；文档说明IMU离地高度仍为正，base_link安装变换需独立配置。
- 本次复验：标准colcon 5包通过（1.10s）；55项地形/协议/桥接测试通过，倒置单项通过，fmt与diff检查通过；合成ROS两会话各23个位姿，11批非空地形/体素，时间戳、重置、停更撤销和示例配置显示断言通过；RViz配置加载无错误。证据在results/rviz/。
- 实机证据：此前短时实机消息记录保存在initial-live-summary.json及live.json，不能替代通行性精度验收。本次恢复时容器已停且有线网卡未出现；已启动容器进行合成检查，未再次启动雷达驱动或宣称雷达在线。
- 后续：用户按实际尺寸调整terrain_map.yaml并在场地验收。技术接入清单通过，人工场地项待验收。动态清除/Nav2仍未实现，T4压力测试未恢复，未提交commit。
