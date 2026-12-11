# 骨架执行计划

| id | title | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| T1 | 创建独立 Rust 库并接入构建 | codex | Cargo.toml, Cargo.lock, src/terrain_map, README, doc/terrain-map | completed | — | Cargo release/fmt/clippy通过；ros2容器colcon识别cmake，3 packages finished，terrain_map库构建成功 |

| T2 | 体素核心与异步并行运行层 | codex | src/terrain_map, Cargo.lock, 文档 | completed | T1 | 13项测试宿主与容器均通过；fmt/clippy通过；3包colcon构建通过；1/2/4线程耗时留档validation.md |

T2范围：同步体素核心、帧内Rayon并行、Tokio有界输入/命令/快照/关闭。几何、隧道及通行性在后续阶段实现，不以占位结论替代分析。

| T3 | 接通Point-LIO观测体素增量 | codex | src/map_updates, src/point_lio, src/terrain_map, 文档 | completed | T2 | 48项相关回归通过；4场景回放字节一致；容器27项协议/地形回归及3包构建通过；证据observation-interface.md |

| T4 | 完整链路延迟、资源与持续压力验收 | codex | examples/chain_stress.rs, tools/terrain_map_stress, results及文档 | pending | T3 | ros2容器Release运行1k/10k/20k点10Hz、持续旋转、主观测路径分段与超速背压；记录分位延迟、CPU/RSS、积压、TTL/窗口/容量事务断言 |

T4已按用户要求停止：已完成的链路/持续/隔离/背压/窗口数据保存在results/chain-stress；默认20万格容量例程尚未执行，完整压力验收未完成。不要自动继续。

| T5 | 多层几何、配置化通行性与车体碰撞 | codex | terrain_map几何/分析模块、Tokio接口、测试与文档 | completed | T3 | 宿主及容器44项地形/协议测试通过（含17项新分析测试）；fmt/workspace clippy通过；容器colcon构建与低通道示例通过，见results/analysis；不恢复T4 |

T5范围按最新用户要求简化：不识别隧道语义，普通墙体/净空检查覆盖低通道；动态障碍和Nav2只设计接口边界，不在本轮实现。

| T6 | 实时观测接入与RViz验收 | codex | point_lio_bridge C ABI/ROS发布、bringup配置/launch、工具/文档 | completed | T5 | Rust桥接/重置/背压/ABI测试、合成ROS端到端地形输出、容器构建及RViz配置加载 |

T6人工验收清单：checklists/T6-rviz.md。机器人示例尺寸必须显示并可配置；不冒充实际底盘参数，不将未知涂成可通行。

T6技术接入已完成：本次重新执行标准colcon（5包）、55项地形/协议/桥接测试、倒置初始化回归及合成ROS端到端检查通过。RViz配置可加载。verify_checklist: checklists/T6-rviz.md。实际尺寸与场地效果由用户后续验收，未宣称通过；恢复时雷达网口未出现，不重复宣称当前已在线。
