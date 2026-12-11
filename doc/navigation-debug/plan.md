# 执行计划

| id | title | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| N1 | 外部传感器启动入口和失效地图撤销 | codex | bringup/launch、point_lio_ros/display、terrain_map/analysis、测试 | completed | — | 隔离ROS启动/停更回归，Rust地图测试 |
| N2 | Arena sentry开启局部地图调试 | codex | Arena tools/navigation、sentry程序配置、交接 | completed | N1 | 临时完整sentry场景输出定位、非空地形与grid，无原生电控 |

| N3 | 暂时禁用强化学习导航入口 | codex | arena_source、route_worker、route_dispatch、README | completed | N2 | 传统导航/执行回归、SAC入口明确拒绝 |
