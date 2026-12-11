# 提纯计划

| id | title | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| P1 | 隔离本地ROS层并保全官方源码 | codex | Cargo.toml/.lock、legacy/ros2、README | completed | — | cargo metadata无ROS，官方树哈希一致，迁移文件字节一致 |
| P2 | 原生LIO与栅格运行管线 | codex | src/robonav、terrain_map/grid、configs | completed | P1 | 原生输入/重置/有界验证/地图测试及CSV回归 |
| P3 | Arena原生输入接入与交接 | codex | Arena tools/navigation/原生程序配置、文档 | completed | P2 | 完整sentry隔离仿真输出tracking及非空黑白栅格，无ROS进程 |
