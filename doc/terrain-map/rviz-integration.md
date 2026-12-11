# 实时地形与RViz接入设计

> 历史方案：本文描述旧C++适配器及已废弃的红黄绿通行分类，不作为当前开发或验收要求。现行Rust链路见[导航调试记录](../navigation-debug/goal.md)。2026-11-29明确保留历史资料，不恢复分类显示。

Point-LIO通过新增C ABI导出一个不透明观测句柄，内容是已有ObservationBatch的Arc；C++只转交句柄，terrain桥接克隆Arc后调用方释放，不让Rust默认布局跨ABI。原plio_scan接口保持兼容。定位计算继续独占LIO句柄；terrain服务句柄内部同步，允许提交线程与显示定时器并发使用。

terrain服务拥有一个桥接层Tokio runtime，复用TerrainRuntime的有界FIFO与私有Rayon池。成功定位观测先显式Reset再按序提交；队列满拒绝、地图融合错误或LIO重置立即清空有效显示，下一批从显式Reset恢复。无法重放的批次不伪装成已融合。分析按可配置周期发起，不每个点计算时触发，不让几何分析阻塞LIO工作线程。

分析及降采样显示在Rust后台完成，C ABI只拷贝固定布局的可视化数组。显示限制与地图容量独立，截断标明数量；点云是观测体素质心，地面格按当前机器人估计支撑高度查询，保留Blocked/Unknown/Traversable三态与原因。渲染结果标记源会话、版本、传感器时间。Reset、错误、输入失联时撤销旧标记；普通窗口/TTL仍不是动态障碍处理。

ROS薄层发布PointCloud2和MarkerArray，保留既有Odometry/Path/TF。使用odom系与扫描原始ROS时间，通过每会话的输入stamp和相对sensor time建立锚点；不能将任意相对秒当Unix时间。图形元素只用于验收，不输出Nav2最终成本地图。源几何与已经考虑足迹的判断分开显示，避免后续误用或重复膨胀。

新增terrain_map.yaml，所有机器人尺寸和限值显式列出；默认值仅是示例，显示图例包含这些参数。保留point_lio.launch.py默认不启用地形；terrain_map.launch.py启用地形并加载专用RViz配置。动态环境边界继续以dynamic-obstacles.md为准。
