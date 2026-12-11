# 动态环境与后续Nav2接入边界

## 当前决定

用户要求环境变化与动态障碍留有扩展位置，本轮不实现目标跟踪或Nav2插件。当前先完成可配置的地形几何/车体碰撞：墙是普通障碍，已知低通道因机器人高度超过净空而禁行，不再识别“隧道”形状。机器人参数不写死。历史文档中的双墙/顶棚语义检测方案已被这一决定替代。

## 需要保留的三类信息

1. 地形几何：支撑面、坡度、台阶和顶棚。这些是可更新的环境估计，不等于永不改变的静态地图。长期稳定性判断属于后续证据维护，不能只凭“像墙”就永久固化。
2. 障碍观测：每次回波的采样时间、世界系起点/终点、会话及序号；后续维护带衰减/清除的占用状态。无需在当前API里提前伪造速度、track_id或动态/静态标签。
3. 业务规则：人工Forbidden独立管理，直到修改、删除或坐标会话失效；不能由自由射线或普通TTL清掉。旧TunnelHint保留兼容，只是元数据，不再触发特殊隧道分类；若要人工强制禁行使用Forbidden。

最终几何评估可以组合这些原因，但不能把它们破坏性地合成一份永久二值障碍图作为唯一输出。SurfaceSnapshot及逐观测信息继续可用，TerrainSnapshot只是派生结果。

## 动态障碍的后续更新语义

- 标记：命中产生带时间的占用证据；单次命中不证明永久结构。
- 清除：新射线明确穿过原位置，可更新该位置自由证据；使用逐回波真实起点，不能对整张累计点云虚构一个射线起点。
- 遮挡/无回波：没有命中不等于有清除证据。不能把被近处障碍挡住的后方清空。
- 过期/离开窗口：当前实现退回Unknown；后续衰减的参数与地面几何保留时间分开配置。TTL不是“障碍已经离开”的证明。
- 几何去残影：后续自由证据也必须使被穿透的旧表面样本失效/重拟合；只清占据而保留几何旧墙，仍会在下游重新标记障碍。当前surface仅按窗口和max_age维护，这个能力尚未实现。
- 帧/会话：Reset或丢序使关联视图失效，旧会话坐标不能继续当作当前障碍坐标。iVox的LRU淘汰始终不是环境删除。

当前`integrate_observation_rays`默认关闭；即使开启，证据累积、几何TTL和缺少主动样本清除也不等价于完整动态障碍处理。现阶段不宣称动态障碍残影已解决。

## 时间、版本与所有权

- Observation保留每点sensor time、origin和endpoint。派生TerrainColumn仍保留Observation，不降级为无时间的坐标数组。
- SurfaceLayer保留first_observed/last_observed；Assessment保留实际车体碰撞证据的collision_time_range，分析重算不能把旧障碍的时间刷新成当前时间。
- TerrainSnapshot的time是源地图时间，source_revision/session标识源版本；is_current检查当前性。旧Arc可用于回放，但不能被当作当前导航结果。
- 当前MapUpdate时间是生产源的秒时钟，不保证Unix纪元；ROS适配器必须明确维护sensor time与ROS stamp的映射。不能直接把任意相对秒数当ROS绝对时间。
- Mapper维护可变状态，分析基于一致快照；Tokio只排队调度，Rayon计算几何。未来动态证据维护单独模块，与分析通过同一版本快照或明确增量边界关联，不共享裸可变地图。

## Nav2适配层的约束

Nav2本身有Obstacle/Voxel等代价地图层，以及标记、射线清除和Keepout功能；实际选哪种适配方式等后处理接口确定再决定。

- 地形约束、短时障碍、人工禁行分别输出/合并，保留理由与时间。移动物体不能写入只增不减的地形禁行底图。
- 消息明确frame、stamp、原点、分辨率、范围、版本，以及Unknown/Free/Occupied或原因；栅格占用值不能冒充校准概率。
- 更新必须覆盖旧障碍位置和新位置，支持撤销旧标记；只发布新障碍会留下残影。全量快照可以跳过中间版本；增量需检测丢序并支持完整重同步。
- 动态层只撤销自己贡献的代价，不能擦掉人工禁行或其他层的障碍。层组合采用max时，一个层清空自己也不能消除另一个层留下的致命代价，必须防止重复固化。
- 区分原始障碍和已按机器人足迹扩张的通行结论，避免后续Nav2再重复膨胀。当前assess采用矩形外接圆，属于保守的机器人相关结果，不是原始障碍格。
- 本轮不承诺输出OccupancyGrid或点云就能完整处理三维净空、清除和多层地面。地形后处理负责按当前支撑层进行二维投影，不能把所有高度简单压平。
- 将来可能增加速度估计/预测占用；当前不制造预测字段，不把Nav2普通障碍层说成已有运动预测。

参考：[Nav2 Jazzy Costmap](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/)、[Obstacle标记/清除](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/obstacle/)、[Voxel层](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/voxel/)。observation_persistence是观测缓存寿命，不应解读为已标记格到时自动清除。

## 后续应增加的验收场景

移动物体旧位置清除/新位置标记；暂时遮挡不误清；无回波与射线穿过区别；TTL回未知；自由证据清除旧几何；人工禁行不被清除；Reset/断流/丢序；Nav2层合并与旧范围更新；消息延迟不能刷新旧障碍时间。这些是后续验收清单，本轮未执行动态识别或导航联调。
