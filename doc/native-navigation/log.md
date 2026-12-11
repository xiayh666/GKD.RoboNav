# 设计记录

## 2026-12-02 / D0
- 用户确认两层方向：全局地图及时充分清除已移走障碍（含长时静止后移动），局部负责避障；职责类似Nav2但不使用Nav2。
- 已核对terrain_map/grid为命中投影，surface尚缺主动射线撤销，Python已有传统搜索/MPPI及执行检查。记录差距，不把历史地形分类或静态刷新当动态避障。
- 完成模块边界、三维清除事务、三态导航视图、动态跟踪预测、版本/会话/时间、并发背压及阶段验收设计。D1–D5待实现。
- 本轮仅更新设计文档和入口说明，未更改算法、运行场景或底盘输出；未运行功能测试，文档diff检查通过后交付。

## 2026-12-02 / D1 首个清除闭环
- 实现：复用既有三维DDA射线与每帧命中优先证据；开启integrate_observation_rays时，以本批新鲜负证据撤销对应旧表面样本。占据分辨率与上游表面分辨率可不同，按样本位置选择性清除，不整组误删；剩余样本时间不刷新。
- 一致性：原表面prepare完成后再执行占据更新，预算失败不提交；清除与几何提交后发布同一revision；已有二维投影从更新表面重建，旧Arc快照不变。当前命中保护几何，新的命中也立即使历史自由体素转为占据，防止负分延迟检出。
- 证据规则：沿用占据+2、自由-1、限幅[-8,8]；饱和占据经8次自由更新退未知，第9次变自由后删除几何。这里按批次计数，不承诺固定秒数。无当前自由射线则不主动清几何，TTL退未知，人工规则不被清除。
- 验证：新增7项测试，覆盖长停后移动、旧快照、二维撤销、遮挡/上方射线、同帧命中与顺序、TTL/人工禁行、粗体素部分删除、预算回滚、清除后重新出现。terrain-map/map-updates/robonav/observation-filter共78项测试通过；terrain-map all-targets release clippy -D warnings通过。日志results/clearing/，fmt/diff检查通过。
- 范围：未启用robonav当前关闭的射线开关，未接Arena或改变底盘运行。未实现射线场景生成器、Rerun、三态导航输出、全局规划或运动预测。当前验证为直接构造真实意义射线的确定性单元/集成测试。
- 下一步：核对原生管线的过滤与射线契约，参数化端点保护/清除速度，完成有界预算及运行接入，再推进导航视图。

## 2026-12-02 / D1 Arena交互入口
- 用户明确要求交互验证并改回Arena。新增独立实验runner，读取公开sentry定义，启动临时场景及单导航进程；开启射线清除、TTL120s、降低实验持续性门槛并关闭神经降噪。不启电控、不发任务、不改正式项目。
- 复用Webots运行中物体拖动/translation编辑，不使用仅修改初始配置的Arena编辑属性；橙色箱体和蓝色遮挡板提供真实雷达回波。新增本地地图页面轮询公开导航API，显示真实栅格、时间/会话/状态及估计位置，不注入真值点云。
- 原生配置增加integrate_observation_rays，默认false，实验临时文件显式true；现有配置行为兼容。
- 验证：Release构建及robonav/terrain-map共61项回归通过；fmt/diff和Python编译通过；headless限时启动退出完成；GUI场景窗口已打开，公开输出tracking、非空栅格；Playwright真实页面检查tracking、暂停及无JS异常通过。截图results/arena-clearing/，交互实例root=/tmp/arena-clearing-lab-e83_9th8，地图17905/runtime17904。
- 人工拖动效果由用户验收，未宣称误清/残影质量通过。主服务17900保持原状；停止本实验用启动终端Ctrl-C。交互操作清单checklists/arena-clearing.md。

## 2026-12-02 / 交互反馈：清除差及残留
- 只读确认实验integrate_observation_rays=true、tracking且无reset。但查明原生管线将高度过滤后的geometry批次同时用作射线输入，地面/高处有效回波被删除，导致移走物体后缺少自由证据。
- 修正Mapper增加apply_observations_with_rays接口，验证两批session/sequence/time/pose/resolution一致，使用原始有效观测积分占据及保护本批命中，过滤结果只用于表面几何。robonav改为传入result.observations，不放开障碍高度过滤。新增过滤空几何但地面回波穿越仍清除、错配批次回滚回归；相关62项Rust测试及terrain-map/robonav all-targets release clippy通过。
- 输出新增clearing诊断(enabled/raw_rays/geometry_points/cleared_samples/map_revision)。实验导航进程经17904正式program restart加载新二进制，未重启Webots、未移动用户物体；LIO及地图确实重新初始化，不能把初始化清空算清除有效。用户随后反馈好转但仍残留。
- 后续真实输出一批raw_rays5689/geometry1291/cleared_samples19，另一批5277/1891/40，确认存在主动撤销。公共Arena Snapshot暂未透传新clearing字段，当前仅原生navigation.json可见；新地图网页代码预留显示，运行中的旧网页server尚未重载，不伪称用户已看到计数。
- 对一批显示质心与邻近当前射线做只读影子估计（非逐点时间精确对齐、非确定清除判据）：680显示点，12点距更远射线方向约2cm内、23点5cm内。仅用于下一步定位，不能用来证明具体残留误差或据此扩大删除范围。待用户指明残留位置后检查采样覆盖、遮挡和证据滞后，不盲目膨胀清除。

## 2026-12-02 / 未命中射线与输入连续性修正
- 用户实测前后移动只清中间、左右几乎不清。Arena添加显式free_rays（schema_version=2），总采样命中+未命中仍限20000。方向对照Webots R2025a WbLidar::updatePointCloud像素中心公式生成；NaN/负无穷/无效近距不能作为自由证据。
- Webots+inf同时涵盖低于minRange和超maxRange，不能泛化为空闲。仅实验复制PROTO将minRange与near对齐0.01，SDK在此条件下输出可信未命中；原正式PROTO及配置未改。普通minRange0.1配置保守地不输出可信miss。
- Point-LIO新增可选free-ray输入及逐点时间变换，free-ray不参与平面匹配、不进入iVox、不作为占据回波。Mapper分别接收过滤几何、原始有效命中及显式free，端点不标障碍。同批命中继续优先。
- 初次自动GUI拖动误选地面，已停止并恢复实验场景；相关移动记录无效，未用其宣称箱体清除通过。用户随后反馈清除尚可，观察到页面insufficient_matches间歇出现。
- 最初将状态归因于点云跳帧不够准确。进一步采集发现直接链为Mapper InvalidUpdate→main.rs通用错误分支reset→首帧insufficient_matches；新free时间校验误用严格边界，0.6000000000000001一类舍入值被误拒绝。改为与ObservationBatch一致的1ns容差，并测试合法舍入通过、真实越界拒绝及事务不变。
- 输入补强独立保留：schema2携带最多500ms真实IMU历史，重复样本去重；点云缺帧仅在历史连续覆盖时衔接，否则重置。v1缺帧仍重置。新测试覆盖跳2帧保持tracking以及历史不足仍重置；未改变滤波方程或降低匹配门限。
- 验证：Point-LIO单元/fusion23项通过；最终地图/原生/过滤/协议测试及clippy通过，详见results/input-continuity。Arena设备/方向/采样监督相关测试及构建通过。真实12秒采样89个不同输出全部tracking，resets始终0，最小匹配5697；累计5帧跳过由5次IMU历史衔接，未重初始化。记录live.json。这是短时链路验证，不等于所有动态避障验收。
- 当前独立实验root=/tmp/arena-clearing-lab-2yphf3k1，17904运行管理、17905地图；时间边界修复仅重启导航进程加载，物理场景未再次重启。现场物体移动效果继续由用户验收。
- 页面顺带改为100ms轮询、仅返回grid/诊断、不传无用点云轨迹，同帧不重画，ImageData批量绘制；它不是insufficient_matches主因，未据此前端修改解释定位修复。

## 2026-12-02 / 残影反馈：定位抽样误伤清除覆盖
- 用户截图仍有旧轮廓，D1验收不通过。查明robonav在Point-LIO前step_by(point_stride)，导致有效命中清除射线也被抽样；默认2跳过一半回波。此前“过滤前原始射线”只指LIO已抽样观测，覆盖仍不充分。
- Point-LIO新增process_scan_with_observation_rays：额外有效命中按采样时间变换，仅提供ray_observations，不参与平面匹配/iVox插入，也不作为新几何。原observations保持定位观测语义；free_rays仍是显式未命中。robonav仅在清除启用时保留定位抽样跳过的回波，Mapper接收完整有效命中射线，定位抽样率及几何过滤不变。有效范围仍沿用当前LIO min/max_range；此处不宣称覆盖传感器全部物理视野。
- 回归：新增同采样时刻的额外射线不改变后验/协方差/匹配数/iVox、时间正确，以及原生stride2仍完整提供射线两项测试。Point-LIO lib/fusion及地图/过滤/原生测试通过，clippy通过。结果results/full-visibility-rays/。
- 完整Point-LIO测试另外暴露既有300体素容量下的60秒带噪静止精度失败，1.642475m/0.305982rad。复制本次修改前代码到/tmp/robonav-before-full-rays独立复核，同输入得到完全相同数值，默认容量静止测试在初轮通过。不能把这个小容量失败直接作为当前现场残影根因，也不能声称完整测试全通过；未恢复已停止的T4压力测试。
- 已通过正式API仅重启独立实验navigation加载，保留Webots物理场景和物体。启动地图清空不是清除证据。重启后30个不同输出均tracking、resets0；有效命中射线由同场景约3500增至约7000，几何仍约1200。此项证明覆盖修正生效，不能证明用户截图中的全部残影已消除，需继续实际拖动验收。

## 2026-12-11 / 恢复人工验收
- 原独立实验及本机Release产物已不存在，重新构建并启动。第一次遇到Capacity导致就绪超时；分区取消旧空间裁剪后射线覆盖更大，原生分区模式块预算增至32768、单批体素预算2000000，保留上限及失败拒绝契约，旧模式预算不变。
- 重新启动后真实sequence17到57递增、tracking、resets0，半径3m，局部TTL120s/全局600s，三视图输出40000/40000/90000格。robonav pipeline回归通过。页面17905已打开，Webots供人工拖动；尚不宣称动态清除通过。Lab directory: /tmp/arena-clearing-lab-9wg75nnn。

## 2026-12-11 / 航点路线＋MPPI数据链恢复
- 核对实际代码：mission.route是2..256航点的用户路线，route_mppi局部A*不等于全局自动搜索器。本阶段保留航点路线引导及传统MPPI，不引入SAC/Nav2，不发送运动任务。
- 原生新增current_obstacle_grid，与本批输出同会话/序列/时间；由完整有效命中ray_observations按安装姿态和高度过滤投影，密度/持续性门槛均1，不积累历史表面。原grid与local/global视图保持原功能。
- Dispatch透传当前碰撞输入，MPPI及执行前复查共用输入选择契约：字段存在则优先当前回波，损坏/缺值停车，不回退历史/神经降噪；缺字段旧生产者兼容原路径。MPPI当前输入不依赖denoise ready；全局路线仍来自mission.route。
- 验证：既有61项MPPI＋3项执行检查、新增3项当前观测冲突/损坏测试通过，原生robonav回归及clippy通过；结果results/route-mppi-current/。Release二进制构建完成。未重启当前现场导航或自动发路线，因此未声称真实物理避障通过。
- 限制：当前碰撞栅格仅本批命中，漏检/遮挡会使障碍暂时消失，空白不是自由证明；既有局部求解对未知地面的策略未改变，尚未形成动态跟踪/遮挡记忆。独立自动全局规划、真正三态安全导航及交互运动验收仍待实施。

## 2026-12-11 / 用户提醒后的补充回归
- 传统控制测试显式入口：PYTHONPATH=tools python3 -m unittest test_route_mppi test_route_execution test_route_observations，67项通过；cargo test --release -p robonav，12项通过。
- 扩大到test_route_*.py时共90项，4项历史SAC入口测试报错：它们仍要求启用已明确禁用的SAC dispatcher/worker，不属于传统方案运行路径。保留失败证据，未为使旧测试通过重新开放强化学习。不能声称全部route测试通过。
- Arena真实运动/动态避障尚待验收；当前只完成自动回归。记录results/route-mppi-current/route-final-*.log。

## 2026-12-11 / 用户交互规划验收入口
- 新增tools/arena_route_lab.py，17906复用现有17904独立场景公开API，点选目标生成两点航线，显示红色route和绿色MPPI trajectory，支持停止规划。无底盘执行入口，明确标注规划预览，不冒称真实行驶验收。
- 仅重启独立navigation加载当前观测版本，物理不重启。真实API启动/停止任务成功，规划返回recovering/confirming_local_obstacle_limit；检查任务已取消，未发物理动作。Python编译通过。Playwright检查因本机缺少firefox运行包未执行，不能声称页面自动验收通过。已打开17906供用户检查。

2026-12-11 / 纠正路线验收底图：17906改为仅显示current_obstacle_grid（当前扫描高度过滤后的二维回波投影），不提供累计地图切换，也不回退历史grid。只读绑定本独立实验navigation.json获取新字段，官方API保留任务runtime身份。HTTP实测tracking、新字段非空且历史grid/global_grid不在响应；Python编译通过。算法地图后台仍运行，未声称完全停止建图或提供原始三维雷达画面。

## 2026-12-11 / 补齐仿真电控与Arena入口
- 用户指出缺少电控。实验runner新增--with-control，恢复既有observer/roboctrl程序、依赖顺序及sentry接口映射；只读挂载现有infantry-navigation.json，NavigationLink绑定机器人隔离命名空间内can0/UDP11451/11456。没有改RoboCtrl源码、配置原文件、看门狗或访问宿主物理CAN。
- Arena导航公开Snapshot增加current_obstacle_grid；导航栅格主画面优先当前扫描，沿用已有路线编辑、轨迹和MPPI调参。旧生产者缺字段保留显示兼容。停止旧独立地图场景及17906临时页面，使用17904内置Arena工作台，不动17900正式服务。
- 独立场景重启后observer/roboctrl/navigation均running，physics_running，LIO tracking、current_obstacle_grid非空；control_link online。无任务时command_enabled=false、control_source=none、robot_state=no_force，未假称已获力或真实行驶通过。未自动发路线，用户从Arena启动导航。当前临时root=/tmp/arena-clearing-lab-alkyzv9d。
- 验证：链路及当前观测5项Python、Arena导航7项Rust、前端导航/调参12项通过；前端及后端构建通过。仍有既有chunk大小及localStorage测试环境提示。真实物理跟随/避障待用户验收。结果results/arena-control/。

## 2026-12-11 / 恢复已有神经滤波
- 用户指出既有网络被绕过。移除实验启动--no-denoise，恢复原模型同批累计地图3D证据契约，没有擅自替换为单帧特征。配置了denoise阶段的frame由网络结果负责障碍选择；current_obstacle_grid不能绕过pending/有效模型，旧无网络生产者保留当前观测路径。MPPI原有300ms新鲜度及本批原始命中保护保留，执行前复查新增网络pending/失配/超时停车，不能继续执行旧指令。
- Arena默认显示去噪页，原始雷达/对照等仍可选。仅重启独立场景加载，电控仍启用，未发运动任务。当前root=/tmp/arena-clearing-lab-wp8gwyoa，工作台17904。现场tracking、模型ready且权重SHA e2eed92b...，805命中→802保留/3撤销，control_link online；无任务no_force不是已获力验收。
- 75项Python（模型/MPPI/执行/选择）及5项Arena导航UI测试通过，前端构建通过，证据results/neural-restore/。恢复的是原累计地图网络输入，尚未证明适用于单帧点云；动态避障与残影质量仍待用户验收。

## 2026-12-11 / 点云忽略半径及密度滤波
- 新增pointcloud_ignore_radius、pointcloud_density_radius、pointcloud_min_neighbors，Arena MPPI调参区可设置。默认忽略0m/密度邻域0.15m/最少邻居0（关闭），避免未经现场标定自动丢弃真实障碍。建议用户按现场调整，不把足迹半径混为点云忽略半径。
- 发布前基于完整三维地图证据cKDTree半径邻域过滤，邻居计数不含自身；忽略圆按LIO位姿和安装外参求底盘中心XY。修改新视图不修改输入、Point-LIO或底层地图。原始/当前/局部/全局显示栅格撤销命中为未知；三维证据同步送原网络，避免仅改画面。参数变化invalidate旧推理。全剔除时原模型不可用并停车，不能当作已知自由。
- 配置经现有任务revision往返，运行任务在线更新，非运行任务编辑保存为下次导航参数。本轮没新增空闲独立参数API。
- 验证：Python78项、Arena任务Rust6项、参数界面4项通过，前后端构建通过；密度孤立/密集、忽略中心及安装偏移、输入不变、非法和全剔除有回归。证据results/pointcloud-filters/。不宣称Point-LIO近距过滤也随此参数改变。

- 加载现场确认：新独立root=/tmp/arena-clearing-lab-g_4v3pqz，tracking、模型ready、电控online，未自动下发运动任务；Arena17904刷新后使用新参数。

## 2026-12-11 / 按用户纠正过滤顺序
- 改为原始证据先提交神经网络，近距忽略和密度滤波随后处理网络保留点；不修改网络输入及其raw_grid。DenoiseDispatch内部保留对应推理帧的完整证据，后处理按该帧位姿/安装外参计算，避免拿当前帧点云处理异步旧结果。内部输入上下文不发布。
- 密度邻居仅来自模型保留点，模型已剔除点不能贡献密度。后处理栅格仍供Arena去噪画面/MPPI/执行复查；当前原始碰撞保护视图仅在网络提交之后作几何排除，不再回馈网络。全部剔除结果保持未知而非自由，神经网络仍可正常ready。
- 79项Python测试通过，新增网络前后顺序、神经剔除邻居不贡献、原输入及对照不变回归。仅正式API重启navigation加载，场景及RoboCtrl保持运行；现场重新tracking/模型ready。过去文档中“神经网络前过滤”设计以本记录为准。

## 2026-12-11 / 电控反复失力诊断及显式两模式
- 不重启先采样：roboctrl进程running且restart_count0，控制来源navigation/none来回切换，机器人no_force/initializing；定位tracking和网络ready。5秒17次发布13次间隔>300ms，最大332.046ms，触发NavigationLink源新鲜度超时撤销。遥测三路云台反馈无>2ms间隔，本记录不将此次失力归因电机反馈超时或进程崩溃。
- 用户明确只要导航接管/非导航接管。NavigationLink接收显式navigation_mode（enabled任务存在），模式固定claim身份，不随数据超时或规划状态释放；这些情况仍清零速度，保留200/300ms等速度有效性检查及原生看门狗。显式取消任务才release，进程退出也release。旧定位会话任务不能输出非零速度，但不再触发反复接管初始化。未改RoboCtrl。
- 同时将神经后处理移到独立推理进程，原生入口不再执行重复KDTree；原始近距几何排除仍提供保守碰撞veto，原始新命中不受网络异步延迟遮蔽。过滤参数签名匹配才接受工作进程结果。
- Python81项回归通过（新增/调整过期保留claim且速度归零、显式取消release），正式API仅重启navigation加载。随后约7秒25次采样均tracking/localization_lost/navigation/running/online，无none/no_force切换。旧路线因导航重启改变定位会话而失效，需要用户重发，不能据此宣称行驶避障通过。结果results/navigation-mode/。

## 2026-12-11 / 碰撞仅用完整滤波结果
- 按用户明确要求，删除MPPI足迹/轨迹判定与route_execution中的新帧原始命中额外否决。网络开启时只采用同会话、新鲜的网络＋忽略半径＋密度滤波结果，不再叠加raw_grid；未就绪/超过300ms依然零速度。旧无网络生产者保留其独立输入兼容，不在当前网络路径使用。
- 新增新帧原始全占据但滤波无障碍不误报，以及结果过期仍停车回归；修订旧原始覆盖测试为滤波墙仍碰撞。82项Python通过，证据results/filtered-only/tests.log。通过正式API仅重启navigation加载，RoboCtrl及物理保持；导航重启会改变定位会话，旧路线需重发。当前显式模式不因数据过期自动release。

## 2026-12-11 / 后续NoForce与固定编号缺陷
- 现场保留检查：三程序running、无自动重启，物理和定位正常，规划有非零指令但control_source none/robot_state no_force。observer累计记录三路云台反馈各一次>2ms、约8.4ms，之前排查时为0。此累计量无法精确对齐NoForce时刻，不将相关性当严格因果；原生代码motion_control在gimbals_online失败时reject当前navigation_id，motion_logic拒绝重复被拒编号。
- 上轮显式两模式误用固定常量claim编号，导致原生拒绝后连新任务/新进程也复用被拒ID。修复：每次显式non_navigation→navigation沿生成唯一ID，模式内包括过期/恢复保持同ID，无自动重接管；退出再进入可得到新ID。未改原生看门狗/2ms保护或自动清保护。两项NavigationLink测试通过，覆盖模式保持、过期零速、退出重新进入换ID。
- 原生仿真反馈间隔异常本身尚未解决，不能声称该改动根治NoForce。保留现场，当前运行进程尚未加载此修复，避免无声重启重置用户路线。

## 2026-12-11 / 当前扫描模式，停止导航障碍建图
- 按用户明确纠正，新增accumulate_observations=false原生分支：仅本帧完整有效回波按高度过滤投影，3D证据/显示点云均只来自该帧；不调用Mapper.apply、不更新表面/占据、不输出local/global/window/clearing，地面支撑也每帧重置。保留Point-LIO匹配缓存及轨迹以定位。默认库配置保留历史兼容，configs/sentry及实验配置显式关闭累计/射线地图。
- 神经网络使用当前帧3D证据/栅格，既有权重与推理图不变；这是输入分布变化，只验证链路，单帧去噪质量须人工重新验收。神经后忽略半径/密度及仅滤波碰撞输入保持。
- 新增“上帧独有障碍下一帧不在模型证据/点云、无地图视图”回归，14项原生、82项Python通过，clippy/build通过；results/single-scan/。最初测试发现定位抽样漏保额外回波，已修正观测模式独立保留全部有效回波后通过。
- 只重启navigation加载（顺带加载之前模式沿新claim编号修复），物理/RoboCtrl不重启。公开API实测tracking、model ready、global_grid/local_grid/map_window均None，本批模型证据2569点。旧路线会话失效需用户重发；无宣称电控反馈间隔故障已根治。

## 2026-12-11 / MPPI运动、制动及有序推进修正
- 核对用户审查：旧预测推进后才查位置；预测制动最多256步、执行复查最多2000步且耗尽返回安全；dispatcher自动补denoise:null；闭环测试直接用输出速度乘dt。上述均可由代码确认。
- route_dynamics提供常设定加速度受限响应的解析积分，预测每个空间子步、执行复查、两个滚动闭环测试共用。速度设定slew与测得物理速度仍是两个独立状态/约束，不把设定直接等同真实速度。观测到执行间延迟仍保守外推实测速度；未对真实底盘进行系统辨识。
- 起始位置先查碰撞；完整制动位移v*|v|/(2a)按空间分辨率扫完，制动点越出预测窗口即拒绝，超采样预算返回不安全，不截断后报安全。执行初始/制动同样修复。新增初始0.38m足迹重叠、0.1m/s与0.001m/s²需5m停车且4m处有墙预测/执行均拒绝、无墙对照及空间预算耗尽拒绝。
- dispatcher仅在生产者实际提供时传denoise，实际子进程回归确认无网络路径following_route，不再意外waiting_for_fresh_denoised_obstacles。显式pending/失效网络仍保持停车，不改变用户仅用滤波后障碍规则。
- 代价新增当前有序局部路径弧长投影（逐步搜索范围受位移限制，不能在自交处跳到远路段），惩罚反向进度和多余行程，沿用path_weight；能跟随A*绕行路径，不以指向终点直线替代路线。此为软代价，不宣称数学禁止所有回折。新增后退比顺行成本高、路径采样密度不改变成本测试；最终加权轨迹仍独立完整碰撞制动复查。
- Arena图例明确“最终选中预测轨迹”与“候选采样（非执行轨迹）”。89项Python、20项前端回归及UI构建通过，结果results/mppi-consistency/。没有重启T4压力测试。
- 正式API仅重启navigation加载，物理与RoboCtrl不重启；旧路线会话失效须重发。实测tracking/网络ready属于链路验证；此前NoForce问题未被本轮根治，也未发送物理运动任务来声称响应标定或实际打结原因已确认。后续应采集真实选中trajectory及同时间基准运动响应，区分候选线杂乱与实际执行轨迹缺陷。
# 2026-12-11 / 连续路线引导
- 前瞻按路线弧长越过中间顶点；实际切入相邻段即可推进，限制自交跳段。普通前瞻目标使用单向前进代价，移除对其的接近限速；终点和局部受阻替代目标仍保留停车逻辑。
- 验证：直线三个中间控制点闭环均保持速度大于0.2m/s并最终到达停稳；新增拐角内侧切入检查；路线、动力学、碰撞、执行、滤波及电控接口共91项Python测试通过。
- 实例17904未运行，尚未在Arena加载或人工验证；此前近距离障碍漏检及MPPI参数管理、调参仍未完成。

# 2026-12-11 / MPPI跨周期轨迹连续性
- 对上一轮已接受预测按观测间隔及两轮延迟做时间对齐，在相交的前一秒加入指数递减软代价；若旧轨迹落入新障碍、窗口外或走廊外则不使用。将前移的旧控制序列保留为候选，但仍需通过当前碰撞和完整制动检查。
- Python相关回归93项通过，覆盖时间对齐和新障碍取消旧参考。50随机种子单帧对照轨迹差异90分位约0.071m到0.067m；用户指出离线指标不足以验收，真实运动效果待验证。
- Arena仅重启navigation加载代码，先前路线会话失效；重启后tracking、滤波ready、电控接口online，规划等待新定位会话/新路线。未修改现场MPPI参数。
# 2026-12-11 / 精简MPPI代价
- 用户反馈跨周期旧轨迹贴合效果差，撤销该代价及其固定旧控制候选。当前保留终端推进/到达、局部路径偏差、速度指令变化、障碍净距及重要性采样修正；碰撞、窗口和完整制动仍为硬检查。去掉过程目标、末端速度、行程回折、速度大小及额外动态平滑代价。
- Arena参数界面不再显示不生效的旧权重；旧配置字段保留供兼容。Python相关回归91项、界面4项与前端构建通过。真实场景效果待用户验收，不能以回归代替。
# 2026-12-11 / DRA-ASTAR
- 正常规划使用A*作为局部参考路径；搜索失败只回退通过当帧安全检查的缓存，无安全路径停车。新增正常开阔场景A*调用与参考路径断言，79项规划、执行及一致性回归通过。
- 当前现场存在运行任务，未重启加载；动态检测、跟踪、概率预测、风险规划和执行复查尚未实现，不能称作DRA-MPPI。
# 2026-12-11 / 动态障碍组件原型
- 新增独立二维滤波栅格连通分量关联原型，测试平移、短遮挡、超时和大块墙体；当前不具备可靠不确定性估计，未接入导航。
- 新增独立风险原型：各向同性单高斯位置模型下使用非中心卡方解析碰撞概率，并按独立障碍并集计算风险及论文软/超阈值代价；不是论文多峰蒙特卡洛算法。横穿、联合概率及非法输入测试通过。
- 相关85项回归通过。Arena实时实例已停止，尚未对真实点云稀疏、分裂合并、相交目标或跟踪误差进行验收；未接通规划器和执行复查，不能称已实现DRA-MPPI。
# 2026-12-11 / 动态风险联动
- 滤波栅格稀疏聚合、连通分量跨帧关联及近一秒位置拟合速度；支持短时遮挡及过期。RouteDispatch传递同会话新鲜跟踪，异常或超过容量按不可用处理。
- 以匀速单高斯及增长的不确定度预测障碍；对各预测时刻计算各向同性圆形碰撞概率及独立目标并集，按DRA风险软项及超阈值项计费。加权最终轨迹复查阈值；执行阶段对最新跟踪和完整制动过程再检查。固定先验未校准，不等于论文多峰蒙特卡洛，不保证遮挡、目标粘连、过滤误删时安全。
- 101项Python回归通过，覆盖静止后启动、横穿制动相遇、数据过期、概率联合及既有碰撞。真实Arena静止观测发现每轮约4至6个小目标，仍有少量错误运动估计；真实快照隔离规划链可输出A*路径及可行控制，但没有发送运动任务。交互移动障碍及速度/不确定度标定待验收。
- Arena场景已启动，仅在idle时重启navigation加载；tracking、滤波ready、电控接口online，无自动发路线。
# 2026-12-11 / 无安全路径诊断
- Arena当帧A* path_found，但3m/s配置下512个MPPI采样均未通过静态碰撞/窗口/完整制动检查；相同观测离线2m/s有31个安全样本，1m/s有390个。不能由此断言全部被单一障碍或窗口拒绝。
- 新增首轮没有安全采样时以0.6倍参考速度重试，原有碰撞及制动检查不变；同一帧3m/s设置下复现从0条改善为6条安全样本。101项相关回归通过。仅在停车时重启navigation加载；定位重新初始化，路线需重发，整条路线和动态障碍仍需现场验收。
# 2026-12-11 / 修正参考末端外推
- 现场发现A*末端仅5厘米的小段方向近乎垂直于人工路线，却被旧参考逻辑按最高3m/s外推整个2.8秒时域。改为将A*局部路径与人工路线后续段衔接，并在引导线超出窗口时根据可用距离及完整制动估计限制提议速度。未削弱采样碰撞及制动检查。
- 新增短栅格末端方向和观测窗口制动距离测试，103项相关回归通过。之前保存故障帧离线初始提议有效样本0变为362；该帧不含当时动态跟踪状态，不能代表完整动态场景。Arena仍有任务运行，等待停止后加载，现场验收未完成。

# 2026-12-11 / 恢复人工路线引导 MPPI
- 按用户要求，从本地操作历史逆向恢复引入常态 A* 和动态风险前的 route_mppi、route_dispatch、route_execution 及其测试；当时已有的 A* 失败回退保留。
- 回退前文件备份在 results/before-mppi-rollback-20261211-183211；动态障碍实验模块仍保留但不再接入规划链。
- 在项目原目录运行 91 项规划与链路回归通过。运行中的导航进程需重启才能加载，未自动重启或发送路线。

# 2026-12-11 / A* 回退参考修正
- 回退或跟踪缓存 A* 时，使用有限 A* 折线作为 MPPI 参考方向，按加速度和车体尺度限制参考速度，不外推末端短栅格段；临时吸引目标取路径弧长上的点。碰撞与制动检查保留。
- 保存的现场失败帧用 5 个随机种子隔离复现：均产生 258–281 条有效样本并输出非零指令；不代表实况和动态避障验收。92 项 Python 回归通过。未重启正在运行的导航进程。

# 2026-12-11 / 提交前验证
- 主线 Python 导航链路 93 项通过；`cargo test --workspace --lib --test fusion` 及 robonav、terrain-map、observation-filter、map-updates 完整包测试通过。
- `cargo test --workspace` 在 Point-LIO 的 `sixty_seconds_stationary_with_sensor_noise` 失败：capacity=300，最大位置漂移 1.642475 m、最大角度 0.305982 rad；默认地图版本通过。此次未定位或修复该历史问题。
- 历史 SAC 和动态风险测试针对已屏蔽或撤回的接入方式，有 2 项失败、5 项错误，不计入主线回归，详见 tools/EXPERIMENTS.md。
