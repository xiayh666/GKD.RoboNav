# 分阶段计划

| id | 工作 | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| D0 | 确定原生两层导航架构和契约 | codex | doc/native-navigation | completed | — | 对照现有地图/控制代码，覆盖清除、预测、时效和撤销 |
| D1 | 地图证据及清除事务 | codex | terrain_map及测试 | in_progress | D0 | 长停再移动、遮挡、TTL、冲突、旧几何与二维撤销 |
| D2 | 导航视图与全局路径 | codex | terrain_map、后续navigation库 | pending | D1 | 三态接口、足迹、路径版本、重规划和部分可达 |
| D3 | 局部目标跟踪与预测 | codex | 后续navigation库、原生输入接口 | pending | D1 | 自运动补偿、停走、关联失败及预测不确定性 |
| D4 | 全向控制和执行检查 | codex | 后续navigation库、控制适配 | pending | D2,D3 | 横穿/迎面/窄道/制动/停更；与传统基线对照 |
| D5 | Arena独立验收 | codex | 场景工具及验收记录 | pending | D4 | 冻结参数和场景，验证功能与时延；不自动接管实车 |

既有T4压力测试保持停止。D5执行前定义verify_checklist及阈值。当前仅D0完成。

D1阶段进展：已完成三维自由证据撤销旧表面及二维命中投影联动，新增7项确定性测试，无Arena依赖。78项相关Rust测试及terrain-map all-targets clippy通过。D1仍进行中：主程序当前关闭integrate_observation_rays；后续需审查过滤前后射线输入与预算、启用路径及端点容差，再验证运行接入。尚未新增三态导航投影或膨胀层。

D1交互阶段：按用户最新决定改用Arena，新增tools/arena_clearing_lab.py及可配置原生射线开关；独立场景已运行、真实地图tracking。verify_checklist: checklists/arena-clearing.md。人工移动/遮挡效果待用户确认，D1仍in_progress。

D1交互反馈修正：原始射线与过滤几何分离，增加清除诊断；只重启实验导航进程加载，用户反馈改善但仍有残留。D1仍进行中，不能将重初始化清空视为清除验收。

D1补充：schema2可信未命中射线已贯通，修复新接口浮点时间边界造成的InvalidUpdate/reset；真实89输出tracking、零重置、5次历史衔接通过。人工遮挡/残留质量仍按清单验收；不将短时稳定记录等同全部D1完成。

D1残影继续跟进：定位抽样与完整有效清除射线分离已部署，仅重启实验navigation。真实30输出tracking、射线约翻倍；用户移动质量未复验，不标记D1完成。小容量既有静止精度失败单独保留，见log及results/full-visibility-rays/。

| D1-W | 机器人中心局部/全局分区、原生输出及交互查看 | codex | terrain_map、robonav、tools及文档 | in_progress | D1现有清除 | 分区边界、窗口移交、清除不复活、过期不复活、预算回滚、配置、真实输出及页面检查；checklists/window-map.md |

2026-12-11：D1-W代码及真实三视图输出已恢复，17905可人工验收；用户动态质量待确认，任务仍in_progress。

| D-MPPI | 恢复航点路线＋MPPI，分离近期碰撞输入 | codex | robonav、route工具及测试 | completed | 既有路线实现 | 当前回波不受历史残影/持续性过滤影响；MPPI及执行检查同源；损坏/停更停车；既有回归 |

D-MPPI完成数据链与确定性回归；真实运动验收未进行，不等同D2/D4完成。当前帧遮挡记忆及自动全局搜索仍待后续设计。

D-MPPI补充：传统67项＋原生12项回归通过；全route通配包含4项旧SAC入口失败，单独记录未掩盖；真实运动仍待验收。

交互规划预览入口17906已接入，API启停验证通过；机器人行驶与真实避障仍未验收，当前独立场景没有底盘执行程序。

路线验收页已切为当前扫描二维回波投影，历史地图不再作为底图；未实现原始三维点云显示，物理执行仍未接入。

2026-12-11：补齐--with-control仿真电控及Arena当前扫描显示；链路online、三程序running，待用户在17904发路线验证真实行驶。当前无任务no_force，不能视为已验收获力。

神经滤波恢复：模型原契约＋Arena默认去噪＋MPPI模型优先，pending时停车，75项Python/5项UI及真实ready验证通过；人工运动仍待验收。

| D-FILTER | 点云自体忽略半径和3D邻域密度过滤、Arena调参 | codex | pointcloud_mask、arena_source、route配置及Arena | completed | 神经过滤恢复 | 原输入不变、正确底盘中心、孤立点剔除、禁用/边界/非法参数及配置往返；现场参数入口 |

D-FILTER：代码/配置/界面及相关回归完成，新独立场景/tmp/arena-clearing-lab-g_4v3pqz，现场tracking、模型ready、电控online。实际滤波阈值和移动效果仍待用户调参验收；默认两个过滤关闭。

D-FILTER顺序更正已加载：网络先行，后处理仅处理网络幸存点；79项回归通过，保留原始对照，导航重启后tracking/model ready。

2026-12-11显式两模式：去除新鲜度自动release、过期速度仍归零；81项回归及约7秒稳定navigation/running在线检查通过。旧路线会话失效待用户重发，物理运动仍待验收。

滤波唯一碰撞输入已实现并加载，82项回归通过；导航重启后旧路线需重发，真实行驶待用户验收。

NoForce续查：发现固定claim编号导致保护拒绝后无法重新进入导航，模式沿唯一ID修复及测试通过但未加载，保留现场；云台反馈8.4ms间隔问题未根治。

当前方向覆盖D1-W：单帧观测模式已实现/验证/加载，不再累计导航障碍地图；保留历史地图模块代码，不作为当前显示/MPPI输入。单帧神经模型效果及真实运动仍待人工验收。

| M-FIX | 预测/执行共同积分、完整碰撞制动、去噪调度及路线推进代价 | codex | tools/route_*及测试 | completed | 当前传统方案 | 起始重叠、低加速度5m制动墙、实际worker无去噪、闭环统一积分、绕行/后退代价回归 |

M-FIX代码/回归/加载完成：89项Python＋20项UI通过；真实底盘响应辨识及最终轨迹打结现场归因未完成，不以单元测试代替物理验收。
# 连续路线引导（2026-12-11）
| id | title | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| M-CONTINUOUS | 连续路线前瞻与中间控制点通过 | codex | tools/route_mppi.py, tools/test_route_mppi.py | completed | M-FIX | 直线多点闭环、终点停车、转角切入、路线有序性和碰撞制动回归；Arena人工验收待进行 |

# MPPI跨周期连续性（2026-12-11）
| id | title | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| M-CONTINUITY | 对齐旧轨迹并增加短期连续性代价 | codex | tools/route_mppi.py, tools/test_route_consistency.py | completed | M-CONTINUOUS | 用户现场反馈效果差，已撤销此方案 |

| M-COST | 精简MPPI代价 | codex | tools/route_mppi.py, Arena参数界面 | in_progress | M-CONTINUOUS | 路线、障碍、控制、采样修正及碰撞制动回归；Arena人工验收待用户进行 |
# 局部A*与动态风险MPPI（2026-12-11）
| id | title | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| DRA-ASTAR | 人工路线前瞻及A*局部参考路径 | codex | tools/route_mppi.py, tools/test_route_mppi.py | completed | M-COST | 开阔、绕障、路径失效和规划预算回归 |
| DRA-TRACK | 动态障碍检测跟踪与不确定性预测 | codex | tools | in_progress | DRA-ASTAR | 遮挡、数据过期、静止起步、交叉移动合成及Arena验收；单帧点云实测存在静态误判，需现场标定 |
| DRA-RISK | 时变碰撞风险MPPI和执行复查 | codex | tools | in_progress | DRA-TRACK | 单高斯联合概率、阈值、制动复查回归通过；模型标定及动态场景验收待完成 |
# 无安全采样重试（2026-12-11）
| id | title | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| DRA-SLOW-RETRY | 高速无安全样本时降低提议速度重试 | codex | tools/route_mppi.py, tools/test_route_mppi.py | in_progress | DRA-ASTAR | 现场同帧离线复现及规划回归通过；重新加载后完整路线待人工验收 |
# 局部路径参考延续（2026-12-11）
| id | title | owner | files | status | depends_on | verify |
|---|---|---|---|---|---|---|
| DRA-REFERENCE | 延续人工路线并限制窗口内速度提议 | codex | tools/route_mppi.py, tools/test_route_mppi.py | in_progress | DRA-ASTAR | 栅格短末端、窗口及刹车范围回归；现场故障帧和Arena路线复验 |
