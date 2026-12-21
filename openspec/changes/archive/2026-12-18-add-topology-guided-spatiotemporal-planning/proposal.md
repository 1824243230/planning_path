# Proposal

**面向未知动态环境的多拓扑引导与自适应时空安全走廊**

变更名为 `add-topology-guided-spatiotemporal-planning`。本提案面向 TGH 的二维自行车模型仿真和可重复算法实验。

## Why

TGH 在局部搜索前已从多条 EGVG 路径中选出一条，动态目标何时占据通道没有参与选择，后续重定时又可能改变相遇时刻。希望小车能根据同一批实时观测比较减速、等待与绕行，并单独测出走廊模型和规划策略各自带来的收益。

## What Changes

- 从带时间戳的雷达点云提取动态目标，跟踪位置、尺寸与速度，区分已知静态障碍、未确认回波、遮挡和未知区域。
- 先实现方案 B 的单拓扑分时凸走廊。以 SANDO 风格速度上界膨胀为基准，比较沿预测中心移动的走廊和 C3 自适应可达域走廊。保留方案 A 的预测风险评分作对照。
- 再实现方案 C。P3 保留多个拓扑候选，在车辆可达的时间窗口内生成候选，约束三次 B 样条，按最终时间和最新观测复核后选一条。等待保留导航目标，失去可行解时独立检查制动和停车过程。
- 提供回放、仿真、消融实验和成对统计。主假设为 C3 减少过度封路，P3 在有独立绕行路线时减少长等待，两者都必须接受反例检验。

## Capabilities

### New Capabilities

- `spatiotemporal-corridors` — 给定带时刻的路径和障碍物预测，返回覆盖整个时间段的二维凸区域或明确的不可行原因。现有地图和轨迹规范均未定义这一行为。

### Modified Capabilities

- `environment-map` — 在既有建图链增加在线跟踪、静动态分流与快照有效性。
- `planning-management` — 区分原引导选择与研究模式，扩展二维车辆搜索、时间调度、发布和失败处理。
- `local-trajectory` — 增加分段凸约束、车辆可行性复核和重定时后的重新求解。展示端仅按生效时刻切换。
- `car-simulator` — 增加研究模式下的定时交接、受限制动、零速保持和恢复。仿真独立监督控制进程退出。
- `experiment-tools` — 增加独立真值评测、固定预算对比和失败记录。

## Impact

改动限于 `TGH_Planner`、`car_simulator/car_mpc` 与 `Utils/traj_analysis`。复用原有 Gazebo 场景加载、EGVG 路径生成和 ROS 1 轨迹消息。无须移植内层 SANDO 仓库、引入 ROS 2 或商用求解器。原入口默认关闭研究模式。具体算法、实验矩阵和参数见 [设计](design.md)，分阶段交付见 [任务清单](tasks.md)。

## 系统工程影响评估

- **影响哪些分系统**　上表将现有五项能力各自扩展。新增走廊只拥有几何和时段判定，地图拥有观测与预测，调度拥有候选与导航目标，局部轨迹拥有连续轨迹，控制拥有执行状态，评测独立计算结果。`dynamicvoronoi`、`gazebo-sim` 和 `cmu-planner` 沿用现有契约。
- **整体性能预期变化**　在同一双通道长阻塞场景的 20 个配对种子上，目标是多拓扑相对单拓扑自适应调速降低全样本通行时间 P95，同时到达数不降低、碰撞数不增加。单通道单独报告。单次决策暂定 100 ms 墙钟预算，超过预算后采用该轮新解的次数应为 0。以上为试验目标，结果可能否定假设。
- **这是局部优化还是全局协调**　全局协调。由整车实际到达、净距、等待和切换结果评价局部优化。
- **局部优化对全局失调的风险**　忽略速度会高估可行窗口，扩大候选集会增加延迟，过度膨胀会封死短路。先验证约束，再比较代价。统一计算预算并记录每组超时、误拒绝和未探索候选。
- **完整形状与裁剪记录**　本轮含点云到控制的闭环、丢帧与重置、无解与超时、静态回归、可配置对照及自动评测。实车标定、差速与倒车扩展、三维飞行规划和替换 EGVG 不在范围内，理由见设计的 Non-Goals。
- **预期行为模型**　对同一岔路，短路通行段为 [2,3] 秒且被横穿占用时，若 [4,5] 秒可通过且代价最低，则延迟通过。封闭覆盖全部可选时间且支路可行时选支路。两路均阻塞且停车可行时停稳并保留原目标一次，放行后不需第二次发目标。重定时或新观测引入冲突时，冲突轨迹下发数为 0。用独立场景时钟、车辆里程计与发布记录判定。
- **与既有架构/风格的遵循关系**　保持 catkin 包边界、C++17、Eigen、PCL、NLopt 和现有 ROS 话题，按私有参数选择实验分支。复用 `plan_manage/Bspline` 的编号、时间原点和节点语义。独立运行实验工具，业务包不读取真值或评测目录。
- **需求权衡及处置**　C3 缩小占据范围仅在运动边界有依据时启用，失效则扩大或拒绝。P3 用有限枚举换取实时性，不承诺全局最优。单通道由 P2 直接竞争，归档时按场景报告收益和代价。
- **假设**　以已有 ROS 1 Noetic、二维点云和自行车仿真为目标。100 ms、候选数和 20 个种子是可复现实验起点。制动能力、误差和时延要从仿真配置与测量单独校验。当前没有新增算法的实测结果。

change-scope: scope-large

## caller impact 分析

路径相对仓库根。③ 为高危装配点。采用新增可关闭的研究分支，保留既有调用签名和默认语义。① 无既有公共符号签名变化，② 无既有抽象接口或消息格式变化。新增内部数据流和消费条件归入④。

| 变更点和分类 | 已知调用方或定义点 | 影响与兼容判据 |
|---|---|---|
| ③ 高危，实验入口、时钟和配置 | `TGH_Planner/plan_manage/launch/kino_replan.launch:59,61,94,116,157,169`，同目录 `kino_algorithm.xml:32`、`simulator.xml:48,70`，`car_simulator/car_mpc/launch/car_mpc.launch:19`，`gazebo_sim/gazebo_simulator/launch/gazebo_sim.launch:5,19` | 新增 `dynamic_research.launch` 和 `config/dynamic_research.yaml`。单源传参并核对最终时钟、轴距、转向及模式。旧两条分支兼容。 |
| ③ 高危，共享入口的其他调用方 | `TGH_Planner/plan_manage/launch/kino_replan_real.launch:55,90,131` 和 `kino_replan_real_reuse.launch:56,91,132` | 两者调用相同规划入口并定义展示端及条件控制入口。保持兼容默认值，禁止研究监督器和实验参数进入实车。仅解析，不连接实车。 |
| ③ 高危，车体参数 | `TGH_Planner/plan_manage/launch/kino_replan.launch:25–30`、同目录 `kino_algorithm.xml:152,155` 和 `simulator.xml:53`，`TGH_Planner/path_searching/src/kinodynamic_astar_2D.cpp:481,485,624`、`TGH_Planner/bspline_opt/src/bspline_optimizer.cpp:88–90`，`TGH_Planner/plan_manage/src/planner_manager.cpp:1111,1122,1319`，`car_simulator/car_mpc/launch/car_mpc.launch:9,21,28–29`、`include/car_mpc.hpp:194–215`、`src/car_mpc_nodelet.cpp:230,378–379`，`car_simulator/car_simulator/src/car_simulator_nodelet.cpp:212` | 研究分支的偏航、诊断和终检绕开 60° 与 0.6 m 常量，统一读取搜索和控制使用的实际车辆限制。搜索和样条初值优化都要按浮点数读取转角，用非整数角度验证最小转弯半径。 |
| ③ 高危、④，仿真监督 | `car_simulator/car_mpc/launch/car_mpc.launch:19` 新增独立 `scripts/research_guard.py`，`car_simulator/car_simulator/src/car_simulator_nodelet.cpp:48–55,128–133,235–238` 消费指令并积分 | 原仿真器断流清零加速度，MPC 退出时由监督器暂停或终止研究仿真并记失败。无原有调用方，原仿真入口不加载。 |
| ③ 高危、④，跟踪与地图 | `TGH_Planner/plan_manage/src/kino_replan_fsm.cpp:53` → `planner_manager.cpp:204–245` → `TGH_Planner/plan_env/src/sdf_map.cpp:2081` | 在现有点云回调投影前接跟踪器，既有已编号物体接口不接入研究分支。原启动不改地图编码。 |
| ③ 高危、④，候选和约束求解 | `TGH_Planner/plan_manage/src/planner_manager.cpp:310–321,371,612`，`TGH_Planner/path_searching/src/topo_prm.cpp:1874`，`TGH_Planner/bspline_opt/src/bspline_optimizer.cpp:250` | 新增候选调度、走廊及求解定义点，无外部旧调用。适配管理器，避免尝试阶段发布或污染上轮最优路径。 |
| ③ 高危、④，轨迹交接和停车 | `TGH_Planner/plan_manage/src/kino_replan_fsm.cpp:261,371,412,449`，同目录 `traj_server.cpp:361–362`，`car_simulator/car_mpc/src/car_mpc_nodelet.cpp:324,350,404–406` | 研究模式延迟提交，控制端按编号和绝对时刻接管，增加内部撤销通知与超时制动。展示端 `traj_server.cpp:162–212,255–291,330–334` 需适配待生效轨迹和撤销，生效前不得读取未赋值位姿。 |
| ③ 高危，构建与实验接线 | `TGH_Planner/plan_manage/CMakeLists.txt:41,58`，`car_simulator/car_mpc/include/car_mpc.hpp:11`、`car_simulator/car_mpc/CMakeLists.txt:16`，`Utils/traj_analysis/CMakeLists.txt:3` | 显式声明消息构建顺序，新增独立场景驱动、测试注册与评测脚本。通过干净构建及真值断开测试检查新增定义点。 |

变更仅提议上述增量装配，实施时在原入口和研究入口分别复核引用、参数与实际订阅。若需更改现有公共契约或替换默认控制链，应另行确认。

## Scenario→Test 覆盖账本

[声明式验收用例](tests/acceptance.yaml) 给出输入、数值对照、期望和计划落地的包内测试位置。表中编号与任务清单双向对应。🔴 表示尚未实现或验证。实施时用同名测试检查实际返回、状态与实测结果，并将测试路径切换到已注册的包内测试。变更数据只作验收依据。每个用例须能因改变对应输出而失败。

| Requirement | Scenario | 测试文件路径 | 测试名 | 实现 task | 状态 |
|---|---|---|---|---|---|
| 按观测时刻计算障碍物可达域 | 延迟观测下三种边界可区分 | `TGH_Planner/plan_env/test/test_bounds.cpp` | `bounds_at_observation` | 3.1 / 6.1 | 🟢 |
| 按观测时刻计算障碍物可达域 | 不可信或矛盾的预测 | `TGH_Planner/plan_env/test/test_bounds.cpp` | `inconsistent_bounds` | 6.1 | 🟢 |
| 按观测时刻计算障碍物可达域 | 有效期不足 | `TGH_Planner/plan_env/test/test_bounds.cpp` | `outside_horizon` | 3.1 / 6.1 | 🟢 |
| 按整段占据生成二维凸走廊 | 两端无碰撞但中间横穿 | `TGH_Planner/plan_env/test/test_sweep.cpp` | `midspan_crossing` | 3.2 / 3.3 / 6.1 | 🟢 |
| 按整段占据生成二维凸走廊 | 点能通过而车体或未知边界不允许 | `TGH_Planner/plan_env/test/test_sweep.cpp` | `footprint_unknown` | 3.2 / 3.3 | 🟢 |
| 按观测时间提供动态目标快照 | 从未编号回波建立轨迹 | `TGH_Planner/plan_env/test/test_research_map.cpp` | `track_world_cloud` | 2.2 / 2.3 | 🟢 |
| 按观测时间提供动态目标快照 | 丢帧乱序与时钟回退 | `TGH_Planner/plan_env/test/test_research_map.cpp` | `snapshot_health` | 2.1 / 2.2 / 2.5 | 🟢 |
| 按观测时间提供动态目标快照 | 目标短时遮挡和重现 | `TGH_Planner/plan_env/test/test_tracker.cpp` | `occlusion_reacquire` | 2.3 / 2.5 | 🟢 |
| 分离动态回波与持久地图 | 动态回波不清空墙后或固化成墙 | `TGH_Planner/plan_env/test/test_research_map.cpp` | `ray_layers` | 2.4 | 🟢 |
| 分离动态回波与持久地图 | 未确认或静止目标仍有占据 | `TGH_Planner/plan_env/test/test_tracker.cpp` | `tentative_occupied` | 2.3 / 2.4 | 🟢 |
| 选取并发布拓扑引导路径 | 前组有可评分的候选路径 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_best` | 1.2 / 4.1 | 🟢 |
| 选取并发布拓扑引导路径 | 两组均为空 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_empty` | 1.2 / 4.1 | 🟢 |
| 选取并发布拓扑引导路径 | 局部搜索保留最近一次非空引导 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_cache` | 1.2 / 4.1 | 🟢 |
| 选取并发布拓扑引导路径 | 新目标无有效候选 | `TGH_Planner/plan_manage/test/test_routes.cpp` | `reject_old_guide` | 4.1 / 6.3 | 🟢 |
| 按局部规划模式分流 | 关闭 B 样条局部规划 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_cmu` | 1.2 / 1.3 / 10.1 | 🟢 |
| 按局部规划模式分流 | 启用二维 B 样条并重新规划 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_tgh` | 1.2 / 1.3 / 10.1 | 🟢 |
| 按局部规划模式分流 | 研究模式装配与默认值 | `TGH_Planner/plan_manage/test/test_modes.py` | `mode_guard` | 1.1 / 1.3 / 5.4 / 6.5 / 10.1 | 🟢 |
| 二维车辆搜索与失败处理 | 候选运动或 Dubins 连接过近 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_clearance` | 1.2 / 4.2 | 🟢 |
| 二维车辆搜索与失败处理 | 首次搜索和重试都找不到路径 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_retry` | 1.2 | 🟢 |
| 二维车辆搜索与失败处理 | 同一位置在不同时间到达 | `TGH_Planner/path_searching/test/test_timed_search.cpp` | `timed_search` | 4.2 / 4.3 / 4.4 | 🟢 |
| 目标与在执行轨迹的碰撞响应 | 可替换的受阻目标 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_goal` | 1.2 | 🟢 |
| 目标与在执行轨迹的碰撞响应 | 当前地图上的前向采样点过近 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_ahead` | 1.2 | 🟢 |
| 目标与在执行轨迹的碰撞响应 | 执行期间新出现横穿目标 | `TGH_Planner/plan_manage/test/test_execution.cpp` | `revoke_conflict` | 8.1 / 8.2 / 10.1 | 🟢 |
| 按通行时间窗口联合选择拓扑路径 | 短时横穿后沿短路通过 | `TGH_Planner/plan_manage/test/test_windows.cpp` | `yield_in_place` | 4.4 / 6.2 / 6.3 / 6.4 | 🟢 |
| 按通行时间窗口联合选择拓扑路径 | 持续阻断时选择独立支路 | `TGH_Planner/plan_manage/test/test_windows.cpp` | `detour` | 4.4 / 6.3 / 6.4 / 6.5 | 🟢 |
| 按通行时间窗口联合选择拓扑路径 | 等代价时选择更大时间裕度 | `TGH_Planner/plan_manage/test/test_windows.cpp` | `margin_order` | 6.4 | 🟢 |
| 超时及阻塞时保护执行状态 | 两路阻塞后恢复 | `TGH_Planner/plan_manage/test/test_replay.py` | `hold_resume` | 4.3 / 8.2 / 10.1 | 🟢 |
| 超时及阻塞时保护执行状态 | 预算或有效期耗尽 | `TGH_Planner/plan_manage/test/test_research.cpp` | `budget_fault` | 6.5 / 8.1 | 🟢 |
| 位置与偏航的时间表示 | 位置样条首次可行性检查未通过 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_retime` | 1.2 / 5.4 | 🟢 |
| 位置与偏航的时间表示 | 生成偏航样条 | `TGH_Planner/plan_manage/test/test_legacy.cpp` | `legacy_yaw` | 1.2 / 5.4 | 🟢 |
| 位置与偏航的时间表示 | 重定时改变相遇时刻 | `TGH_Planner/bspline_opt/test/test_retime.cpp` | `retime_conflict` | 5.4 | 🟢 |
| 位置与偏航的时间表示 | 计算期间出现更新 | `TGH_Planner/plan_manage/test/test_research.cpp` | `late_solution` | 2.5 / 6.5 / 8.1 | 🟢 |
| 在同一时段的凸走廊内约束三次位置样条 | 共享控制点不可行 | `TGH_Planner/bspline_opt/test/test_support.cpp` | `shared_support` | 5.1 / 5.2 | 🟢 |
| 在同一时段的凸走廊内约束三次位置样条 | 非均匀节点和完整支撑 | `TGH_Planner/bspline_opt/test/test_support.cpp` | `valid_support` | 5.1 / 5.2 / 5.4 | 🟢 |
| 复核车辆运动学与数值有效性 | 几何可行但车辆不可执行 | `TGH_Planner/bspline_opt/test/test_vehicle.cpp` | `vehicle_bounds` | 5.2 / 5.3 / 5.4 | 🟢 |
| 按实际生效时刻交接研究轨迹 | 未来轨迹不得提前起步 | `car_simulator/car_mpc/test/test_handover.cpp` | `no_early_start` | 7.1 / 7.2 / 8.2 | 🟢 |
| 按实际生效时刻交接研究轨迹 | 撤销或乱序消息不能解锁 | `car_simulator/car_mpc/test/test_handover.cpp` | `reject_stale_motion` | 7.1 / 7.3 / 8.1 | 🟢 |
| 主动制动与实测停车保持 | 零速保持及恢复 | `car_simulator/car_mpc/test/test_brake_sim.py` | `stationary_hold` | 5.3 / 7.2 / 7.3 / 7.4 / 8.2 | 🟢 |
| 主动制动与实测停车保持 | 首次求解失败或规划断流 | `car_simulator/car_mpc/test/test_brake.cpp` | `brake_on_failure` | 7.3 / 7.4 / 8.1 | 🟢 |
| 独立评测动态障碍物与实测车辆轨迹 | 断开真值后规划输入不变 | `Utils/traj_analysis/test/test_closed_loop.py` | `truth_isolation` | 9.1 / 9.4 / 10.1 | 🟢 |
| 独立评测动态障碍物与实测车辆轨迹 | 用实际车体判定碰撞 | `Utils/traj_analysis/test/test_score.py` | `measured_contact` | 9.2 / 9.5 / 10.1 | 🟢 |
| 可复现的走廊与规划策略比较 | 独立变化走廊与规划策略 | `Utils/traj_analysis/test/test_matrix.py` | `paired_matrix` | 6.2 / 9.4 / 10.2 | 🟢 |
| 可复现的走廊与规划策略比较 | 失败样本保留在分母 | `Utils/traj_analysis/test/test_summary.py` | `include_failures` | 9.3 / 9.4 / 10.2 | 🟢 |
| 可复现的走廊与规划策略比较 | 未知场景闭环回归 | `Utils/traj_analysis/test/test_closed_loop.py` | `closed_loop_four` | 9.5 / 10.1 / 10.2 | 🟢 |
| 按生效时间展示与记录研究轨迹 | 未来轨迹无提前展示与记录 | `TGH_Planner/plan_manage/test/test_display.py` | `display_handover` | 6.6 / 10.1 | 🟢 |
| 独立监督研究仿真中的控制进程 | 运动中控制进程退出 | `car_simulator/car_mpc/test/test_controller_exit.py` | `controller_exit` | 7.5 / 9.3 / 10.1 | 🟢 |

## 方案审查与复审

**范围**　scope-large。审查覆盖分系统职责、依赖、需求与性能目标、设计可逆性、调用方和验收账本。

### 初审问题及处置

| 初审问题 | 修订及验收 |
|---|---|
| 阻塞。`traj_server.cpp:190,259–291,330–334` 在负相对时间下仍可能使用未赋值位姿 | 设计第 6 节和任务 6.6 增加待生效轨迹、撤销及有限值检查。测试 `display_handover` 检查生效前无错误期望记录。 |
| 阻塞。`car_simulator_nodelet.cpp:48–55,128–133` 在 MPC 进程退出后不能依靠零加速度停车 | 设计第 6 节与任务 7.5 增加独立仿真监督。测试 `controller_exit` 覆盖暂停成功与失效，均保留失败记录。 |
| 警告。共用入口、转角与轴距的定义点不全 | 补列两个实车入口、搜索和样条初值的整数读取及偏航诊断中的常量。任务 1.3、4.2、5.2、5.4 核对同源参数。 |

### 复审核查

- 高内聚与低耦合。感知和走廊对外提供版本化数据，规划统一提交，控制和评测相互独立。未发现新增循环或隐式依赖。
- 需求与取舍。C3 和 P3 存在分离的对照组，性能假设能由实验反驳。研究分支默认关闭，可回退到原入口。
- 调用影响。上表所列③高危装配点和④数据流覆盖共用入口及车体参数。独立核算轴距 0.7 m、转角 35.5° 时最小转弯半径约 0.9813638061 m。
- 验证。OpenSpec 严格校验无问题。独立检查 6 项能力、46 个场景、46 个具名用例和 39 项任务，114 处对应关系双向一致。本结论仅针对方案。

### Issues

复审无遗留阻塞问题或警告。运行时测试留在实施阶段。

### Verdict
APPROVED
reviewed-by: subagent

Ruling: 展示时序、控制进程退出和车辆参数一致性均已写入设计、调用方分析和验收条件，复审解除初审阻塞。

## 实际系统工程影响 vs 预期

**结论**　已交付从点云到车辆控制的仿真研究分支和独立评测工具。多拓扑在长阻塞岔路增加了到达次数，全样本 P95 未下降。C3 降低误拒绝且不增加漏检的假设仍缺少配对证据。研究模式默认关闭，结论限于本次仿真。

| 对照项 | 实际结果与证据 |
|---|---|
| 实际影响的分系统 | 对照归档前的五份主规范，扩展环境地图、规划管理、局部轨迹、车辆仿真和实验工具，新增时空走廊。规划管理四条和局部轨迹一条既有需求区分了模式，原分支场景全部保留。EGVG 追加有截止时间的试算入口，保留原三参调用。补齐了 Eigen 构建依赖，沿用 ROS 消息和原版启动默认值。CMU 与 Gazebo 的既有接口不变。 |
| 实际整体性能变化 | 固定 C3 的岔路 20 对中，P2 到达 7 次，P3 到达 17 次，两组均无碰撞。平均等待从 31.703 秒降至 8.593 秒，规划耗时 P95 从 11.237 ms 增至 25.692 ms。失败计 60 秒后，两组通行时间 P95 均为 60 秒，差值的配对 95% 区间为 [−43.228, 0.000] 秒。[配对报告](tests/matrix-report.md) 列出逐场景结果。 |
| 实际是局部优化还是全局协调 | 属于全局协调。感知提供同一时刻的快照，调度比较路线和时序，样条改时后再验，控制和展示按同一编号交接。以实际车体和独立真值判定结果。单通道 P3 与 P2 分别到达 16/20、11/20，P95 同为 60 秒。 |
| 局部优化的实际全局影响 | 两次超时均未提交新轨迹，记录中未发现迟到接管。完整方案在迎面场景 20 次都已停稳，随后仍发生碰撞。进入优化的候选未出现侧向绕行。盲角可信运动观测中有 43/715 次速度误差超过 0.25 m/s，经验界不支持无条件安全结论。 |
| 模型验证 | 短路早期受阻时延迟通过，持续受阻时选择支路，两路暂时封闭且可验证停车时保留单一目标并恢复。重定时冲突与提交前观测更新的拒绝行为通过专项测试。最终整车复测四场景均无碰撞到达，详见 [验证记录](tests/verification.md)。这些条件性行为成立，不能从发布记录推断所有现实冲突均可避免。 |

### 预期行为模型与实际偏差

- 模型修正建议　区分能刹停与停稳后持续不被占用。后续模型应检查交会期间停车区的可用时长、同一拓扑内的侧向候选，以及盲角速度误差越界时的回退。保留迎面、盲角与单通道重复试验作为反例。
- 预期之外的副作用　提前出现的短间隔扫描曾使只读回放时钟回退，控制命令截断曾使平滑性统计失真，两项均已修复并复验。单通道曾出现停车未获验证，并行回归有一次观测过期，具体丢帧原因未确定。路线编号变化可能仅源于观察段延伸。
- 需求权衡处置　保留固定预算和最终复核，允许明确失败。2,640 次原始会话全部计入，17 次证据不全，108 项对照中 81 项有效、9 项仅描述、18 项无效。P2 下常规场景的 C1 与 C3 仅 58 条共同安全初值，固定输入回放没有共同危险初值。保留各对照和消融配置，不据此选定普遍最优策略。
- 场景与测试覆盖　六项能力、46 个场景、39 项已完成任务、114 对双向关联全部闭合，无孤立项或 N/A。[最终独立复审](reviews/20261218-234842-closing.md) 确认断言覆盖场景承诺、可以由反例证伪，并检查实际行为。七包回归、整车闭环及独立评分证据见 [验证记录](tests/verification.md)。
- 原始需求陈述对齐　已在同批在线观测下比较减速、等待和绕行，能分别提取固定 P2 的走廊对照和固定 C3 的规划策略对照。首批撤销验收和修正版证据分开保存。没有扩大至实车部署、三维飞行或替换原规划器。
