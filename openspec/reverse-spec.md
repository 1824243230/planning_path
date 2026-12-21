# Reverse-Spec 报告 · TGH-Planner 与 SANDO 动态避障

**结论**　建议保留 TGH 的 EGVG 多拓扑引导、二维车辆搜索、B 样条和 MPC 跟踪。要处理未知场景中突然进入视野的运动障碍物，首先要让实时点云产生带观测时间的目标轨迹，再让局部规划与执行检查在同一时间轴上使用这些轨迹。当前单独开启 `manager/dynamic_environment` 无法完成这条链路。

本文记录 2026-12-12 的 TGH-Planner 基线。文中的“当前”、统计、风险、建议和复核结果均以当时的工作树为准。代码路径和行号已更新到整理后的目录，便于定位对应实现。当前动态规划入口与用法见[动态仿真说明](../src/planning/plan_manage/README.md)。

## 范围与证据

- 2026-12-12 检查外层仓库 `c1b5256` 及当时的工作树。保留既有 A* 文件和编辑器改动。外层有 537 个跟踪文件、33 个 ROS 包。按 C++ 源码及头文件、Python、Shell 和 MATLAB 统计，208 个文件共 64,702 行，含注释、空行和随仓第三方代码，未计入未跟踪的 `3rd/` 和 `sando/`。
- 本地历史有 53 次提交，2025 年 10 月、11 月和 2026 年 1 月分别为 13、2、2 次，最近提交为 2026-01-11。可见 NLopt 与射线测试程序，未见独立的自动化测试套件、启用的 catkin 测试注册、仓库级 CI 或 `package.json`。
- 对照分析使用本地独立仓库 [SANDO 的 `1a738df` 版本](https://github.com/mit-acl/sando/tree/1a738df919f9abe60cee3c1afbecd72579da8f6f)，其 10 个依赖子模块未检出。外层 Git 未跟踪该目录，以下 SANDO 链接均指向该版本的上游源码。分析限于可见源码、参数和启动指令，未编译或运行机器人与 Gazebo。

## 识别的分系统与各分系统 spec

初版规范按六个源码目录划分，将原 `TGH_Planner/` 细分为地图、规划调度、局部轨迹三个行为单元。下表按当前目录列出对应实现。规划包集中在 `src/planning/`，共享消息和服务包位于 `src/interfaces/`。

| 分系统及基线 | 代码范围 | 负责的数据和行为 |
|---|---|---|
| [环境地图](specs/environment-map/spec.md) | `src/planning/plan_env` | 按观测时间投影、占据融合、地图距离及可选的已编号物体预测 |
| [全局拓扑图](specs/dynamicvoronoi/spec.md) | `src/planning/dynavoro`（包名 `dynavoro`） | 维护二维距离场、Voronoi 骨架、EGVG 和几何候选 |
| [规划与重规划](specs/planning-management/spec.md) | `plan_manage` 的 FSM 与管理器、`path_searching` | 目标与执行状态、路径容器、引导选择、车辆搜索和碰撞响应 |
| [局部轨迹](specs/local-trajectory/spec.md) | `bspline`、`bspline_opt`、管理器的轨迹生成及 `traj_server` | 控制点、时间节点、偏航、轨迹输出和记录 |
| [车辆控制与仿真](specs/car-simulator/spec.md) | `src/vehicle/` | MPC 参考时间、控制输入、车辆积分及位姿重置 |
| [CMU 局部规划](specs/cmu-planner/spec.md) | `src/cmu/` | 传感器配准、地形、前视目标、局部路径及速度控制 |
| [Gazebo 场景](specs/gazebo-sim/spec.md) | `src/simulation/`、`src/tools/egvg_record` | 场景与模型、底盘控制分支、独立轨迹记录 |
| [实验工具](specs/experiment-tools/spec.md) | `src/tools/` | 交互与预设航点、路程及耗时记录 |

## 分系统间接口图

实线表示主数据流，虚线表示有条件的接口。图中的物体预测只在已配置有效数据源且启用预测时参与目标检查。

```mermaid
flowchart TD
  U["RViz / 预设航点"] --> W["waypoint_generator"]
  W -->|"/waypoint_generator/waypoints"| F["KinoReplanFSM / FastPlannerManager"]
  G["Gazebo / Jackal"] -->|"雷达点云 + TF"| M["SDFMap / EDTEnvironment"]
  M -->|"二维占据"| V["VoronoiLayer / EGVG"]
  V -->|"距离场与几何候选"| M
  M -->|"距离查询与候选路径"| F
  D["已编号物体位姿与尺寸"] -.-> P["ObjPredictor"]
  P -.->|"预测盒与目标净距"| F
  F --> T["TopologyPRM 引导选择"]
  T -->|"稠密路径，TGH 分支"| K["KinodynamicAstar2D"]
  M -->|"当前二维距离"| K
  K --> B["B 样条优化、重定时和偏航"]
  M -->|"距离、梯度、未知格"| B
  B -->|"/planning/bspline"| C["car_mpc"]
  B -->|"/planning/bspline"| R["traj_server 展示与记录"]
  F -->|"/planning/replan"| C
  T -->|"/TopoPlan/guide_path，CMU 分支"| L["CMU 局部规划与跟踪"]
  G -.->|"点云与传感器里程计"| S["sensor_conversion"]
  S -->|"配准点云与地形分析"| L
  L -->|"/cmd_vel"| G
  C -->|"/car/cmd 或 /cmd_vel"| I["车辆运动学仿真"]
  I -->|"/gazebo/set_model_state"| G
  I -->|"/car_odom"| F
  I -->|"/car_odom"| C
  S -->|"/car_odom"| F
```

**接口稳定性与反馈回路**

- **跨节点公共接口**　两条分支共用目标、里程计和拓扑引导。[轨迹消息](../src/planning/plan_manage/msg/Bspline.msg#L1) 的 `start_time`、`traj_id`、`knots`、`pos_pts`、`yaw_pts` 和 `yaw_dt` 决定轨迹重建。MPC 和展示节点分别直接订阅该消息。修改消息或起始时间语义会同时影响两个消费者。
- **进程内接口**　[SDFMap 向 VoronoiLayer 交付占据并取回距离](../src/planning/plan_env/src/sdf_map.cpp#L1941)，[TopologyPRM 经地图请求候选](../src/planning/path_searching/src/topo_prm.cpp#L223)，[路径选择](../src/planning/path_searching/src/topo_prm.cpp#L1706)同时返回稠密路径并发布稀疏路径。这是双向数据交换，地图和拓扑图并非两个必须独立启动的节点。
- **闭环与隐式依赖**　指令改变车姿，车姿影响下一帧 TF、地图与重规划。两种里程计来源共用 `/car_odom`。坐标系、场景偏移、栅格分辨率、车体尺寸、轴距和时钟属于跨模块假设。地图内存用 `1` 表示占据，普通 ROS 栅格用 `-1` 表示占据、`125` 表示未知，二值栅格用 `100` 表示占据并合并空闲与未知。[发布编码](../src/planning/plan_env/src/sdf_map.cpp#L2568)与 [Voronoi 订阅入口](../src/planning/dynavoro/src/voronoi_layer.cpp#L51)需要一起解读。

## 基线中的动态障碍物链路

| 环节 | 已有行为与源码依据 | 对未知运动障碍物的影响 |
|---|---|---|
| 观测 | [雷达回调](../src/planning/plan_env/src/sdf_map.cpp#L2102)按点云时间戳取得 TF，投影并更新地图。 | 可看到新占据，地图主链未生成跨帧物体 ID、速度和预测。 |
| 预测 | [启动配置](../src/planning/plan_manage/launch/kino_algorithm.xml#L112)默认关闭。[预测器](../src/planning/plan_env/src/obj_predictor.cpp#L74)默认 10 个编号、1 Hz，订阅 `/dynamic/pose_<i>`、`/dynamic/obj`，用[最近两点](../src/planning/plan_env/src/obj_predictor.cpp#L211)作恒速拟合。 | 现有 [obj_generator](../src/planning/plan_env/src/obj_generator.cpp#L83) 可提供模拟位姿与尺寸，两套主启动配置都未启动它。 |
| 目标净距 | [FSM](../src/planning/plan_manage/src/kino_replan_fsm.cpp#L307) 在动态分支用轨迹时长查询终点及其邻域。[粗查接口](../src/planning/plan_env/src/edt_environment.cpp#L151) 在非负时间取地图与预测三维包围盒距离的最小值。 | 这项检查仅覆盖目标候选，二维地图模式仍使用三维预测盒。 |
| 搜索 | [搜索调用](../src/planning/plan_manage/src/planner_manager.cpp#L371) 传入的布尔量是 `init`，[dynamic 默认为 false](../src/planning/path_searching/include/path_searching/kinodynamic_astar_2D.h#L123)。[运动扩展](../src/planning/path_searching/src/kinodynamic_astar_2D.cpp#L296)及 [Dubins 连接](../src/planning/path_searching/src/kinodynamic_astar_2D.cpp#L593)查当前二维距离。 | 搜索的时间索引选项自身不能对未来占据作碰撞判定。 |
| 轨迹优化 | [距离代价](../src/planning/bspline_opt/src/bspline_optimizer.cpp#L362)使用 `evaluateEDTWithGrad2D(..., -1.0, ...)`。[感知优化](../src/planning/bspline_opt/src/bspline_optimizer.cpp#L689)检查未知边界和可见性。 | 当前代价没有逐时段走廊约束。未知区域可见性与已观测目标的运动预测是两个问题。 |
| 执行监测 | [0.05 秒定时回调](../src/planning/plan_manage/src/kino_replan_fsm.cpp#L58)在 B 样条执行状态调用[轨迹检查](../src/planning/plan_manage/src/planner_manager.cpp#L266)。前向步长 0.02 秒、直线距离范围约 6 米、触发净距小于 0.15 米，查询时间固定为 `-1.0`。 | 轨迹采样点具有未来时刻，障碍物仍按当前地图查询。检查通过不能排除未来横穿。 |

## SANDO 中值得借鉴的机制

以下依据本地 ROS 2 源码，仿真配置采用 [astar_heat 与 dynamic](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/config/sando.yaml#L69)。其中“预测轨迹”与“可达范围”承担不同职责。

| 层次 | SANDO 的实际处理 | TGH 的对应位置 |
|---|---|---|
| 在线感知 | [跟踪节点](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/obstacle_tracker_node.cpp#L168)按点云时间查 TF，降采样、滤高、欧式聚类、最近邻关联、更新位置/速度/加速度状态。[预测发布](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/obstacle_tracker_node.cpp#L441)对外推样本拟合多项式，以 `predicted_trajs` 传递 ID、尺寸、时段和不确定性。 | 在 `plan_env` 的点云投影之前保留时间戳和三维簇信息。按地面车辆有效高度处理，再投影到平面。 |
| 全局软代价 | [轨迹缓存](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L1482)按 ID 更新并按接收时间清理。[未来位置采样](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L2122)用于[热度图](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/include/hgp/map_util.hpp#L470)，[图搜索](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/graph_search.cpp#L620)把热度加入边代价。 | 可给 `TopologyPRM` 的多条引导路径增加风险评分，减少偏向即将被阻断的路线。软代价无法排除冲突。 |
| 局部时空走廊 | [规划器](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L1250)按时间分配构造 N 个时间层，对 P 条空间路径段形成 [N × P 组凸多面体](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L464)。[障碍膨胀](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/hgp/hgp_manager.cpp#L620)以当前估计中心为基准，在[已合并的半尺寸](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando_node.cpp#L1050)上叠加 `障碍物速度上界 × 层末相对时间 + 位置误差`，可同时膨胀未知边界。 | 可将空间单元降为二维凸多边形，时间层对齐实际 B 样条节点区间。以当前位置为中心的保守膨胀与沿预测均值移动的包围盒需要分别评估。 |
| 轨迹约束 | [求解器](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/gurobi_solver.cpp#L4034)用二元选择和线性不等式，使一段的四个控制点共同落入当层至少一个非空多面体。 | 每个非零长度三次 B 样条区间有四个局部支撑控制点。可验证这四点属于同一时段的同一凸区域，利用凸包性质约束整段位置。车辆转向、制动和跟踪误差仍要单独校验。 |
| 执行与失败 | [重规划失败](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L611)时不追加新计划，[目标队列](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando.cpp#L1592)保留最后一个点。 | 地面车要显式验证剩余轨迹和制动过程。保留末点或暂停发布指令均无法单独证明车能停住。 |

**未知动态演示的证据边界**　用临时目录和仓库内的 world 文件运行 `run_sim.py --mode unknown_dynamic --dry-run` 的启动指令生成逻辑，未启动 ROS 2。默认输出含 `publish_trajs:=true trajs_topic:=/trajs`，且未传 `use_obstacle_tracker:=true`。[仿真节点](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sim/dynamic_forest_node.cpp#L278)向该话题发布解析真值，[规划节点](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/src/sando/sando_node.cpp#L137)默认可订阅它。[点云跟踪器](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/launch/onboard_sando.launch.py#L39)默认关闭。显式传 `--trajs-topic /trajs_ground_truth` 后，生成的真值话题确实改变，[基准脚本](https://github.com/mit-acl/sando/blob/1a738df919f9abe60cee3c1afbecd72579da8f6f/scripts/run_sim.py#L1205)也采用此隔离方式。仅切换话题仍需确认跟踪器实际供数，不能由演示名称推断已验证纯感知闭环。

## 已知风险与技术债

1. **预测数据可能不足或过期。** [恒速拟合](../src/planning/plan_env/src/obj_predictor.cpp#L211)直接回退两次迭代器并对时间矩阵求逆，未保护少于两帧、时间戳相同的输入。[尺寸回调](../src/planning/plan_env/src/obj_predictor.cpp#L193)直接用 ID 索引，收齐后退订。在线出现、消失、重新关联的物体不满足这些假设。
2. **时刻与时长混用。** [采样](../src/planning/plan_env/src/obj_predictor.cpp#L45)使用消息到达时刻减 `global_start_time_`，目标粗查传入 `duration_`，[预测求值](../src/planning/plan_env/include/plan_env/obj_predictor.h#L88)直接使用该值。两者缺少显式时间原点转换。点云的 [TF 等待循环](../src/planning/plan_env/src/sdf_map.cpp#L2123)还可能阻塞[单线程回调](../src/planning/plan_manage/src/fast_planner_node.cpp#L123)。
3. **轨迹时间会变化。** [起始时间](../src/planning/plan_manage/src/planner_manager.cpp#L343)在搜索前记录。[时间重分配](../src/planning/plan_manage/src/planner_manager.cpp#L612)最多三轮，最终返回成功前未强制要求可行标志为真，也未按最终节点复查动态冲突。[MPC](../src/vehicle/car_mpc/src/car_mpc_nodelet.cpp#L278)还使用 `dt + 0.05` 秒前瞻。重规划时 [MPC](../src/vehicle/car_mpc/src/car_mpc_nodelet.cpp#L550) 和 [展示端](../src/planning/plan_manage/src/traj_server.cpp#L227)分别将旧轨迹剩余时长参数限制在 0.1 和 0.01 秒内，展示轨迹不能代替控制端执行证据。
4. **全局引导可能失效。** [无可用强节点时](../src/planning/dynavoro/src/voronoi_layer.cpp#L758)可能返回起终点直线。新目标会清空拓扑容器，但[局部搜索另存的上次引导](../src/planning/plan_manage/src/planner_manager.cpp#L366)在新引导为空时仍可复用。任何候选都须独立复查。
5. **实验指标需核实。** [Voronoi 更新耗时](../src/planning/dynavoro/src/voronoi_layer.cpp#L170)在 `VERBOSE` 条件内赋值、在条件外发布。未验证测量来源时，不能直接用 `/egvg_runtime` 的数值判定实时性。

## 建议的下一步

**建议先在 TGH 的 B 样条分支做二维适配。** 不改动 CMU 路径、`plan_manage/Bspline` 消息和独立 SANDO 仓库。第一轮可以只回放和检查，不向车辆发送新增控制指令。以下均为建议，未写入现状契约。

1. **建立可回放的预测输入。** 从同一份带时间戳的雷达点云分流，在 `world` 系进行聚类、跨帧关联和运动估计。每轮提供只读快照，包含版本、目标 ID、观测时刻、平面中心和半尺寸、速度、误差范围与预测有效期。区分“观测正常且无目标”和“观测缺失”。低置信目标保留占据信息，评估移动物体在静态地图中的残影，避免清除真实静态障碍。
2. **先让冲突可观察。** 给定物体观测时刻 `t_obs`、轨迹起始时刻 `t_start` 和样条相对时间 `τ`，统一以 `t_start + τ - t_obs` 作为预测偏移。用同一版本数据检查搜索候选、优化后的轨迹与执行中的剩余轨迹，记录首个冲突时间和 ID。超出预测有效期需明确标为未覆盖。先在离线回放中检验时钟、遮挡与延迟。
3. **加入二维分时走廊。** 沿选中的拓扑引导构造二维凸区域，从每个时间区间的可行空间中排除该时段内障碍物的可达范围，并考虑车体外形、定位与跟踪误差、遮挡和未知边界。首版可预先为每段选择凸区，检查相邻段共享控制点的约束是否相容。现有 NLopt 距离惩罚不提供硬约束保证。若仅将走廊用于候选筛选，应明确标为筛选版本。求解器选型可在得到可行率与耗时数据后决定。
4. **验证最终发布及执行。** 任何重定时或起始时间变化后，依据最终 `knots` 重建区间并复核。对计算期间到达的新观测再检查，验证车速、转向、曲率、实际跟踪误差及制动段。若走廊为空、预测过期或求解超时，拒绝未验证的新轨迹，检查旧轨迹与可执行的减速停车方案。停车过程也可能与运动目标冲突，需独立验证。

### 建议的首批验收场景

| 场景 | 可检查的结果 |
|---|---|
| 静态回归 | 关闭新功能后，固定地图和航点，两套启动分支保持原消息类型、目标处理和控制来源。 |
| 相同路口，不同相遇时间 | 给同一组几何路径配置已知的占用时间窗。重叠时报告冲突，不重叠时区分无时间冲突与保守膨胀导致的拒绝。 |
| 盲角突然横穿 | 不给规划器注入真值轨迹。记录首次可见点云、建轨、首次预测冲突、重规划、控制生效和实测最小车体净距。 |
| 轨迹重定时 | 构造原时间分配可通过、重分配后发生冲突的用例。复核应阻止后者发布。 |
| 丢帧、乱序与遮挡 | 注入同时间戳、过期轨迹、目标消失及 TF 延迟。记录数据有效性、缓存清理和降级动作，避免将断流当作道路畅通。 |
| 走廊阻断或计算超时 | 核对下发轨迹编号、实际控制与里程计，检查是否执行了经复核的备用轨迹，记录仍无法规避的情形。 |

对照原始 TGH、仅增加预测检查、再增加分时走廊三组，固定场景、种子与车体配置。真值只进入独立评测端。建议统计碰撞次数、到达率、最小车体净距、误拒绝率、预测误差、从观测到控制生效的延迟分位数（P50/P95/P99）及超时率。具体时限和误差上界需结合目标车辆测量，当前没有性能实测结果。

建议下一条变更使用 `/td-propose add-dynamic-obstacle-prediction`，先确定感知快照、统一时间和离线冲突判定，再以此为输入设计分时走廊。

## 复核记录

在仓库根目录加载 ROS Noetic 和已构建的工作区后，可用以下命令复核。包搜索路径已适配当前目录。两个 roslaunch 命令只解析启动文件，不启动节点。

```bash
~/.local/bin/openspec validate --specs --strict
export ROS_PACKAGE_PATH="$PWD/src:$ROS_PACKAGE_PATH"
for mode in true false; do
  roslaunch --nodes plan_manage kino_replan.launch B_Spline_LocalPlanner:="$mode" sim_pose:="$mode"
  roslaunch --dump-params plan_manage kino_replan.launch B_Spline_LocalPlanner:="$mode" sim_pose:="$mode" |
    grep -E '/(dynamic_environment|only2D|B_Spline_LocalPlanner|use_sim_time|perception_data_type):'
done
```

基线检查时，OpenSpec 严格校验通过全部 8 份规范，包含 33 条要求和 65 个场景。校验只检查文档结构，场景尚未作为自动化测试执行。以下为本机 ROS Noetic 解析结果。两个参数可独立取值，这里只检查 README 给出的两种组合。

| `B_Spline_LocalPlanner` / `sim_pose` | 解析出的关键节点 | 共用参数 |
|---|---|---|
| `true / true`（TGH） | `car_simulator`、`car_mpc`、`fast_planner_node`、`traj_server`、`gazebo` | 二维模式，雷达输入，动态预测关闭 |
| `false / false`（默认，EGVG + CMU） | `slam_sim_output_node`、`pathExecution`、`localPlanner`、`pathFollower`、`terrainAnalysis`、`fast_planner_node`、`gazebo` | 二维模式，雷达输入，动态预测关闭 |

基线中的[顶层文件](../src/planning/plan_manage/launch/kino_replan.launch#L81)设置 `/use_sim_time=false`，随后 [Gazebo 启动文件](../src/simulation/gazebo_simulator/launch/gazebo_sim.launch#L5)传入默认值 `true`。当时两套展开参数均为 `true`。当前顶层文件已显式设置 `/use_sim_time=true`。回放时仍需核对实际 `/clock`、点云和里程计时间戳。
