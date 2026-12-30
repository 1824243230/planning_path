# TGH 研究仿真与只读回放

在 ROS 1 Noetic 下，从仓库根目录运行 `./run_dynamic.sh`。它会增量构建并加载独立的 `.catkin_ws`，包含 Jackal 模型展开所需的 `realsense_ros_gazebo`。默认打开 RViz 和 xterm，使用 `./run_dynamic.sh headless:=true` 可关闭这两个窗口。首次编译需要几分钟。

手动启动时，首次在仓库根目录执行 `./run_dynamic.sh --build-only`，随后在每个新终端加载工作区。仅进入源码目录时，ROS 仍使用终端原来的包搜索路径。

```bash
source .catkin_ws/devel/setup.bash
rospack find plan_manage
roslaunch plan_manage dynamic_research.launch headless:=false
```

以下两条命令分别运行无窗口研究仿真和只读回放，需先加载工作区，两次运行使用不同的独立 ROS 会话。

```bash
roslaunch plan_manage dynamic_research.launch
roslaunch plan_manage dynamic_research.launch read_only:=true
```

研究仿真默认不开 RViz 与 xterm，传入 `headless:=false` 可开启。回放只拉起规划节点，使用外部唯一的 `/clock`，需回放 TF、`/car_odom`、`/jackal/velodyne/velodyne_points` 和 `/waypoint_generator/waypoints`。可通过 `cloud_topic` 选择点云话题。研究分支仅支持二维点云、自行车模型、仿真位姿及 B 样条。两条实车入口均关闭研究分支。

`config/dynamic_research.yaml` 由 roslaunch 展开参数后加载到规划与 MPC 各自的私有 `research` 命名空间。默认使用 `corridor:=C3 strategy:=P3 variant:=standard time_optimization:=true margin_weight:=1.0 budget_ms:=100.0`，可选 C0 至 C3、P1 至 P3、`prediction` 或 `A`。预算包含终检预留时间。车辆参数沿用原启动拼写 `wheel_base`（米）、`max_steering_angel`（度）、`max_vel`（米每秒）、`max_acc`（米每二次方秒），`ddelta_max` 为弧度每秒。制动参数仅用于本仿真。

### 拓扑、时间窗口与执行

1. 研究入口保留 EGVG 路径与自行车运动约束。P1 使用一条路径和一个固定时序。P2 在同一条路径上尝试不同限速与可等待时段。P3 在至多三条去重后的分支上轮流尝试，每支最多三个时间候选。局部引导在已观测的开口内为转弯留出空间，原路径顶点仍用于分支识别。
2. C0 检查静态栅格，C1 采用速度上界，C2 沿估计速度预测并考虑加速度误差，C3 结合两种可达域。运动估计不足或矛盾时保守降级。每个有效三次样条区间用其控制点凸包检查，重定时后重新构造走廊。研究组提交前还要通过最新快照的 C3 检查。
3. 标准组评分将已验证长度与剩余静态路程相加，以 8 m 归一化。预计总时间以 6 s 归一化，未验证部分按限速估计。移动目标近距积分除以 3，加加速度平方积分除以 1000，换路增加 0.15。可停车等待时按配置权重扣除可用时间裕度。估计尾段不会发送给控制器。
4. 交接时刻前保留活动轨迹。新观测触发剩余区间复核。没有可提交的替代方案时，检查继续加速至下次监测后能否制动，必要时提前撤销。撤销后独立复核制动与静止保持，停稳等待期间保留同一个目标。仅首条有效跟踪指令发出后，控制器才确认接管。
5. 研究模式的 MPC 从参考样条的速度和航向角速度计算前轮转角，在代价中使用与航向误差相同的权重 `rho` 惩罚转角偏差。这样可减小直线换轨时由微小航向误差引起的反复纠偏。转向角与转向速率的硬约束保持不变。

### 交接时刻与观测时延

规划器先确定未来交接时刻，再预测车辆状态、构造轨迹并复核。默认配置下首轮预定在发起后 70 ms 交接。后续按上一轮从发起到提交检查的仿真耗时选择下一轮的交接时刻。

| 上一轮情况 | 下一轮交接提前量 |
| --- | ---: |
| 未超时，耗时不超过 30 ms | 70 ms |
| 耗时超过 30 ms 或错过截止时间 | 120 ms |

上表对应默认参数。常规交接为半个规划时间格（50 ms）加上时钟误差和控制周期（各 10 ms）。如果上一轮耗时加上 20 ms 终检预留超过半格，下一轮改用完整预算安排交接。离预定起点不足 20 ms 时拒绝发布，已经求出的轨迹不能平移时刻补发。所有轮次仍受 100 ms 墙钟总预算限制，留给求解的时间上限为 80 ms。

新观测到达、交接到期或周期监测到时都会触发执行复核。若当前轨迹仍有余量，已用过的同一帧可等待新观测，避免先发一次重复规划占住下一次交接。观测延迟或当前轨迹接近结束时允许补算。监测、撤销和制动检查不受等待门槛影响。

提交事件记录求解输入的时间戳 `input_stamp`、发起时刻 `launch_stamp` 和终检使用的观测时间戳 `observation_stamp`。按轨迹编号匹配发布与控制回执的方式见[分段时延说明](../../tools/traj_analysis/README.md#观测到控制接管的时延)。

### 适用条件与诊断

- 在标准研究模式下，规划器检查直连段前方的逆向运动目标。当前帧的可信轨迹指向本车通道时，规划器尝试在已观测的空闲带内侧移，根据入弯曲率约束速度，再回到原路径。两侧条件相当时优先向右，已形成侧向间距后保持该侧。开口不足时沿用原来的通行时间搜索和停车检查。可在浏览器中打开[迎面会车实录对比](../../../docs/encounters/oncoming.html)。
- 观察点之后的目标尚未确认运动时，P2 和 P3 会为接近中的检测结果预留停车距离。遇到即将遮住慢速目标的分隔墙时，车辆会在转弯前减速，争取在目标消失前完成连续观测。降速不会把目标直接判为静止。
- 在一个反应周期内从静止出发并停稳的短段上，若当前扫描已超过半个时间格，规划器会等到新扫描到达或短段结束再求解。执行监测、撤销与独立制动检查继续运行。三个场景的结果、失败记录与复现步骤见[会车与遮挡评测](../../../docs/encounters/README.md)。
- 低速通过窄门时，P2 和 P3 还可以从非零初速衔接两步直线停车段。短段与普通轨迹采用同一交接策略，发布前仍须检查接管时刻、制动包络与停车保持。侧方已停住的目标可能再次横穿，接近时根据侧向净距限制候选速度。原理、适用条件与实测见[短视距下的动态避障](../../../docs/visibility-planning.md)。
- 试验场景的障碍物为半径 0.35 m 的不透明直立圆柱。跟踪器根据当前扫描拟合圆心。遮挡推断用同一高度带的实测射线和已测静态墙面限制隐藏目标的可能入口。已见过的地面再次被遮挡时，不沿用旧的可见性。缺少最小尺寸保证时把 `hidden_min_radius` 设为零，禁用基于最小尺寸的收缩。更换目标形状或雷达后需重新验证感知与误差设定。
- EGVG 搜索不到完整路线时，可尝试在阻塞面之前的已见区域建立局部观察点。每条前缀仍需检查交接、运动约束、刹停和保持。观察点不会替换原始导航目标。
- `/tgh_research/decision` 记录感知时间、轨迹编号、实际采用、候选、分支、超时及首次冲突。停车验证失败时查看 `stop_reason`、`stop_blocker`、`stop_x`、`stop_y`，它们与候选失败原因分开。未验证停车一律按失败计入评测。
- 仿真入口、回放、批量实验和失败计分见 [评测说明](../../tools/traj_analysis/README.md)。启用研究功能并不代表四场景或完整对照试验已通过。

可用以下命令离线核对展开后的最终参数，或在相同场景运行原版 TGH 对照。原入口保留 CMU 默认值。

```bash
roslaunch --dump-params plan_manage dynamic_research.launch wheel_base:=0.7 max_steering_angel:=35.5
roslaunch plan_manage kino_replan.launch B_Spline_LocalPlanner:=true sim_pose:=true headless:=true
```

两种仿真都支持 `world_name`、`init_x`、`init_y` 和 `init_phi`（度）。`dynamic_research.launch` 默认在 `scene_6` 入口的 `(-21.25, 0)` 处沿 x 轴正方向起步。直接使用旧入口 `kino_replan.launch` 时仍沿用原有初始参数。Gazebo 世界坐标相对规划坐标的 x 偏移为 +20 米。切换实验前结束当前仿真并清理其 ROS 会话。

在 RViz 的 `world` 坐标系下，等待点云出现，用 **2D Nav Goal** 在走廊内的 `(-10.12, 0.59)` 附近拖出目标。**2D Pose Estimate** 无法重置仿真车辆。更换地图时请把起点和目标放在墙内的通行区域，并预留车身和制动空间。

默认位姿仿真由 `car_simulator` 提供里程计并同步 Gazebo 模型，只启用规划用的 Velodyne 雷达，无需加载 RotorS、RealSense 深度插件或轮速控制器。长走廊中，同方位没有障碍回波时，规划器只利用实测地面射线高于 0.25 米的部分更新可见区域。超出测距或被遮挡的区域不据此清空。

脚本构建的 `tgh_velodyne_gpu` 插件使用原有的 16 线 GPU 雷达驱动，确保 Gazebo 退出时先断开驱动回调，再释放雷达相机。手动按目标编译的工作区也需要构建这个插件。

行驶中重新下发目标时，车辆先制动。标准规划模式在后方目标有直达路径时会尝试向前转弯并切回原路线。只有在已观测的空闲区能容纳转弯、并且轨迹通过动态避障和制动检查时才执行。车辆不倒车。为避免在终点附近反复绕圈，目标离车小于最小转弯半径的 3 倍（默认 1.5 米）时不启动这种掉头动作。

### 在旧版 TGH 入口运行 KinodynamicAstar2D

默认的 `./run_dynamic.sh` 仍用 `TimedSearch` 做局部规划。要在仿真中运行 [KinodynamicAstar2D](../path_searching/src/kinodynamic_astar_2D.cpp)，请先编译，再从仓库根目录启动旧版 B 样条分支。

```bash
source .catkin_ws/devel/setup.bash
roslaunch plan_manage kino_replan.launch B_Spline_LocalPlanner:=true sim_pose:=true
```

搜索以拓扑路径为引导，用位置、航向和有符号速度 `(x, y, yaw, v)` 区分状态。每段保持纵向加速度和前轮转角恒定，沿直线或圆弧推进。普通扩展和 Dubins 直连都检查碰撞、速度上限 `max_vel` 和合加速度上限 `max_acc`（同时计入纵向和横向分量）。只有显式调用搜索接口并将 `dynamic` 设为 `true` 时，搜索才把时间加入状态索引并按到达时刻查询障碍物预测。

设纵向加速度为 `a`、前轮转角为 `δ`、轴距为 `L`。在时长 `dt` 内，速度变为 `v + a·dt`，有符号行驶距离为 `s = v·dt + a·dt²/2`，航向变化为 `s·tan(δ)/L`。转弯时横向加速度为 `v²·tan(δ)/L`，搜索用段内最大车速检查合加速度。换向必须经过零速状态。

每段代价为 `(w_time + a²)·dt`，再按配置乘上转弯、转角变化和倒车的惩罚系数。启发项通过剩余路程、当前速度、目标速度和加减速上限估算时间。拓扑引导和启发权重会影响搜索顺序，不保证全局最优。

`search_2D/vel_resolution` 是速度分辨率（m/s）。`search_2D/acc_discrete_num` 指定正、负加速度各自的采样档数，取正整数，未设置时沿用 `search_2D/vel_discrete_num`。轨迹采样保留搜索中每段的原始时长，后续 B 样条优化仍可能调整时间。搜索不保证转角变化率或加加速度满足上限。

本包基于 [Fast-Planner](https://github.com/HKUST-Aerial-Robotics/Fast-Planner) 开发。返回[项目首页](../../../README.md)。
