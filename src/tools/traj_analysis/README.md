# 动态场景评测

本包配合 ROS 1 Noetic、Gazebo、VLP-16、车辆模拟器和 `plan_manage`。Gazebo 的 GPU 雷达需要可用的渲染环境。先在仓库根目录构建并加载工作区，再进入本包运行后续命令。

```bash
./run_dynamic.sh --build-only
source .catkin_ws/devel/setup.bash
cd src/tools/traj_analysis
```

## 快速检查

```bash
python3 -B -m unittest discover test -v
python3 -B scripts/run_trials.py --suite matrix --jobs 4 --out /tmp/tgh-registration
```

第一条运行离线用例，实际 Gazebo 用例另由 rostest 运行。`calPathInfo`、`calTrajInfo`、`drawTrajMap` 的构建产物位于仓库根目录下的 `.catkin_ws/devel/lib/traj_analysis/`。使用外部工作区时，可将 `TRAJ_ANALYSIS_LIB` 指向对应的可执行文件目录。前两个程序保留路径文件参数用法。

第二条只生成运行清单、配置副本及预先验证的几何样例。首次登记的目录须新建或为空。每个实际会话独立分配回环地址的 ROS 和 Gazebo 端口、ROS_HOME 和日志目录，端口避开 Linux 自动分配范围，使用进程间锁避免同机启动器重复选择，核对私有 master 的进程号后才拉起节点。请勿单独启动记录器。原版使用 `kino_replan.launch`，研究组使用 `dynamic_research.launch`，均以仿真位姿和 30 m × 30 m 地图运行。研究组启用独立控制监督器。

从源码运行时，清单中的 `sources_sha256` 根据 `src/` 下的源码、脚本、启动文件和配置计算。没有可用的 Git 仓库时，`git` 字段为 `null`，仍会记录校验和。仅安装了 ROS 包时，启动器跳过源码扫描。

在仓库根目录也可以用 `catkin_make -C .catkin_ws --source "$PWD/src" run_tests_traj_analysis` 和 `catkin_test_results --verbose .catkin_ws/build/test_results` 检查已注册的用例。

## 四场景与真值隔离

```bash
python3 -B scripts/run_trials.py --execute --suite four --out /tmp/tgh-four
python3 -B scripts/run_trials.py --execute --replay /tmp/tgh-four/cross-01-C3_P3/inputs.bag --out /tmp/tgh-replay
python3 -B scripts/score_trial.py /tmp/tgh-four/cross-01-C3_P3
```

也可在构建时设置 `-DTGH_GAZEBO_TESTS=ON` 注册整车测试。在没有其他 Gazebo 实例占用端口的终端中运行 `rostest traj_analysis default_navigation.test` 可检查默认场景的 RViz 目标、轨迹提交、停车和 Gazebo 模型位置。

`rostest traj_analysis closed_loop.test` 运行四个场景，并对横穿场景的实录输入做三次只读回放。默认录制阶段的墙钟上限为 240 秒，`--timeout` 接受有限正秒数。进程清理和计分另计。仿真计分截止始终为 60 秒。单次完整横穿录包可占数百 MB。

固定种子 1，每次从空图仅发一个终点。车体中心从 world (0, 0) 出发，朝向正 x，终点 (8, 0)。障碍物由仿真时间驱动，按 `config/dynamic_trials.yaml` 给出的时刻和中心坐标作三次平滑插值。正常组按速度上限 1 m/s、加速度上限 1 m/s²、半径 0.35 m 生成。原始 Gazebo 场景按 (20, 0) 平移。脚本仅从 Gazebo 模型状态获取实际障碍中心，订阅图中规划器必须使用点云且不得订阅评测真值。

| 场景 | 闭环检查 |
| --- | --- |
| cross | 车体沿短路延迟通过，观测到横穿目标并让行 |
| fork | 长时间阻断短路，选择并实际经过分隔墙北侧支路 |
| hold | 唯一通道受阻，连续停稳至少 1 秒，漂移不超过 0.03 m，后续新解接管并通过 |
| blind | 从雷达位置被墙遮挡的目标进入视野，实测目标与同帧轨迹匹配，后续通过复验的解被接管 |

每个功能场景先用独立运动样例验证直穿会碰撞，且存在符合车辆限值的无碰撞轨迹。盲角的视线计算使用雷达相对 base_link 的 0.2 m 前移量。样例不传给规划器，不计入到达率。真实闭环要求完成行为检查、按时到达、无碰撞、无超预算结果生效，并留下完整的实测记录。

只读回放分别发布原真值、断开真值、反转障碍轨迹的 y 分量。三轮各自使用同一包内的 TF、里程计、目标和点云。按扫描时刻后至少 20 ms 接收、至少 50 ms 后规划。若两帧间隔很短，接收时刻至少比上一轮结束时刻晚 1 µs，防止时钟回退清除导航目标。目标到来前每帧在接收后 30 ms 结束，开始规划后才按约 10 Hz 同步步进仿真时钟，等待每轮计算结束再继续。重复或乱序帧保持原时间戳，投递时不推进时钟。

隔离检查比较实际订阅图、点云数据摘要、真值样本数和摘要，以及逐条快照编号、目标状态、动作与分支。若三次都只产生 FAULT，同样判为失败。回放不启动控制器，无法提供闭环时延或碰撞证据。

## 配对矩阵

先核对四场景的 `report.json`，确认四个 `functional_pass` 都为真，再执行正式矩阵。启动器允许事先生成清单，由实验人员核对验收结果和冻结版本。

```bash
python3 -B scripts/run_trials.py --execute --suite matrix --jobs 4 --out /tmp/tgh-matrix
python3 -B scripts/summarize_trials.py /tmp/tgh-matrix
```

所有套件默认串行。`--jobs` 可取 1 至 4，限制同一时间运行的独立会话数。清单中的 `resources` 记录并发上限、每会话数值库线程数和单次录制墙钟上限。并发不会增加单轮规划预算或延长录制时间。每个会话仍独占自己的端口和日志目录。批量运行结束后逐场景从原始记录重算报告。

完整实验包含 12 个场景 × 20 个种子 × 11 个组，共 2640 次。静态、横穿、长阻塞、单通道、盲角、迎面、慢速前车、多目标、噪声和丢帧各自报告，越界加速和不可避让单列对抗组。种子 2 至 20 改变远端墙位置和障碍物出发时刻，同一配对固定变化量。噪声由种子控制，丢帧按扫描序号触发。研究组每轮预算 100 ms，原版保留原有规划行为，登记为 `budget_enforced=false`。与原版的比较只列逐种子差值，标记为 `descriptive_only=true`，不纳入等预算推断。组间共享场景、传感器协议和资源配置，实际闭环车辆位置与视野可以不同。

- 固定 P2 比较 C0、C1、C2、C3。对两组共同的同一时空候选，用独立真值核对误拒绝与漏检。未覆盖整个候选时段、没有共同样本或分母为零时，不作相应结论。
- 固定 C3 比较 P1、P2、P3。检验双通道组 P3 相对 P2 的全样本通行时间 P95 是否下降，同时核对到达数和碰撞数。
- 原版、仅预测、方案 A、关闭时间优化、关闭裕度权重各自登记。相同的 C3 + P3 样本只计一次。

可追加 `--scene fork --seed 1 --group C3_P3` 做诊断。筛选后的部分运行会保留记录，并以非零状态标记整套实验未完成。运行中断后可直接用汇总命令从已登记清单重建报告。缺失的运行仍计入分母。

如需按先前清单继续，在资源、工作区源码和参数保持不变时使用相同的套件与筛选条件，增加 `--resume`。例如先登记完整矩阵，核对后运行以下命令。

```bash
python3 -B scripts/run_trials.py --suite matrix --jobs 4 --execute --resume --out /tmp/tgh-registration
```

同一目录只允许一个运行器。续跑时保持首次登记的 `--jobs` 和 `--timeout`。续跑仅启动尚未创建目录的会话。已完成、失败或中途中断的目录全部保留，缺失证据仍会使配对无效。使用 Ctrl-C 或 SIGTERM 会停止分配新会话，清理运行中的进程并标记中断。请等待运行器完成清理后再续跑。强制终止或断电可能留下未写完的目录，汇总仍将其计入分母。变更配置、代码或硬件资源后应另行登记。

## 输出与判定

- 每个非回放会话从现有 Gazebo 启动文件生成本地 `simulator.launch`。只为 `spawn_model` 加入起始姿态，应用同样的场景偏移和 0.1 m 车身高度。这样整车在第一次物理更新前已处于给定起点，避免轮组从原点瞬移时出现异常。默认启动及实车入口不使用该副本。
- `manifest.json` 和 `dynamic_trials.yaml` 保存登记清单、假设、版本、资源和预检。各次目录保留 `spec.json`、`launch.json`、生成的 `scene.world`、日志及 `record.json`。记录包含点云时刻、里程计、真实模型状态、轨迹、决策、指令、接管与撤销。控制丢失另有 `control_lost.json`，启动或录制中断可有 `failure.txt`。
- `base_pose` 仅供独立排查仿真模型位置与姿态，按仿真时间、Gazebo 三维位置和四元数 x、y、z、w 记录。规划节点不订阅该流。候选的 `seed_profile` 保存优化前的时间、位置、航向、速度和转角，`path` 保存实际样条采样，`tail_length_m` 为评分中的未验证余程。跨走廊按完整的优化前候选和相对时刻配对，`seed_profile_coverage` 列明各种子的可比数量。
- `score.json` 给出单次指标。计分从发出目标至确认到达或满 60 秒为止。`evaluation_end_s` 给出相对结束时刻，`excluded_decisions` 为窗口外决策数。原始记录保留预热与结束后的数据。只对有实测值覆盖的相邻样本插值扫掠端点，确认停稳仍使用独立实测样本。独立几何按 0.458 m × 0.41559 m 的车身与轮组包络，以 base_link 的实测位置和朝向，连续扫掠静态墙和移动圆柱。平移段使用凸多边形距离，航向细分保留至多 0.5 mm 的旋转误差外包。缺少覆盖实测时段的真值或里程计时，净距、接触次数和碰撞字段写为 `null`。
- 到达要求距终点不超过 0.2 m，连续三个独立控制周期有新鲜里程计且速度绝对值不超过 0.02 m/s。碰撞、控制失联、未确认停车和迟到采用均计失败。观测至控制生效时延按唯一已提交的轨迹编号和控制器实际接管事件计算。接管事件使用记录器收到消息时的仿真时间。研究模式按编号核对发布和提交，运动或到达须有实际接管记录。未接管的轨迹须仍未生效或在生效时附近撤销。跨进程记录容差为一个控制周期加时钟误差共 20 ms，不改变控制器的生效边界。观测和里程计失效导致无法复核停车时，后续恢复到达也仍判失败。控制丢失时，已证实的接触保留，缺少测量覆盖时不推断全程无碰撞。
- 研究控制器在停车时也持续发命令。评分要求至少两个不同时间戳，从发出目标到评测结束，首尾及相邻命令的覆盖间隙均不超过 100 ms，与里程计的覆盖上限相同。缺证时不报告转向峰值和加加速度积分，不接受到达或有效配对，保留已观测到的接触。覆盖检查不能排除更小的丢帧。控制状态只在变化时发布，必须记录初始状态，有接管时须能查到 TRACK。原版在首条轨迹前可以不发命令，只作描述统计。
- `report.json` 从原始记录重算，核对每次配置和运行参数。失败按 60 秒计入全样本通行时间，另列成功用时和失败原因。分位数取排序后的第 ⌈pn⌉ 项。以种子为单位有放回重采样 2000 次，给出逐对差值及 95% 区间。配对缺组、预算不同或证据不全时标记无效。功能通过、统计假设获支持和记录完整是不同判定。
- 结果限于本仿真、车辆模型和观测误差条件。对抗组与负结果均需保留。小样本尾部分位差异无法证明普遍优势，仿真也无法证明实车安全。

### 观测到控制接管的时延

`score.json` 中的 `latency_ms` 从提交前复核所用的观测时刻 `observation_stamp` 算到记录器收到控制器接管回执 `active` 的时刻。控制器在首次发出该轨迹的跟踪指令时发布回执。该指标包含回执传输时间，无法据此测量底盘的机械响应。

在已有时延样本中，按轨迹编号匹配唯一的提交、轨迹消息和接管回执。以下三个数组按提交顺序成组写入，单位为仿真毫秒，同一条轨迹的三段之和等于对应的 `latency_ms`。

| 字段 | 时间段 |
| --- | --- |
| `observation_to_decision_ms` | 复核观测到规划节点报告提交的时刻 `stamp` |
| `decision_to_start_ms` | 提交到样条的预定起点 `publications.start` |
| `start_to_active_ms` | 预定起点到接管回执，保留 20 ms 容差内跨进程时钟偏差引起的负值 |

求解开始时使用的点云可能早于提交时用于复核的点云。决策中同时记录了求解输入时刻 `input_stamp` 和发起时刻 `launch_stamp` 时，还会成组输出 `input_to_launch_ms`（输入到发起）、`launch_to_decision_ms`（发起到提交）和 `input_to_active_ms`（输入到接管回执）。`plan_ms` 以墙钟计时，不能直接与仿真时延相加减。

缺失、重复或无效的时间证据会使对应分组跳过该条样本，旧记录缺少新字段时对应数组为空。跨组比较先核对样本数，勿按索引假设不同组逐条对应。`report.json` 中每个场景和规划组都给出上述各段的 P50、P95 和 P99，缺少样本时为 `null`。总时延分位数应直接用完整时延样本计算，各段的 P95 不能相加。

### 排查碰撞和过期里程计

含移动圆柱的研究组发生碰撞时，`score.json` 会附带离线 `impact_diagnosis`，原碰撞、失败原因和用时规则保持不变。也可直接复查已有记录，命令读取试验目录下的 `record.json` 和 `spec.json`。

```bash
python3 -B src/tools/traj_analysis/scripts/impact_diagnosis.py outputs/dynamic_diagnosis_20261221/proof-1
```

`proven` 表示在记录的障碍物位置序列固定、从静止出发且只允许前进的自行车模型下，所有允许轨迹都会在某个实测时刻与目标重叠。`witness_s` 是这个时刻，最早接触时间看评分的 `first_contact_s`。`inconclusive` 表示未证明，不能推断可以避开。`invalid` 表示初始条件、参数或记录不符合要求。详见[推导和实例](../../../docs/dynamic-diagnosis.md)。

决策记录包含采用的里程计时间 `odom_stamp`、消息进入 ROS 订阅队列时的仿真时间 `odom_receipt_stamp`、监控采样时间 `tick_stamp` 和报告时间 `stamp`。相邻监控回调的仿真时间间隔为 `tick_gap_ms`，定时器回调排队的墙钟耗时为 `tick_queue_wall_ms`。两种时间基准应分开分析。
