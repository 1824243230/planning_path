# 变更验证

范围为外层 TGH-Planner 的 ROS 1 仿真研究分支。原版 TGH 仍为默认分支，实车入口不启用研究模式。内层 `sando` 仅供设计参考。运行证据保存在本机 `openspec/.td-state/experiments/topology-st-20261213-r2/`，下文用批次名引用。编译工作区为 `/tmp/tgh_apply_ws`。

已根据 [首次审查](../reviews/20261213-070026-closing.md) 修正失效判定、证据核对和观察前缀的编号继承。[配对报告](matrix-report.md) 记录正式批次的结果、原始缺证与反例。下列独立回归没有加入正式样本。

## 6.1 构建、回归与验收账本

- [x] 运行以下命令，构建和测试退出码均为 0。正式实验版七包复测汇总为 393 项，XML 计 233 个 testcase，见 `final-results.log`。回放短帧回归后为 394 项，见 `post-fix-results.log`。加入控制命令缺口回归后为 `Summary: 395 tests, 0 errors, 0 failures, 0 skipped`，见 `control-evidence-results.log`。递归读取 XML 实得 235 个 testcase 节点，含 rostest 外层条目，不能将汇总数字当作独立用例数。
- [x] 严格校验返回 `Change 'add-topology-guided-spatiotemporal-planning' is valid`，Git 已跟踪变更无空白错误。另对改动与新增的 Python 文件进行 AST 解析，对新增代码、配置和说明检查行尾空白，对报告中的相对链接检查文件存在性。
- [x] [验收账本](../proposal.md) 与 6 项能力下的 46 个场景一一对应。逐个核对 [用例](acceptance.yaml) 的场景名、目标文件、具名测试和场景结果。39 项已勾选任务与场景双向关系均为 114 对，无遗漏。账本的绿色表示验收行为有证据，不代表实验中每条轨迹都成功。

在外层仓库根目录用 Bash 运行。首次新建工作区时执行链接和初始构建。测试和重新导出时加载同一环境。

```bash
source /opt/ros/noetic/setup.bash
ws=/tmp/tgh_apply_ws
c=openspec/changes/archive/2026-12-18-add-topology-guided-spatiotemporal-planning
r="$PWD/openspec/.td-state/experiments/topology-st-20261213-r2"
mkdir -p "$ws/src" "$ws/ros"
for dir in TGH_Planner/* car_simulator/* dynamicvoronoi Utils/{traj_analysis,waypoint_generator} \
  gazebo_sim/{gazebo_simulator,jackal/{jackal_description,jackal_control,jackal_gazebo,jackal_msgs}} cmu_palnner/*
do
  if test -f "$dir/package.xml" && ! test -e "$ws/src/${dir##*/}"; then
    ln -s "$PWD/$dir" "$ws/src/"
  fi
done
catkin_make -C "$ws" -j4 -DEigen3_DIR=/usr/lib/cmake/eigen3 \
  -DPCL_DIR=/usr/lib/x86_64-linux-gnu/cmake/pcl -DOpenCV_DIR=/usr/lib/x86_64-linux-gnu/cmake/opencv4 \
  fast_planner_node traj_server car_mpc_nodelet car_simulator_nodelet waypoint_generator slam_sim_output_node
source "$ws/devel/setup.bash"
export ROS_PACKAGE_PATH="$PWD/gazebo_sim:$PWD/cmu_palnner:$ROS_PACKAGE_PATH:$PWD"
export ROS_HOME="$ws/ros" ROS_IP=127.0.0.1 ROS_HOSTNAME=localhost ROS_MASTER_URI=http://127.0.0.1:19157
export GAZEBO_MODEL_DATABASE_URI="" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 PATH="$HOME/.local/bin:$PATH"
catkin_make -C "$ws" -j3 fast_planner_node run_tests_dynavoro run_tests_plan_env \
  run_tests_path_searching run_tests_bspline_opt run_tests_plan_manage \
  run_tests_car_mpc run_tests_traj_analysis
catkin_test_results --verbose "$ws/build/test_results"
git diff --check
OPENSPEC_TELEMETRY=0 openspec validate add-topology-guided-spatiotemporal-planning --strict
```

补充测试均在变更目录内，不会被规划和控制节点导入。跟踪契约与本机 plan_env 使用相同的 Eigen 头文件和对齐约定，三项均通过，XML 见 `tracking-contract.xml`。导出、配对、观测误差和结果一致性另有 13 项测试通过。

```bash
(cd "$c/tests" && python3 -B -m unittest discover -v)
g++ -std=c++17 -O2 -DNDEBUG -fPIC \
 -ITGH_Planner/plan_env/include -I/usr/include/eigen3 \
 -I/usr/src/googletest/googletest/include \
 "$c/tests/tracking_contract.cpp" -L"$ws/devel/lib" -lplan_env \
 -L"$ws/build/gtest/lib" -Wl,-rpath,"$ws/build/gtest/lib" \
 -lgtest_main -lgtest -pthread -o "$ws/tracking_contract" && \
 "$ws/tracking_contract" --gtest_output=xml:"$r/tracking-contract.xml"
```

## 6.1 验证面和 6.2 跨包结果

默认的七包命令没有自动启动整车测试。另用 `rostest traj_analysis closed_loop.test` 在独立目录逐次保留原始结果，见下文。各边界按影响评估分别核验。

| 边界与失败风险 | 证据与判定 |
|---|---|
| 参数、原分支与车辆一致性 | `test_modes.py`、`test_build.py` 和 `test_legacy.cpp` 核对原入口、局部模式、参数和原搜索行为。矩阵中原版另行实际运行，异常见正式报告。 |
| 点云、TF、目标跟踪与占据 | `test_research_map` 通过 ROS 回调验证扫描时刻、空场、乱序、断流及高度相关遮挡。研究分支从三维点云投影到二维三态图。补充 `tracking_contract.cpp` 将真实 Tracker 结果传给 RayLayers 与 Occupancy，核对遮挡扩张、越界拒绝、重现编号、未确认和短暂停车的占据。 |
| 地图、EGVG 与候选规划 | `NoSideEffectsOrStalePaths` 核对试算缓存和副作用，`branch_choice_changes_with_blockage_duration` 核对阻塞持续时间改变选路。横穿和岔路用车体实际通过位置复核，不能由规划动作标签单独判定。 |
| 走廊、搜索与 B 样条 | `test_bounds`、`test_sweep` 和 `test_timed_search` 检查时域、段内横穿与车辆状态。支撑、重定时、非线性求解错误及运动学测试覆盖共享控制点、改时后冲突和不合法解。提交时另核对新快照、目标代次与耗时。 |
| 调度、控制与仿真车辆 | `test_mode_guard_replay` 在发布模式中调用 `hold_resume`，阻塞后实测撤销、停车与单目标恢复。只读模式没有控制发布。`budget_fault`、`no_early_start`、`brake_on_failure`、`stationary_hold` 与真实控制退出故障测试共同覆盖超时拒绝、切换、刹停、恢复和独立失败记录。 |
| 轨迹展示与记录 | `test_display_handover` 订阅实际 ROS Marker 并比对位姿文件，检查待生效、替换、撤销和非有限点。变更只涉及发布时序和数据，未修改 RViz 布局。未验证 RViz 客户端像素渲染。 |
| 评测隔离与整车 | `four13` 原始记录重算和 `replay32` 三次输入隔离通过。另列独立整车测试各批次及首次失败。矩阵按失败分母、证据缺失及超时规则输出结果，详见 [对比报告](matrix-report.md)。 |

## 重建和复现

- 原工作区已失。默认配置指向不存在的本地 Eigen 目录，随后 PCL 1.10 的头文件与缓存的 1.12 库混用。核查未解析符号的指针类型和 CMake 缓存后，用上述系统路径重新配置，清除旧 PCL 查找项。动态链接检查为 PCL 1.10 和 OpenCV 4.2。重建日志见 `resume-build.log`。未证明两次构建的二进制完全相同。
- 正式续跑前，独立预检 `preflight-resume` 的 xacro 找不到 `realsense_ros_gazebo`，以 `LAUNCH_EXIT` 结束。补全本仓库 Gazebo 的包搜索路径后，xacro 展开成功，`preflight2` 横穿耗时 13.682 秒到达。两次均未计入正式样本。
- 首次七包并行构建测试中，`test_mode_guard_replay` 在阻塞期观察到 7 次 BRAKE、1 次 HOLD 和 3 次 `FAULT / UNVERIFIED_STOP stale-scene`，未通过预期。日志见 `parallel-results.log`、`parallel-build-tests.log`。测试通过独立话题异步投递时钟、里程计、TF 与点云。缺少逐帧 TF 和拒收证据，未确定场景过期的具体原因。保持原断言、时限和代码，单独运行 `rostest plan_manage research.test emit:=true` 连续三次均通过，见 `replay-emit-{1,2,3}.log`。七包复测也通过。
- 以 `four13` 的原横穿录包对比历史 `replay32` 与重建后的 `replay33`。每批都通过三种真值隔离检查，各 136 次决策，真值记录为 1,164、0、1,164 条。跨构建点云摘要、快照、动作、分支与目标编号相同，跟踪数值最大差约 8.9 × 10⁻¹⁶。新 C0/P2 与旧回放基准精确比较首次失败，5 个决策时刻及 3 个观测时刻的浮点表示有差异，最大差约 1.78 × 10⁻¹⁵ 秒，换算为 ROS 纳秒后相同。保留严格比较，以同一重建环境重新生成基准与四组 P2 输出。每组 136 帧、166 条精确匹配初值，其中 117 条安全、49 条超出窗口。详细结果见 [同输入记录](same-input.json)。

### 冻结目录与后续修复的版本区分

正式矩阵及同输入诊断使用 `db8011ae7684bb8bd8d65a81c8609eeddfed74c6ba7d0898496300ae55869626`。只读回放修复及其测试使工作树源码摘要变为 `f2221c9ed6010affa20f28a430ed48f05f3bfd28cda382afd28d1b28a9133568`。补入控制证据检查和测试后的源码摘要为 `53e46f36f9262bd17e2e8ee61f888961c4bfbac6778bc9a146ca2934a6ca3351`。实时闭环不调用 `frame_times` 或 `verify_replays`。保留 [四个文件的差异](post-matrix.patch)，在副本撤回后实测还原了原始摘要，四个文件均与正式版和复现时的副本逐字节相同。原批次不续写，严格版本检查保留。

在本次基线提交 `c1b525695b26727523ed0b2b6bc82d0cad28a245` 和当前工作树上复现同输入诊断，可在加载上述环境后创建副本。下列命令只读取原始实录，并在临时目录还原冻结版脚本。

```bash
out=$(mktemp -d)
git clone -q --local --no-hardlinks --no-checkout . "$out/src"
cp -a --parents TGH_Planner car_simulator Utils/traj_analysis dynamicvoronoi gazebo_sim "$c/tests" "$out/src/"
git -C "$out/src" apply -R "$c/tests/post-matrix.patch"
ln -s "$r/matrix" "$out/matrix"
ln -s "$r/four13" "$out/four13"
python3 -B "$out/src/Utils/traj_analysis/scripts/run_trials.py" --execute \
  --replay "$r/four13/cross-01-C3_P3/inputs.bag" --out "$out/reference"
python3 -B "$out/src/$c/tests/same_input.py" --runs "$out" --four four13 --replay reference --out "$out/p2"
cmp "$out/p2/summary.json" "$c/tests/same-input.json"
```

复现命令实跑通过，`cmp` 返回 0，两个文件的 SHA-256 均为 `1b83abafea2f650ef7afad05fa56c5aa229887928c466197e17571dd9add3ee1`，见 `frozen-reproduction.log`。控制证据修复前另将原始数据重新导出到空目录，`outcomes.csv`、`groups.csv`、`pairs.csv` 与 `tracking-errors.csv` 逐字节吻合。

### 独立整车复测与原失败录包

首次 `closed-loop` 横穿、岔路与盲角通过。单通道在仿真时刻 36.954 秒报告 `FAULT / UNVERIFIED_STOP unknown`，按 60 秒计失败，最小净距 0.512 m。同期只读横穿回放首两帧间隔 29 ms，回放器在发目标后回退时钟，导致规划器清除目标，`test_truth_isolation` 报错。原代码独立重跑 `closed-loop-2` 四项均通过，横穿、岔路、单通道与盲角分别用时 13.552、15.416、46.058、20.641 秒，三路回放各 136 次决策。第二批录包没有触发回退。

修复后用第一批的原始录包进行 `replay-short`。原真值、断开、反转三路各 137 条决策，其中 136 次实际规划，0 次过期，真值条数分别为 790、0、790。三路点云摘要、快照、跟踪状态、动作与分支一致，`truth_isolation=true`。回放修复未改变原单通道失败的判定。复测命令每次指定新目录。

```bash
out=$(mktemp -d)
python3 -B Utils/traj_analysis/scripts/run_trials.py --execute \
  --replay "$r"/closed-loop/tgh-four-*/cross-01-C3_P3/inputs.bag --out "$out/replay"
ROS_TEST_RESULTS_DIR="$out/closed-loop" rostest --results-base-dir="$out/closed-loop" \
  traj_analysis closed_loop.test
```

回放修复版独立批次 `closed-loop-3/tgh-four-lo5hivg9` 记录如下。四组均有控制接管时延记录，实测无碰撞、无超时和迟到接管，行为判定通过。该批横穿录包三路各 137 次决策，136 次实际规划，真值记录分别为 1,050、0、1,050 条，选择逐项相同。

| 场景 | 到达用时（秒） | 车体最小净距（米） | 接管时延样本数 |
|---|---:|---:|---:|
| 横穿 | 13.685 | 0.942 | 76 |
| 岔路 | 14.901 | 0.705 | 92 |
| 单通道 | 46.614 | 0.512 | 215 |
| 盲角 | 19.628 | 0.540 | 123 |

- [x] 6.2　`closed-loop-3.log` 的 `test_closed_loop_four` 和 `test_truth_isolation` 均通过，`TESTS: 2, ERRORS: 0, FAILURES: 0`，XML 位于 `closed-loop-3/traj_analysis/`。逻辑和数据面以具名断言及逐行复算核验，交互面以实际 ROS 消息、进程故障、点云到整车闭环及真值切换核验，展示面以 Marker 和位姿文件核验。各分系统证据见上表。

### 控制证据修复后复验

[第二次收尾审查](../reviews/20261218-233829-closing.md) 用真实记录重现了末三条命令掩盖截断的问题。加入 `test_truncated_commands_cannot_be_paired` 等回归，原先错误接受的记录被拒绝。研究组的命令从第一条到最后一条都纳入覆盖检查，含目标发出至第一条、最后一条至计分终点的间隙。对无控制输出的原版等待阶段不沿用研究模式的周期假设。

- 独立重算岔路 40 次和 17 次缺证记录，计分与原报告一致。将 `fork-01-C3_P3` 的 1,535 条命令在内存截到最后三条，会从 15.340 秒到达变为 60 秒失败，转向峰值和加加速度平方积分留空，原 20 对变为无效对照。删除中段或尾段各 100 条得到同样的拒绝结果。
- 复核全部 2,400 条研究记录的命令覆盖。2,384 条完整记录中，从相对时长还原窗口终点时按 1 ns 容差保留边界样本，首尾最大间隙均为 10 ms，全程最大间隙 34 ms。9 次实际缺口都在此前的失败样本中。2 次已证实碰撞及 7 次连续实测片段确认的接触仍保留。重导后的全部逐次旧字段与配对表均不变，新增命令覆盖和指标分母列。9 组均值少计一份缺证记录，7 个不可避让组的这两项均值仍为零，只有迎面的预测和 A 两组共 4 项均值数值变化。
- [x] 6.1 及 6.2 重新执行上述构建和跨包命令，七包汇总 395 项、另 3 个跟踪契约与 13 项离线测试均通过。独立整车复测 `closed-loop-4.log` 为 `TESTS: 2, ERRORS: 0, FAILURES: 0`，XML 为 `closed-loop-4/traj_analysis/`。四场景均在 60 秒内无碰撞到达，行为符合，超时与迟到接管均为零。三路真值回放各 135 次决策，134 次实际规划，真值记录分别为 1,131、0、1,131 条，规划选择完全一致。

| 最终整车复测 | 到达用时（秒） | 车体最小净距（米） | 接管时延样本数 |
|---|---:|---:|---:|
| 横穿 | 13.401 | 0.942 | 78 |
| 岔路 | 14.775 | 0.686 | 92 |
| 单通道 | 39.251 | 0.512 | 172 |
| 盲角 | 24.936 | 0.481 | 146 |

### 只读全量复算

对正式目录中的每份原始记录调用当前评分器。为避免覆盖冻结报告，在空目录中链接清单和会话子目录。只写新目录的 `report.json`。因有已登记的缺证记录，汇总函数返回不完整，命令行退出码为 1。必须检查生成的报告及具体差异。

```bash
out=$(mktemp -d)
ln -s "$r/matrix/manifest.json" "$out/"
python3 -B - "$r/matrix" "$out" <<'PY'
import json, sys
from pathlib import Path
src, dst = map(Path, sys.argv[1:])
for run in json.loads((src / 'manifest.json').read_text())['runs']:
    (dst / run['id']).symlink_to(src / run['id'], target_is_directory=True)
PY
python3 -B Utils/traj_analysis/scripts/summarize_trials.py "$out" > "$out/summary.log" || test "$?" = 1
python3 -B "$c/tests/export_matrix.py" "$out" "$out/tables"
for file in outcomes.csv groups.csv pairs.csv
do
  cmp "$out/tables/$file" "$c/tests/$file" || exit 1
done
```

本机复算目录为 `rescore/`，报告 SHA-256 为 `6a622aba8c33a80723f14516049782f5e90132357c87d00caa3b678113482bfe`。将新旧报告按 JSON 结构逐项比较，2,640 条结果与 108 项对照完全一致。仅有上文 4 个均值改变，与按原始命令独立计算的导出值完全相同，见 `compare-control.log`。从复算目录再次导出的逐次、分组和配对三张 CSV 与交付文件逐字节一致。

## 6.5 完成核对

- [x] 6.1　构建和七包回归 395 项汇总零失败，独立跟踪 3 项、交付文件及统计测试 13 项均通过。OpenSpec 严格验证通过，`git diff --check` 无输出。命令与实际计数口径见首节。
- [x] 6.1　逻辑、实录数据、ROS 交接和整车交互均有对应证据。展示的发布时序及位姿文件已验证。未验证 RViz 客户端像素渲染，此次未修改界面布局。
- [x] 6.2　七项跨包边界与整车证据见分系统表及 `closed-loop-4`。保留之前的失败，未用复测替换正式记录。
- [x] 6.3　[最终独立审查](../reviews/20261218-234842-closing.md) 覆盖 scope-large 及 high 风险，critical 0 项、warning 0 项。复核两次阻塞报告的触发样本，最新报告给出变更裁定及理由。
- [x] 6.3　核实报告 `### Verdict` 下机器可读行为 `APPROVED`、`reviewed-by: subagent`，与独立审查原文一致。
- [x] 6.4　tier-medium 关键链 10.2 审计记录为 `openspec/.td-state/audits/20261218-232930-current-change.md`，严重流程偏差 0 项。研究风险及证据边界见配对报告。
- [x] 6.5　规范、具名用例与账本均为 46 项，对照实现和可证伪断言复核，全部绿色。双向关联 114 对，OpenSpec apply 状态为 `all_done`，完成 39 项、剩余 0 项。
