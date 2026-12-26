# 从点云观测到控制接管

2026 年 12 月 27 日，使用 ROS Noetic、Gazebo 和默认的 C3/P3，在同一台 i7-14700HX 上依次运行横穿、分岔、停车等待和盲角场景。每个场景使用种子 1，传感器频率 10 Hz，MPC 控制周期 10 ms。基线为[上一轮规划优化](planning-performance.md)后的程序，当天重新运行。

## 实测结果

两轮 70 ms 方案合计 1,179 条有效接管记录。按原有 `latency_ms` 口径，**观测到控制接管的 P95 从 215 ms 降至 122 ms，下降 43.3%**。均值从 164.88 ms 降至 111.49 ms。两轮分别在试验和最终重编译后执行，四个场景都到达并完成指定行为，碰撞、规划超时和逾期采用均为零。

| 指标 | 基线 | 第一轮 | 最终复测 | 优化后合并 |
| --- | ---: | ---: | ---: | ---: |
| 已确认接管数 | 458 | 584 | 595 | 1,179 |
| 复核观测到提交 P95 | 90 ms | 47 ms | 48 ms | 48 ms |
| 提交到预定交接 P95 | 118 ms | 68 ms | 68 ms | 68 ms |
| 预定交接到控制回执 P95 | 14 ms | 14 ms | 14 ms | 14 ms |
| 复核观测到回执 P95 | 215 ms | 123 ms | 121 ms | 122 ms |
| 原始求解输入到回执 P95 | 未记录 | 123 ms | 122 ms | 122 ms |
| 四场景平均到达用时 | 19.18 s | 18.58 s | 18.62 s | 18.60 s |
| 全部场景最小净距 | 0.503 m | 0.498 m | 0.504 m | 0.498 m |

| 场景 | 基线 P95 | 第一轮 P95 | 最终复测 P95 | 到达用时，基线 → 最终复测 |
| --- | ---: | ---: | ---: | ---: |
| 横穿让行 | 219 ms | 129 ms | 143 ms | 13.185 → 14.248 s |
| 分岔绕行 | 214 ms | 126 ms | 121 ms | 14.601 → 15.243 s |
| 停车等待 | 215 ms | 117 ms | 120 ms | 29.135 → 27.614 s |
| 盲角通行 | 214 ms | 126 ms | 118 ms | 19.787 → 17.374 s |

收益集中在观测调度和预定交接。控制回执阶段的 P95 持平，控制器周期和跟踪约束均未修改。横穿和分岔的到达用时有所增加，整体平均用时的变化不能推广到每条路线。这里仅重复了同一种子的仿真，未覆盖完整试验矩阵、持续高负载和实车。

## 时延从哪里来

基线共有 458 次接管。从终检观测到提交平均 51.16 ms，从提交等到预定轨迹起点平均 105.42 ms，从轨迹起点到记录器收到控制回执平均 8.30 ms。大部分时间花在等待交接。基线通常将整个 100 ms 计算预算排在交接之前，短距离停车后的部分轮次才提前交接。

这次保留 100 ms 墙钟计算上限和 20 ms 终检预留。发起求解时，默认把交接设在 70 ms 后，用这一时刻预测车辆状态、计算轨迹并复核。在上轮耗时超过 30 ms 或错过截止时间时，下一轮改为 120 ms。发布前若不足 10 ms 时钟误差加一个 10 ms 控制周期，直接拒绝本轮轨迹。控制器仍按样条原定时刻切换，实际发出第一条跟踪指令才确认接管。

新观测、周期监测和预定交接到期都会触发执行复核。当前轨迹有足够剩余时间时，规划器优先等新帧，避免用旧点云重复求解而推迟下一帧。新帧迟到或轨迹临近结束时允许补算。感知端生成膨胀地图时只复制栅格，复用输出缓冲区，保留原来的点云时间、清障规则和可见性证据。

两轮总共提交 1,186 条轨迹，提交报告时离起点至少还剩 49 ms。实测提交的轨迹均使用 70 ms 提前量。慢求解回退、余量不足拒绝、临近结束补算等边界由[执行时序单测](../src/planning/plan_manage/test/test_execution.cpp)覆盖。策略参数见[规划器说明](../src/planning/plan_manage/README.md#交接时刻与观测时延)。

## 比较方法

按唯一轨迹编号关联提交事件、样条消息和控制回执。所有时延使用仿真时间，终点为记录器收到首次跟踪指令的回执，包含回执传输时间。它不能反映实车机械响应。新版本额外记录规划开始时的原始输入帧，以区分求解使用的点云和提交前复核使用的点云。每轮汇总全部有效轨迹，P95 取升序第 `ceil(0.95 × 样本数)` 项。各段的分位数分别计算，不作加和。

## 未采用的 50 ms 方案

另一次实验在上轮耗时不超过 10 ms 时，把下一轮交接提前到 50 ms。588 次接管的 P95 为 101 ms，四个场景中仅三个通过。停车等待场景在起步后 22.84 s、速度约 0.046 m/s 时，停车检查触及未知区域，产生 `UNVERIFIED_STOP unknown`。该次运行没有发生碰撞，按原评分规则仍计为失败。最终代码移除了这个分支，保留了全部停车检查。

## 复现

在具备本机 ROS 端口和 Gazebo 激光雷达渲染环境的终端中，从仓库根目录运行。输出目录应为空。每次复测使用独立目录。

```bash
./run_dynamic.sh --build-only
source .catkin_ws/devel/setup.bash
out=$(mktemp -d)
python3 -B src/tools/traj_analysis/scripts/run_trials.py --execute --suite four --out "$out"
python3 -B - "$out" <<'PY'
import json, math, statistics, sys
from pathlib import Path
rows = [json.loads(p.read_text()) for p in Path(sys.argv[1]).glob('*/score.json')]
assert len(rows) == 4
for key in ('latency_ms', 'observation_to_decision_ms', 'decision_to_start_ms',
            'start_to_active_ms', 'input_to_launch_ms', 'launch_to_decision_ms',
            'input_to_active_ms'):
    values = sorted(t for row in rows for t in row.get(key, []))
    if values:
        print(key, len(values), 'mean', statistics.mean(values),
              'p95', values[math.ceil(.95 * len(values)) - 1])
PY
```

另可依次运行 `rostest traj_analysis default_navigation.test` 和 `rostest traj_analysis closed_loop.test`，检查默认导航、四个动态场景和真值隔离回放。字段定义与缺失数据处理见[评测工具说明](../src/tools/traj_analysis/README.md#观测到控制接管的时延)。
