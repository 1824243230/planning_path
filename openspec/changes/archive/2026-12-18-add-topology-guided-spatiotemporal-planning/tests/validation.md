# 仿真验收记录

## 开发批次与首轮验收

下表保留各次运行的原计分。首轮验收因观测失效处理有误而撤销，修正版独立登记。

原始记录位于本机 `/tmp/tgh_apply_ws/<批次>/<场景>-01-C3_P3/`。使用各目录的 `record.json` 与 `score.json`。临时目录可能随系统清理，本表保留关键结果。批次只标识实测过程，单独诊断时编译或编辑可能仍在进行，不能据此冻结实现版本。

| 批次 | 场景 | 到达或截止 (s) | 车体最小净距 (m) | 碰撞 | 行为符合 | 结果 | 未验证停车次数 |
|---|---|---:|---:|---|---|---|---:|
| four1 | blind | 60.000 | 2.157 | 否 | 否 | TIMEOUT | 0 |
| four1 | cross | 14.538 | 0.942 | 否 | 是 | 到达 | 0 |
| four1 | fork | 60.000 | 2.079 | 否 | 否 | TIMEOUT | 0 |
| four1 | hold | 60.000 | 1.986 | 否 | 否 | TIMEOUT | 0 |
| blind8 | blind | 60.000 | 1.050 | 否 | 否 | UNVERIFIED_STOP | 500 |
| fork10 | fork | 60.000 | 0.800 | 否 | 否 | UNVERIFIED_STOP | 5 |
| hold10 | hold | 60.000 | 0.508 | 否 | 否 | UNVERIFIED_STOP | 3 |
| blind10 | blind | 60.000 | 0.229 | 否 | 是 | UNVERIFIED_STOP | 5 |
| fork11 | fork | 60.000 | 0.755 | 否 | 否 | UNVERIFIED_STOP | 5 |
| hold11 | hold | 60.000 | 0.447 | 否 | 否 | TIMEOUT | 0 |
| blind11 | blind | 60.000 | 0.620 | 否 | 否 | TIMEOUT | 0 |
| blind12 | blind | 23.733 | 0.332 | 否 | 是 | 到达 | 0 |
| fork12 | fork | 60.000 | 0.264 | 否 | 否 | UNVERIFIED_STOP | 277 |
| hold12 | hold | 60.000 | 0.506 | 否 | 是 | UNVERIFIED_STOP | 1 |
| cross13 | cross | 23.009 | 0.942 | 否 | 是 | 到达 | 0 |
| fork13 | fork | 60.000 | 0.357 | 否 | 否 | UNVERIFIED_STOP | 532 |
| hold13 | hold | 60.000 | 0.505 | 否 | 是 | TIMEOUT | 0 |
| blind14 | blind | 60.000 | 1.066 | 否 | 否 | UNVERIFIED_STOP | 541 |
| fork14 | fork | 60.000 | 0.237 | 否 | 否 | TIMEOUT | 0 |
| hold14 | hold | 60.000 | 0.507 | 否 | 是 | UNVERIFIED_STOP | 3 |
| blind15 | blind | 60.000 | 1.288 | 否 | 否 | TIMEOUT | 0 |
| fork15 | fork | 60.000 | 0.217 | 否 | 否 | UNVERIFIED_STOP | 3 |
| hold15 | hold | 60.000 | 1.200 | 否 | 否 | UNVERIFIED_STOP | 453 |
| blind16 | blind | 60.000 | 0.593 | 否 | 否 | UNVERIFIED_STOP | 2 |
| fork16 | fork | 60.000 | 0.452 | 否 | 否 | UNVERIFIED_STOP | 112 |
| hold16 | hold | 60.000 | 0.512 | 否 | 是 | UNVERIFIED_STOP | 11 |
| four2 | blind | 60.000 | 0.891 | 否 | 否 | TIMEOUT | 0 |
| four2 | cross | 19.712 | 0.942 | 否 | 是 | 到达 | 0 |
| four2 | fork | 60.000 | 0.358 | 否 | 是 | UNVERIFIED_STOP | 9 |
| four2 | hold | 60.000 | 0.508 | 否 | 是 | UNVERIFIED_STOP | 5 |
| fork18 | fork | 60.000 | 0.222 | 否 | 否 | UNVERIFIED_STOP | 1 |
| hold18 | hold | 60.000 | 2.671 | 否 | 否 | UNVERIFIED_STOP | 600 |
| four3 | blind | 60.000 | 0.467 | 否 | 否 | TIMEOUT | 0 |
| four3 | cross | 20.385 | 0.942 | 否 | 是 | 到达 | 0 |
| four3 | fork | 60.000 | 0.231 | 否 | 否 | UNVERIFIED_STOP | 2 |
| four3 | hold | 60.000 | 0.512 | 否 | 是 | TIMEOUT | 0 |
| blind20 | blind | 60.000 | 0.505 | 否 | 否 | TIMEOUT | 0 |
| fork20 | fork | 60.000 | 0.250 | 否 | 否 | UNVERIFIED_STOP | 1 |
| four4 | blind | 60.000 | 0.255 | 否 | 否 | UNVERIFIED_STOP | 112 |
| four4 | cross | 13.390 | 0.942 | 否 | 是 | 到达 | 0 |
| four4 | fork | 60.000 | 0.256 | 否 | 否 | TIMEOUT | 0 |
| four4 | hold | 55.282 | 0.512 | 否 | 是 | 到达 | 0 |
| fork22 | fork | 60.000 | 0.431 | 否 | 否 | UNVERIFIED_STOP | 1 |
| blind22 | blind | 23.061 | 0.505 | 否 | 是 | 到达 | 0 |
| fork23 | fork | 16.505 | 0.611 | 否 | 是 | 到达 | 0 |
| hold23 | hold | 60.000 | 0.512 | 否 | 是 | TIMEOUT | 0 |
| hold24 | hold | 57.966 | 0.512 | 否 | 是 | 到达 | 0 |
| four5 | blind | 20.729 | 0.516 | 否 | 是 | 到达 | 0 |
| four5 | cross | 13.394 | 0.942 | 否 | 是 | 到达 | 0 |
| four5 | fork | 14.730 | 0.742 | 否 | 是 | 到达 | 0 |
| four5 | hold | 51.309 | 0.512 | 否 | 是 | 到达 | 0 |
| four6 | blind | 20.350 | 0.537 | 否 | 是 | 到达 | 0 |
| four6 | cross | 13.505 | 0.942 | 否 | 是 | 到达 | 0 |
| four6 | fork | 14.879 | 0.746 | 否 | 是 | 到达 | 0 |
| four6 | hold | 60.000 | 2.671 | 否 | 否 | UNVERIFIED_STOP | 602 |
| four7 | blind | 60.000 | 0.433 | 否 | 是 | UNVERIFIED_STOP | 1 |
| four7 | cross | 13.469 | 0.942 | 否 | 是 | 到达 | 0 |
| four7 | fork | 15.509 | 0.704 | 否 | 是 | 到达 | 0 |
| four7 | hold | 41.816 | 0.512 | 否 | 是 | 到达 | 0 |
| four8 | blind | 30.001 | 0.448 | 否 | 是 | 到达 | 0 |
| four8 | cross | 13.440 | 0.942 | 否 | 是 | 到达 | 0 |
| four8 | fork | 17.315 | 0.466 | 否 | 是 | 到达 | 0 |
| four8 | hold | 60.000 | 0.512 | 否 | 是 | UNVERIFIED_STOP | 0 |
| four9 | blind | 29.454 | 0.435 | 否 | 是 | 到达 | 0 |
| four9 | cross | 13.491 | 0.942 | 否 | 是 | 到达 | 0 |
| four9 | fork | 14.088 | 0.760 | 否 | 是 | 到达 | 0 |
| four9 | hold | 40.922 | 0.505 | 否 | 是 | 到达 | 0 |
| four10 | blind | 19.780 | 0.542 | 否 | 是 | 到达 | 0 |
| four10 | cross | 60.000 | 2.671 | 否 | 否 | UNVERIFIED_STOP | 595 |
| four10 | fork | 16.131 | 0.572 | 否 | 是 | 到达 | 0 |
| four10 | hold | 60.000 | 0.512 | 否 | 是 | TIMEOUT | 0 |
| four11 | blind | 16.407 | 0.679 | 否 | 是 | 到达 | 0 |
| four11 | cross | 14.395 | 0.942 | 否 | 是 | 到达 | 0 |
| four11 | fork | 15.955 | 0.666 | 否 | 是 | 到达 | 0 |
| four11 | hold | 40.944 | 0.512 | 否 | 是 | 到达 | 0 |

未验证停车次数按原始决策日志逐条统计，包含相邻周期的重复报告。它不表示碰撞次数。

每个历史批次单独报告，调试样本不参与正式配对。four5 和 four9 通过当时的四场景验收，后续控制与夹具修复后重新冻结。four6 的起步前回波数量骤降，four7 在盲角遇到一次停车验证失败，four8 收到时间超前的里程计，four10 出现车体倾斜和微小负速度导致无法重新起步。独立记录显示 four10 的横穿试验在导航目标发出前已发生倾斜，轮组与车体分离。现已按统一初姿生成整车，所有失败保留。

首轮同批验收使用 four11。四组的真值和里程计覆盖计分窗口，实测净距均为正，行为符合预期，超时和迟到接管均为零。各场景单轮规划耗时最大值为 51.37 ms。控制器对 0.1 s 和 0.2 s 短暂停车段的独立 OSQP 回归中，终点误差分别约 0.52 mm 和 0.61 mm，受控制和预测离散周期影响。测量仅适用于仿真条件。

## 首次冻结版本（已撤销验收）

- 相同的源码摘要为 `c15b72ae9db709a38fe9a85ce30e2e8c57636ec59581b493a0e170e52395a68f`。基线提交为 `c1b525695b26727523ed0b2b6bc82d0cad28a245`，工作树包含本次未提交实现。验收清单见 [首批清单](initial/four-manifest.json)，独立报告见 [首批报告](initial/four-scenes.json)。
- 首轮运行目录为 `openspec/.td-state/experiments/topology-st-20261213`。其中 `four11` 保存功能验收的全量记录和横穿输入包，`replay31` 保存开启、关闭和反转真值时的独立回放，`matrix` 用于正式矩阵。该目录由本机保留，不作为源码提交。
- 以原版 TGH、仅预测、A、各 C/P 组合及两个消融组登记 11 组，12 个场景，20 个种子。最多 4 个隔离会话同时运行，每个会话数值库线程数为 1。场景上限 60 s，独立录制的墙钟上限 240 s。
- 回放核对真实订阅图、点云摘要及每次决策的快照、动作、分支、轨迹估计。三组各 144 次，差异为零。开启和反转真值各收到 865 条目标记录，断开时为零。早期 four10 的异常录制在回放中超时，不能用作通过证据。
- [收尾审查](../reviews/20261213-070026-closing.md) 发现原评分遗漏过期状态。four11 横穿在目标发出后 9.052 秒发生 `FAULT stale-odometry`，当时车速约 0.617 m/s。按修正判据为 `UNVERIFIED_STOP`，通过数降至 3/4。原 `closed-loop` 独立复验仍为 4/4，不能替代修正版验收。旧数据、清单和 SHA-256 原样保留。

## 修正后的功能重验

源码摘要为 `db8011ae7684bb8bd8d65a81c8609eeddfed74c6ba7d0898496300ae55869626`。保留所有重验批次。按新判据，任一计分窗内停车未获验证即使最终到达也判失败，通行时间记为 60 秒。

| 批次 | 场景 | 计分用时 (s) | 车体最小净距 (m) | 碰撞 | 行为符合 | 结果 |
|---|---|---:|---:|---|---|---|
| four12 | cross | 13.482 | 0.942 | 否 | 是 | 到达 |
| four12 | fork | 15.096 | 0.748 | 否 | 是 | 到达 |
| four12 | hold | 60.000 | 0.455 | 否 | 是 | UNVERIFIED_STOP |
| four12 | blind | 23.314 | 0.505 | 否 | 是 | 到达 |
| four13 | cross | 13.514 | 0.942 | 否 | 是 | 到达 |
| four13 | fork | 18.064 | 0.530 | 否 | 是 | 到达 |
| four13 | hold | 42.200 | 0.512 | 否 | 是 | 到达 |
| four13 | blind | 21.363 | 0.506 | 否 | 是 | 到达 |


four12 单通道在仿真绝对时刻 34.701 秒和 41.377 秒因未知区域无法覆盖停车，故障后到达仍按失败计。four13 重复同一四场景、同一版本及同一参数，均为独立实际闭环。该批同时通过到达、无碰撞、行为和时限条件。最高单轮规划用时为 37.36 ms。两批均留存，不能把单批通过解释为每次必然成功。修正版登记见 [清单](four-manifest.json) 和 [整车报告](four-scenes.json)。

同批交叉检查 replay32 中开启、断开、反转真值各有 136 个决策，点云、快照、轨迹估计、分支及动作一致，真值记录分别为 1,164、0、1,164 条。实际订阅图与真值隔离均通过。修正版批次位于 `openspec/.td-state/experiments/topology-st-20261213-r2/`。
