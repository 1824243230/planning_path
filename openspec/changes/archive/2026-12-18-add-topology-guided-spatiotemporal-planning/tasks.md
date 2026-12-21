# Tasks

按设计第 8 节验收。以下为实施工作包，估时是排期假设，含测试与联调，实际运行时间单列。每项先把 [验收用例](tests/acceptance.yaml) 中对应行为转成包内具名失败测试，再实现并复测。跨任务场景先验证本步可观察的子结果，所有断言通过后才能将覆盖账本更新为绿色。不要让业务包在归档后依赖变更目录。

**执行约定**　文件路径以外层仓库为根，未有文件由该任务新建。包内 C++ 测试用 `catkin_add_gtest`，节点测试用 `rostest`，Python 统计测试用 `python3 -m unittest discover`。每项随包注册测试和必要依赖。在独立 catkin 工作区执行 `catkin_make run_tests_<包名>` 和 `catkin_test_results --verbose build/test_results`，检查退出状态、同名用例数和具体断言，未发现用例视为失败。仿真组另检查保存的独立评测输出。

**关键链与缓冲**

- TGH_Planner 主链按组内编号串行，`1.1–1.3 → 2.1–2.5 → 3.1–3.3 → 4.1–4.4 → 5.1–5.4 → 6.1–6.6` 共 79 h，按 35% 预留 27.65 h。第 5 组完成时可回放单路 C1，第 6 组完成时可离线比较 C3 和 P3。
- 控制支流 `7.1–7.5` 共 15 h，独立子系统按 20% 预留 3 h。实验支流 `9.1–9.5` 共 16 h，独立子系统按 35% 预留 5.6 h。两者从 1.3 后可独立开展。按跨系统最高档 35%，分别在 8.1、10.1 汇合前留 feeding buffer 5.25 h、5.6 h。
- 跨系统关键链在主链后接 `8.1 → 8.2 → 10.1 → 10.2`，共 97 h。project buffer 为 97 × 35% = 33.95 h，集中留在末端，含主链缓冲，不重复相加。假定支流有独立资源且控制测试与整车测试错开，若只有一个执行者则按实际资源重排。第 10 组的实验批次另计机器占用时间。
- 控制交接和配置文件由 1.3 确定单一来源。支流只输出标定结果，不并发改同一份参数。8.1 统一装配。

Ruling: 先做确定性回放，再做仿真闭环。回放便于定位选路与调时的影响，若覆盖不足则补闭环样本并重跑相关组。

## 1. 基线、构建与研究入口

- [x] 1.1 核对装配引用，补齐消息生成顺序与测试注册，验证独立工作区可干净构建
  - 实测　Noetic 独立工作区 `/tmp/tgh_apply_ws` 中 `fast_planner_node traj_server car_mpc_nodelet car_simulator_nodelet waypoint_generator` 构建成功，`test_build.py` 2/2，新增目标消息依赖。修复 `poly_traj` 混用 Eigen 对齐约定导致的崩溃及 `plan_env` 混用 PCL 头文件的链接失败。
  - 文件：`TGH_Planner/plan_manage/CMakeLists.txt`、`TGH_Planner/plan_manage/package.xml`、`car_simulator/car_mpc/CMakeLists.txt`、`car_simulator/car_mpc/package.xml`、`TGH_Planner/plan_manage/test/test_build.py`
  - 风险：high
  - 验证：在全新 catkin 工作区构建 fast_planner_node、traj_server 和 car_mpc_nodelet，验证消息可加载、无悬空库链接。
  - 覆盖 scenario：研究模式装配与默认值
  - 分系统影响：规划管理与原启动分支
  - 依赖：无
  - 估时：3 h

- [x] 1.2 以原版行为建立回归测试，验证两条分支的输出
  - 实测　`catkin_make run_tests_plan_manage`，`rosunit-legacy.xml` 共 11 项通过，覆盖两条分支和空引导。原版日志固定路径不可写，不影响消息和状态断言。
  - 文件：`TGH_Planner/plan_manage/test/legacy.test`、`TGH_Planner/plan_manage/test/test_legacy.cpp`、`TGH_Planner/plan_manage/CMakeLists.txt`
  - 风险：medium
  - 验证：运行原入口两种配置，逐一断言引导选择、缓存、重试、距障、通知顺序和样条时长。
  - 覆盖 scenario：前组有可评分的候选路径 / 两组均为空 / 局部搜索保留最近一次非空引导 / 关闭 B 样条局部规划 / 启用二维 B 样条并重新规划 / 候选运动或 Dubins 连接过近 / 首次搜索和重试都找不到路径 / 可替换的受阻目标 / 当前地图上的前向采样点过近 / 位置样条首次可行性检查未通过 / 生成偏航样条
  - 分系统影响：规划管理与原启动分支
  - 依赖：1.1
  - 估时：4 h

- [x] 1.3 增加独立研究入口与参数校验，验证错误组合被拒绝
  - 实测　`test_modes.py` 通过 7 项，含原版、实车、只读、参数和 13 项误配。强制关闭规划模式时断言失败，恢复后复测通过。
  - 文件：`TGH_Planner/plan_manage/launch/dynamic_research.launch`、`TGH_Planner/plan_manage/launch/kino_replan.launch`、`TGH_Planner/plan_manage/launch/kino_algorithm.xml`、`TGH_Planner/plan_manage/launch/simulator.xml`、`TGH_Planner/plan_manage/config/dynamic_research.yaml`、`TGH_Planner/plan_manage/src/fast_planner_node.cpp`、`car_simulator/car_mpc/launch/car_mpc.launch`、`TGH_Planner/plan_manage/test/test_modes.py`、`TGH_Planner/plan_manage/README.md`
  - 风险：high
  - 验证：对原版两种仿真、两种实车入口和研究入口运行 roslaunch --nodes 与 --dump-params。核对时钟、模式及最终参数，实车入口保持关闭研究功能，误配无控制输出。
  - 覆盖 scenario：关闭 B 样条局部规划 / 启用二维 B 样条并重新规划 / 研究模式装配与默认值
  - 分系统影响：规划管理与原启动分支
  - 依赖：1.2
  - 估时：3 h

## 2. 环境地图与在线感知

- [x] 2.1 定义带版本快照与时效判断，验证迟到帧和重置
  - 实测　`test_dynamic_scene.cpp` 重复、迟到、未来时间、回退、超龄和快照复读断言全部通过。
  - 文件：`TGH_Planner/plan_env/include/plan_env/dynamic_scene.h`、`TGH_Planner/plan_env/src/dynamic_scene.cpp`、`TGH_Planner/plan_env/test/test_dynamic_scene.cpp`、`TGH_Planner/plan_env/CMakeLists.txt`、`TGH_Planner/plan_env/package.xml`
  - 风险：high
  - 验证：注入重复、回退、缺变换、空场和断流，检查版本、有效期及旧状态失效。
  - 覆盖 scenario：丢帧乱序与时钟回退
  - 分系统影响：环境地图
  - 依赖：1.3
  - 估时：2 h

- [x] 2.2 在投影前完成限时变换、点簇提取与外形估计，验证世界坐标
  - 实测　`test_research_map.cpp` 真实 TF + 移动外参点云回放通过，测缺变换回调上限 20 ms。
  - 文件：`TGH_Planner/plan_env/src/sdf_map.cpp`、`TGH_Planner/plan_env/include/plan_env/sdf_map.h`、`TGH_Planner/plan_env/src/obstacle_tracker.cpp`、`TGH_Planner/plan_env/include/plan_env/obstacle_tracker.h`、`TGH_Planner/plan_env/CMakeLists.txt`、`TGH_Planner/plan_env/test/test_clusters.cpp`
  - 风险：high
  - 验证：回放移动传感器观测，核对簇中心和非空尺寸，缺变换时不阻塞下一帧。
  - 覆盖 scenario：从未编号回波建立轨迹 / 丢帧乱序与时钟回退
  - 分系统影响：环境地图
  - 依赖：2.1
  - 估时：3 h

- [x] 2.3 实现关联、运动滤波与遮挡管理，验证停走及重新关联
  - 实测　`test_tracker.cpp` 五帧测速、冲突关联、短时遮挡、停走复测、仅可见空闲后退休通过。误差参数属经验值。
  - 文件：`TGH_Planner/plan_env/src/obstacle_tracker.cpp`、`TGH_Planner/plan_env/include/plan_env/obstacle_tracker.h`、`TGH_Planner/plan_env/test/test_tracker.cpp`、`TGH_Planner/plan_manage/config/dynamic_research.yaml`
  - 风险：high
  - 验证：五帧回放核对编号、估速误差、失联年龄、误差来源和重现。冲突关联仍占据。
  - 覆盖 scenario：从未编号回波建立轨迹 / 目标短时遮挡和重现 / 未确认或静止目标仍有占据
  - 分系统影响：环境地图
  - 依赖：2.2
  - 估时：4 h

- [x] 2.4 分离两路射线及投影命中，验证残影消退和墙后未知
  - 实测　`test_ray_layers.cpp` 和 ROS `ray_layers` 三帧残影、遮挡后未知及墙体、ESDF 更新通过。
  - 文件：`TGH_Planner/plan_env/src/sdf_map.cpp`、`TGH_Planner/plan_env/include/plan_env/sdf_map.h`、`TGH_Planner/plan_env/test/test_ray_layers.cpp`、`TGH_Planner/plan_env/CMakeLists.txt`
  - 风险：high
  - 验证：比较连续帧三态、膨胀、距离及拓扑更新，核对目标后方无自由穿透。
  - 覆盖 scenario：动态回波不清空墙后或固化成墙 / 未确认或静止目标仍有占据
  - 分系统影响：环境地图
  - 依赖：2.3
  - 估时：4 h

- [x] 2.5 冻结一致的地图、目标及里程计视图，验证旧版本不被后续帧改写
  - 实测　`test_dynamic_scene.cpp` 和 `test_research_map.cpp` 快照不变、重置与重现通过。`research_node.cpp` 单回调序列冻结场景与里程计，`Job` 按值送入工作线程。
  - 文件：`TGH_Planner/plan_env/src/dynamic_scene.cpp`、`TGH_Planner/plan_env/src/sdf_map.cpp`、`TGH_Planner/plan_manage/src/planner_manager.cpp`、`TGH_Planner/plan_manage/test/test_snapshot.cpp`、`TGH_Planner/plan_manage/CMakeLists.txt`
  - 风险：high
  - 验证：更新地图后复读前一快照，版本、占据和目标不变，时钟重置使在途版本失效。
  - 覆盖 scenario：丢帧乱序与时钟回退 / 目标短时遮挡和重现 / 计算期间出现更新
  - 分系统影响：环境地图
  - 依赖：2.4
  - 估时：2 h

## 3. C1 基准与二维走廊

- [x] 3.1 实现观测时间换算和 C1 速度上界，验证预测覆盖区间
  - 实测　`test_bounds.cpp` 通过观测时间解析值、预测起止边界和越界拒绝。
  - 文件：`TGH_Planner/plan_env/include/plan_env/reachable_set.h`、`TGH_Planner/plan_env/src/reachable_set.cpp`、`TGH_Planner/plan_env/test/test_bounds.cpp`、`TGH_Planner/plan_env/CMakeLists.txt`
  - 风险：high
  - 验证：对照解析半径 1.3 m，覆盖起止端点，拒绝负时差及越过有效期的停车尾段。
  - 覆盖 scenario：延迟观测下三种边界可区分 / 有效期不足
  - 分系统影响：环境地图与分时走廊
  - 依赖：2.5
  - 估时：2 h

- [x] 3.2 建立区间扫掠查询，验证段中横穿、未知边界与车体余量
  - 实测　`test_sweep.cpp` 覆盖 (4,0) 横穿、0.9 m 窄道、未知栅格及其外扩，目标 7 正确定位。
  - 文件：`TGH_Planner/plan_env/include/plan_env/interval_occupancy.h`、`TGH_Planner/plan_env/src/interval_occupancy.cpp`、`TGH_Planner/plan_env/test/test_sweep.cpp`、`TGH_Planner/plan_env/CMakeLists.txt`
  - 风险：high
  - 验证：验证运动区间并集及未知边界膨胀，通道宽度不足时拒绝，逐项检查外形不重复计入。
  - 覆盖 scenario：两端无碰撞但中间横穿 / 点能通过而车体或未知边界不允许
  - 分系统影响：环境地图与分时走廊
  - 依赖：3.1
  - 估时：3 h

- [x] 3.3 用分离半平面构造凸区域，验证种子、间隙和拒绝原因
  - 实测　`test_sweep.cpp` 的 `separation` 检查整段种子、单位法向、静态障碍与冲突拒绝。分离逻辑与区间查询共用 `interval_occupancy.cpp`。
  - 文件：`TGH_Planner/plan_env/include/plan_env/corridor.h`、`TGH_Planner/plan_env/src/corridor.cpp`、`TGH_Planner/plan_env/test/test_corridor.cpp`、`TGH_Planner/plan_env/CMakeLists.txt`
  - 风险：high
  - 验证：在已知可行和穿越占据的种子上检查所有顶点及整块分离，记录阻塞目标。
  - 覆盖 scenario：两端无碰撞但中间横穿 / 点能通过而车体或未知边界不允许
  - 分系统影响：环境地图与分时走廊
  - 依赖：3.2
  - 估时：3 h

## 4. 单拓扑规划与带时搜索

- [x] 4.1 读取并隔离当前目标的拓扑候选，验证无副作用的单路选择
  - 实测　`test_routes.cpp` 5 项及原版 11 项通过。研究模式只取 EGVG 本次有效候选，目标更新清空历史。
  - 文件：`TGH_Planner/plan_manage/src/planner_manager.cpp`、`TGH_Planner/plan_manage/include/plan_manage/planner_manager.h`、`TGH_Planner/plan_manage/src/route_candidates.cpp`、`TGH_Planner/plan_manage/CMakeLists.txt`、`TGH_Planner/plan_manage/test/test_routes.cpp`
  - 风险：high
  - 验证：空集、穿墙直线和跨目标缓存均被拒绝，关闭研究模式时原选择结果不变。
  - 覆盖 scenario：前组有可评分的候选路径 / 两组均为空 / 局部搜索保留最近一次非空引导 / 新目标无有效候选
  - 分系统影响：路径搜索与规划管理
  - 依赖：3.3
  - 估时：2 h

- [x] 4.2 统一车辆状态和时间格，验证运动扩展及直连的区间检查
  - 实测　`test_timed_search.cpp` 的 `timed_search` 检查 0.7 m、35.5°、状态键和横穿的运动原语及 Dubins 连接拒绝，`stop_tail` 验证速度和转角增量。
  - 文件：`TGH_Planner/path_searching/include/path_searching/kinodynamic_astar_2D.h`、`TGH_Planner/path_searching/src/kinodynamic_astar_2D.cpp`、`TGH_Planner/path_searching/test/test_timed_search.cpp`、`TGH_Planner/path_searching/CMakeLists.txt`、`TGH_Planner/path_searching/package.xml`
  - 风险：high
  - 验证：用浮点参数生成转角和半径，同一地点早到与晚到可区分，动态穿越的扩展和直连都失败，车速、转角变化受限。
  - 覆盖 scenario：候选运动或 Dubins 连接过近 / 同一位置在不同时间到达
  - 分系统影响：路径搜索与规划管理
  - 依赖：4.1
  - 估时：4 h

- [x] 4.3 加入零速等待和原始时间采样，验证重复点时长
  - 实测　`test_timed_search.cpp` 区分同位置不同时刻的节点，2 秒等待保留 21 个原始时刻，非零速不能直接等待。
  - 文件：`TGH_Planner/path_searching/src/kinodynamic_astar_2D.cpp`、`TGH_Planner/path_searching/include/path_searching/kinodynamic_astar_2D.h`、`TGH_Planner/path_searching/test/test_timed_search.cpp`
  - 风险：high
  - 验证：实测速度非零时不能瞬停，采样后仍保留 2 s 等待，无零除和时间逆序。
  - 覆盖 scenario：同一位置在不同时间到达 / 两路阻塞后恢复
  - 分系统影响：路径搜索与规划管理
  - 依赖：4.2
  - 估时：3 h

- [x] 4.4 计算瓶颈窗口和速度可达区间，验证 P1 与 P2 的差异
  - 实测　`test_windows.cpp` 分别验证短阻塞、长阻塞、连续门口速度不相容和限速去重。按完整速度曲线离散枚举窗口，保留停车尾段。
  - 文件：`TGH_Planner/plan_manage/include/plan_manage/passage_windows.h`、`TGH_Planner/plan_manage/src/passage_windows.cpp`、`TGH_Planner/plan_manage/CMakeLists.txt`、`TGH_Planner/plan_manage/test/test_windows.cpp`
  - 风险：high
  - 验证：固定路线回放短时横穿，P1 拒绝早到，P2 延迟通过。连续窄口不允许拼接矛盾速度。
  - 覆盖 scenario：同一位置在不同时间到达 / 短时横穿后沿短路通过 / 持续阻断时选择独立支路
  - 分系统影响：路径搜索与规划管理
  - 依赖：4.3
  - 估时：4 h

## 5. 单拓扑硬约束与最终复验

- [x] 5.1 实现局部支撑约束装配，验证非均匀节点与共享点
  - 实测　`test_support.cpp` 验证固定端点、共享支撑点、非均匀及重复节点。移除共享求交的变异失败。
  - 文件：`TGH_Planner/bspline_opt/include/bspline_opt/corridor_optimizer.h`、`TGH_Planner/bspline_opt/src/corridor_optimizer.cpp`、`TGH_Planner/bspline_opt/test/test_support.cpp`、`TGH_Planner/bspline_opt/CMakeLists.txt`、`TGH_Planner/bspline_opt/package.xml`
  - 风险：high
  - 验证：检查两段五点的支撑下标与固定点，交集为空时拒绝。
  - 覆盖 scenario：共享控制点不可行 / 非均匀节点和完整支撑
  - 分系统影响：局部轨迹与规划管理
  - 依赖：4.4
  - 估时：2 h

- [x] 5.2 用现有 NLopt 求解分段不等式，验证返回解与残差
  - 实测　已运行 `test_constrained_solver.cpp` 与 `test_nlopt_faults`，检查实际 NLopt、超时和伪成功的约束残差，跳过约束会使测试失败。
  - 文件：`TGH_Planner/bspline_opt/src/corridor_optimizer.cpp`、`TGH_Planner/bspline_opt/src/bspline_optimizer.cpp`、`TGH_Planner/bspline_opt/test/test_constrained_solver.cpp`、`TGH_Planner/bspline_opt/CMakeLists.txt`
  - 风险：high
  - 验证：初值最小半径保留非整数角度精度，已知半空间最优解在容差内，注入异常、超时、旧缓存与不可行解时提交数为零。
  - 覆盖 scenario：共享控制点不可行 / 非均匀节点和完整支撑 / 几何可行但车辆不可执行
  - 分系统影响：局部轨迹与规划管理
  - 依赖：5.1
  - 估时：4 h

- [x] 5.3 对分段导数和转向作独立检查，验证起停与越界
  - 实测　`test_vehicle.cpp` 包括段内极值、零速、方向反转、转向率。修正同段中途反向后，独立随机 100000 条单段的辅助数值复查未发现已接受样本越界。
  - 文件：`TGH_Planner/bspline_opt/include/bspline_opt/vehicle_check.h`、`TGH_Planner/bspline_opt/src/vehicle_check.cpp`、`TGH_Planner/bspline_opt/test/test_vehicle.cpp`、`TGH_Planner/bspline_opt/CMakeLists.txt`
  - 风险：high
  - 验证：曲率 2.1 每米、超速、超加速度、过快转向和非有限值均拒绝，合法零速保持航向。
  - 覆盖 scenario：几何可行但车辆不可执行 / 零速保持及恢复
  - 分系统影响：局部轨迹与规划管理
  - 依赖：5.2
  - 估时：4 h

- [x] 5.4 接入走廊重建、偏航和改时迭代，验证方案 B 的离线输出
  - 实测　`test_retime.cpp` 覆盖重建冲突、35.5° 参数、同长航向及改时失败，`test_research.cpp` 离线 C1 + P2 有效。
  - 文件：`TGH_Planner/plan_manage/src/planner_manager.cpp`、`TGH_Planner/plan_manage/include/plan_manage/planner_manager.h`、`TGH_Planner/plan_manage/test/test_retime.cpp`、`TGH_Planner/plan_manage/CMakeLists.txt`
  - 风险：high
  - 验证：回放 C1 + P2，检查同长偏航及可停车前缀，重定时冲突解不输出。原模式仍最多调整三轮。设轴距 0.7 m、转角 35.5°，检查搜索、初值优化及终检的最小半径均为 0.7 / tan(35.5π/180) m，偏航约束与 MPC 限幅的弧度误差不超过 1e-6。
  - 覆盖 scenario：位置样条首次可行性检查未通过 / 生成偏航样条 / 重定时改变相遇时刻 / 非均匀节点和完整支撑 / 几何可行但车辆不可执行 / 研究模式装配与默认值
  - 分系统影响：局部轨迹与规划管理
  - 依赖：5.3
  - 估时：4 h

## 6. 自适应走廊与多拓扑联合选择

- [x] 6.1 加入 C2 和 C3，验证外包、逐时矛盾与回退
  - 实测　`test_bounds.cpp` 的 4 个用例及 `test_sweep.cpp` 的 3 个用例通过，含两端相容而中间矛盾的降级。
  - 文件：`TGH_Planner/plan_env/src/reachable_set.cpp`、`TGH_Planner/plan_env/src/interval_occupancy.cpp`、`TGH_Planner/plan_env/test/test_bounds.cpp`、`TGH_Planner/plan_env/test/test_sweep.cpp`
  - 风险：high
  - 验证：与三组解析区间比对，空交集和缺界不放空。抽样检查扫掠外包不漏，另用解析中点横穿检验。
  - 覆盖 scenario：延迟观测下三种边界可区分 / 不可信或矛盾的预测 / 有效期不足 / 两端无碰撞但中间横穿
  - 分系统影响：分时走廊与规划管理
  - 依赖：5.4
  - 估时：4 h

- [x] 6.2 加入 C0、仅预测和 A 的独立开关，验证对照只改变指定因素
  - 实测　`test_research.cpp` 中 `prediction_and_A_differ_only_by_risk`、`static_baselines_share_final_dynamic_gate` 和 `p2_corridors_share_time_candidates` 对同一输入逐点比较位置、节点时间、速度、航向、转角、候选顺序及 C3 复核。预测与 A 均取 K 条静态路线，只有近距积分权重不同。原实现两组截取 1 与 3 条路线导致红测，修复后 15 项研究规划测试全过，另检出 4 个对照突变。现场录包隔离及完整配对另见第 10 组。
  - 文件：`TGH_Planner/plan_manage/src/route_candidates.cpp`、`TGH_Planner/plan_manage/src/planner_manager.cpp`、`TGH_Planner/plan_manage/config/dynamic_research.yaml`、`TGH_Planner/plan_manage/test/test_variants.cpp`、`TGH_Planner/plan_manage/CMakeLists.txt`
  - 风险：medium
  - 验证：同一回放逐项核对几何顺序、近距积分、候选列表和共同终检。
  - 覆盖 scenario：短时横穿后沿短路通过 / 独立变化走廊与规划策略
  - 分系统影响：分时走廊与规划管理
  - 依赖：6.1
  - 估时：2 h

- [x] 6.3 扩展 P3 调度及分支保持，验证绕行与确定性去重
  - 实测　`test_routes.cpp` 检查共享前缀、去重、旧支路保留与重排。`test_windows.cpp` 验证短阻塞延迟至 4 s、持续阻塞仅 P3 可选 6 s 的长路。`test_research.cpp` 对齐终点并核对未验证余程。`four5` 同批横穿与绕行均按期到达，试算发布隔离由 `test_replay.py` 核对。
  - 文件：`TGH_Planner/plan_manage/src/route_candidates.cpp`、`TGH_Planner/plan_manage/src/passage_windows.cpp`、`TGH_Planner/plan_manage/src/planner_manager.cpp`、`TGH_Planner/plan_manage/test/test_routes.cpp`
  - 风险：high
  - 验证：测试长阻塞选支路、短阻塞选短路和共享前缀不误记切换，试算阶段不发布。
  - 覆盖 scenario：新目标无有效候选 / 短时横穿后沿短路通过 / 持续阻断时选择独立支路
  - 分系统影响：分时走廊与规划管理
  - 依赖：6.2
  - 估时：4 h

- [x] 6.4 实现时间裕度复核和候选评分，验证排序稳定性
  - 实测　`margin_order` 乱序、同分在用优先、关闭权重及中途阻塞二分通过。速度非零时保守取零延迟裕度。
  - 文件：`TGH_Planner/plan_manage/src/passage_windows.cpp`、`TGH_Planner/plan_manage/src/route_candidates.cpp`、`TGH_Planner/plan_manage/test/test_windows.cpp`
  - 风险：high
  - 验证：两条路线交换输入顺序后仍选 0.4 s 裕度者。给延迟区间中点设障时裕度不能跳过阻塞。
  - 覆盖 scenario：短时横穿后沿短路通过 / 持续阻断时选择独立支路 / 等代价时选择更大时间裕度
  - 分系统影响：分时走廊与规划管理
  - 依赖：6.3
  - 估时：3 h

- [x] 6.5 隔离工作线程与提交状态，验证强制截止和最新快照复验
  - 实测　`full4` 中 `Research.budget_fault` 和 `late_solution` 覆盖 101 ms、过期时刻、版本及更新目标。`test_modes.py` 7 例及 `test_replay.py` 两种发布模式均通过，回放无控制发布，正常编号单调且无重复。
  - 文件：`TGH_Planner/plan_manage/src/kino_replan_fsm.cpp`、`TGH_Planner/plan_manage/include/plan_manage/kino_replan_fsm.h`、`TGH_Planner/plan_manage/src/planner_manager.cpp`、`TGH_Planner/plan_manage/test/test_commit.cpp`、`TGH_Planner/plan_manage/CMakeLists.txt`
  - 风险：high
  - 验证：注入过期快照、迟到结果和 101 ms 耗时，提交为零。多解通过时仅发布一次，回放模式无控制输出。
  - 覆盖 scenario：研究模式装配与默认值 / 持续阻断时选择独立支路 / 预算或有效期耗尽 / 计算期间出现更新
  - 分系统影响：分时走廊与规划管理
  - 依赖：6.4
  - 估时：4 h

- [x] 6.6 分离展示端活动和待生效轨迹，验证记录时间边界
  - 实测　独立 ROS 回放 `display.test` 使用 3 个展示实例检查生效边界、文件及撤销，禁用撤销的变异失败。
  - 文件：`TGH_Planner/plan_manage/src/traj_server.cpp`、`TGH_Planner/plan_manage/launch/kino_replan.launch`、`TGH_Planner/plan_manage/test/test_display.py`、`TGH_Planner/plan_manage/test/display.test`、`TGH_Planner/plan_manage/CMakeLists.txt`
  - 风险：high
  - 验证：回放未来轨迹、撤销与空旧轨迹，12 s 前新增期望轨迹采样为零，旧轨迹按自身时段记录，核对所有输出有限。
  - 覆盖 scenario：未来轨迹无提前展示与记录
  - 分系统影响：分时走廊与规划管理
  - 依赖：6.5
  - 估时：2 h

## 7. 控制交接与故障注入

- [x] 7.1 隔离活动与待生效轨迹，验证编号、撤销和重置
  - 实测　`control` 真实 nodelet 回放，提前生效、旧编号、撤销及重置通过。屏蔽撤销会失败。
  - 文件：`car_simulator/car_mpc/src/car_mpc_nodelet.cpp`、`car_simulator/car_mpc/test/test_handover.cpp`、`car_simulator/car_mpc/CMakeLists.txt`
  - 风险：high
  - 验证：注入过期、乱序、撤销与重置消息，检查仅新会话有效轨迹可跟踪。
  - 覆盖 scenario：未来轨迹不得提前起步 / 撤销或乱序消息不能解锁
  - 分系统影响：车辆控制
  - 依赖：1.3
  - 估时：3 h

- [x] 7.2 限制前瞻起步与低速参考，验证零速航向和放行时刻
  - 实测　`test_hold.cpp`、`test_handover.cpp` 通过时钟边界、静止及恢复场景。
  - 文件：`car_simulator/car_mpc/include/car_mpc.hpp`、`car_simulator/car_mpc/src/car_mpc_nodelet.cpp`、`car_simulator/car_mpc/test/test_hold.cpp`、`car_simulator/car_mpc/CMakeLists.txt`
  - 风险：high
  - 验证：当前 11.95 s、前瞻 0.08 s 时，12 s 前无提前起步，静止参考无 NaN。
  - 覆盖 scenario：未来轨迹不得提前起步 / 零速保持及恢复
  - 分系统影响：车辆控制
  - 依赖：7.1
  - 估时：3 h

- [x] 7.3 增加控制端超时制动与保持，验证求解失败行为
  - 实测　控制 ROS 测试注入 OSQP 不可行与断流，验证下一周期制动、旧指令不复用，停稳需三次新测量。
  - 文件：`car_simulator/car_mpc/src/car_mpc_nodelet.cpp`、`car_simulator/car_mpc/include/car_mpc.hpp`、`car_simulator/car_mpc/test/test_brake.cpp`、`car_simulator/car_mpc/CMakeLists.txt`
  - 风险：high
  - 验证：首次失败和断流都在下一控制周期减速，旧输入不复用。无新鲜里程计不得报告停稳。
  - 覆盖 scenario：撤销或乱序消息不能解锁 / 零速保持及恢复 / 首次求解失败或规划断流
  - 分系统影响：车辆控制
  - 依赖：7.2
  - 估时：3 h

- [x] 7.4 实测仿真制动与跟踪误差，验证停车漂移并导出标定记录
  - 实测　`test_brake_sim.py` 实测约 1.0195 m/s 到停稳 0.845 s，距离 0.4444 m，1 s 漂移 0.00104 m，跟踪误差峰值 0.0312 m。节点级 0.7 m 轴距夹具，完整车辆验收仍按第 10 组。
  - 文件：`car_simulator/car_mpc/test/brake.test`、`car_simulator/car_mpc/test/test_brake_sim.py`、`car_simulator/car_mpc/CMakeLists.txt`、`car_simulator/car_mpc/package.xml`
  - 风险：high
  - 验证：用阶跃与制动场景检查越零、制动距离、参考点、控制时延和 1 s 漂移，缺观测时标记未确认。
  - 覆盖 scenario：零速保持及恢复 / 首次求解失败或规划断流
  - 分系统影响：车辆控制
  - 依赖：7.3
  - 估时：3 h

- [x] 7.5 为研究仿真增加独立监督进程，验证控制端退出和暂停失效
  - 实测　`test_controller_exit.py` 在隔离主控上注入进程消失、时钟断流与暂停无响应，记录 CONTROL_LOST 并终止。
  - 文件：`car_simulator/car_mpc/scripts/research_guard.py`、`car_simulator/car_mpc/launch/car_mpc.launch`、`car_simulator/car_mpc/CMakeLists.txt`、`car_simulator/car_mpc/package.xml`、`car_simulator/car_mpc/test/controller_exit.test`、`car_simulator/car_mpc/test/test_controller_exit.py`
  - 风险：high
  - 验证：仅对测试夹具启动的 MPC 注入进程退出。断流 0.1 s 后检测，检查暂停生效或限时终止、失败记录与禁止自动恢复。
  - 覆盖 scenario：运动中控制进程退出
  - 分系统影响：车辆控制
  - 依赖：7.4
  - 估时：3 h

## 8. 规划与控制闭环

- [x] 8.1 接入剩余轨迹检查、撤销和制动尾段，验证横穿及超时
  - 实测　`full4` 的 `Execution.revoke_conflict` 以 C3 实测目标 7 在 1.25 s 首次冲突，撤销轨迹 8。`test_execution.cpp` 还核对运动段截止及待生效轨迹，`test_replay.py` 核对真实撤销消息。`four6` 的停车验证失败保留在记录。
  - 文件：`TGH_Planner/plan_manage/src/kino_replan_fsm.cpp`、`TGH_Planner/plan_manage/src/planner_manager.cpp`、`TGH_Planner/plan_manage/config/dynamic_research.yaml`、`TGH_Planner/plan_manage/test/test_execution.cpp`、`TGH_Planner/plan_manage/CMakeLists.txt`
  - 风险：high
  - 验证：用标定记录配置约束，复核已发和待生效编号、阻塞目标及首个时刻，无可验证停车区时上报失败。
  - 覆盖 scenario：执行期间新出现横穿目标 / 预算或有效期耗尽 / 计算期间出现更新 / 撤销或乱序消息不能解锁 / 首次求解失败或规划断流
  - 分系统影响：规划管理与车辆控制
  - 依赖：6.6 / 7.5
  - 估时：4 h

- [x] 8.2 区分等待、完成和恢复，验证保留原目标及交接
  - 实测　`test_replay.py` 只发送一个目标，实测两个分支、双路阻塞、撤销、BRAKE → HOLD → TRACK，从停车里程计的位置恢复。独立 ROS 隔离回放连续三轮通过，主工作区 `full4` 复核通过。
  - 文件：`TGH_Planner/plan_manage/src/kino_replan_fsm.cpp`、`TGH_Planner/plan_manage/include/plan_manage/kino_replan_fsm.h`、`TGH_Planner/plan_manage/test/execution.test`、`TGH_Planner/plan_manage/test/test_resume.py`、`TGH_Planner/plan_manage/CMakeLists.txt`
  - 风险：high
  - 验证：运行双路阻塞故障注入，里程计确认停稳，放行后仅凭原目标恢复。中途再次横穿时重新检查。
  - 覆盖 scenario：执行期间新出现横穿目标 / 两路阻塞后恢复 / 未来轨迹不得提前起步 / 零速保持及恢复
  - 分系统影响：规划管理与车辆控制
  - 依赖：8.1
  - 估时：3 h

## 9. 独立实验工具与统计

- [x] 9.1 注册独立场景驱动、记录器和真值隔离测试，验证输入边界
  - 实测　`/tmp/tgh-rt-3fFT/replay` 实录横穿，原真值、无真值、相反真值各 70 个决策完全一致，`report.json` 的 `truth_isolation` 为真。`test_isolation.py` 及 11 组启动参数独立复核通过。
  - 文件：`Utils/traj_analysis/CMakeLists.txt`、`Utils/traj_analysis/package.xml`、`Utils/traj_analysis/scripts/dynamic_scene.py`、`Utils/traj_analysis/scripts/record_trial.py`、`Utils/traj_analysis/test/test_isolation.py`、`Utils/traj_analysis/README.md`
  - 风险：high
  - 验证：同一雷达回放断开或改变真值，快照和选择不变，检查实际订阅图与无真值标记。
  - 覆盖 scenario：断开真值后规划输入不变
  - 分系统影响：实验工具
  - 依赖：1.3
  - 估时：4 h

- [x] 9.2 实现独立车体扫掠评测，验证坐标偏移及两帧间接触
  - 实测　`test_score.py` 独立实测车体、20 m 平移及帧间碰撞测试通过。原版横穿录制得到碰撞负例。
  - 文件：`Utils/traj_analysis/scripts/score_trial.py`、`Utils/traj_analysis/test/test_score.py`
  - 风险：high
  - 验证：场景横向偏移 20 m 下识别一次接触，参考轨迹无碰撞不影响结果。
  - 覆盖 scenario：用实际车体判定碰撞
  - 分系统影响：实验工具
  - 依赖：9.1
  - 估时：3 h

- [x] 9.3 实现失败记账、分位数及配对统计，验证手算样本
  - 实测　`test_summary.py` 失败样本、控制丢失、P95 与配对统计回归通过。
  - 文件：`Utils/traj_analysis/scripts/summarize_trials.py`、`Utils/traj_analysis/test/test_summary.py`
  - 风险：medium
  - 验证：四次运行到达率 50%、碰撞率 25%、P95 为 60 s，成功样本单列。控制进程丢失按未到达计入，不能由记录中断丢弃。
  - 覆盖 scenario：失败样本保留在分母 / 运动中控制进程退出
  - 分系统影响：实验工具
  - 依赖：9.2
  - 估时：2 h

- [x] 9.4 定义实验矩阵和场景参数，验证缺组及预算不匹配
  - 实测　`run_trials.py --suite matrix` 枚举 11 组 × 12 场景 × 20 个种子，合计 2640 次，`test_matrix.py` 核对缺组和预算。
  - 文件：`Utils/traj_analysis/config/dynamic_trials.yaml`、`Utils/traj_analysis/scripts/run_trials.py`、`Utils/traj_analysis/test/test_matrix.py`、`Utils/traj_analysis/README.md`
  - 风险：medium
  - 验证：生成含全部组、种子、假设和资源摘要的运行清单，配对缺项、真值缺失与预算不等时不作有效结论。
  - 覆盖 scenario：断开真值后规划输入不变 / 独立变化走廊与规划策略 / 失败样本保留在分母
  - 分系统影响：实验工具
  - 依赖：9.3
  - 估时：3 h

- [x] 9.5 构造可复现的避让与退化场景，验证初始可行性及脚本时钟
  - 实测　`test_fixtures.py` 复核四场景独立几何见证和脚本时刻，另以真实 VLP16 回波确认能看到目标。
  - 文件：`Utils/traj_analysis/config/dynamic_trials.yaml`、`Utils/traj_analysis/scripts/dynamic_scene.py`、`Utils/traj_analysis/test/test_fixtures.py`、`Utils/traj_analysis/world/dynamic_trials.world`
  - 风险：high
  - 验证：独立评测核实四个功能场景存在合法解，固定相遇时段及首次可见条件，其余噪声与不可避让组另标。
  - 覆盖 scenario：用实际车体判定碰撞 / 未知场景闭环回归
  - 分系统影响：实验工具
  - 依赖：9.4
  - 估时：4 h

## 10. 跨分系统验收与研究对比

- [x] 10.1 运行双启动回归和四个确定性闭环场景，验证测量链路
  - 实测　修正后 `full11` 七包汇总 393 项，0 错误、0 失败、0 跳过，另重建并运行 `run_tests_plan_manage`。同版 four12 单通道停车未获验证，重跑整套 four13 四场景全部通过。`replay32` 三种真值输入各 136 次决策完全一致。两个批次全部保留，见 [验收记录](tests/validation.md)。
  - 首次计分（已撤销验收）　`full9` 七包通过。catkin 汇总 382 项，XML 含 225 个 testcase，0 错误、0 失败、0 跳过。`four11` 原始记录重算四个 functional_pass 均为真，`replay31` 三种真值输入均为 144 条相同决策，真值隔离通过。`test_modes.py`、`test_legacy.cpp`、`test_display.py` 和控制退出测试同轮通过。详见 `tests/validation.md`。
  - 文件：`Utils/traj_analysis/test/closed_loop.test`、`Utils/traj_analysis/test/test_closed_loop.py`、`Utils/traj_analysis/CMakeLists.txt`、`Utils/traj_analysis/scripts/run_trials.py`
  - 风险：high
  - 验证：在独立工作区运行全部包测试及四次闭环，确认原入口行为不变，四次均按期到达、无碰撞、行为匹配。另跑展示与控制进程退出的故障测试，核对独立失败记录。
  - 覆盖 scenario：关闭 B 样条局部规划 / 启用二维 B 样条并重新规划 / 研究模式装配与默认值 / 执行期间新出现横穿目标 / 两路阻塞后恢复 / 断开真值后规划输入不变 / 用实际车体判定碰撞 / 未知场景闭环回归 / 未来轨迹无提前展示与记录 / 运动中控制进程退出
  - 分系统影响：全链路
  - 依赖：8.2 / 9.5
  - 估时：3 h

- [x] 10.2 按冻结的配置执行配对实验并生成含反例的报告，核验完整性
  - 实测　修正版 2,452 次已启动，按原登记续跑 188 次。重新读取全部 2,640 份原始记录。132 组各 20 个种子，17 次证据不全，汇总按设计返回 1、`complete=false`。108 项对照中 81 项有效、9 项仅描述、18 项无效。未替换中断、缺证和失败样本。详见 [配对结果与反例](tests/matrix-report.md)。
  - 补充核对　`tests/test_results.py` 独立重算失败分母、逐种子差异和配对 P95 区间。`export_matrix.py` 复用独立扫掠核实部分时段接触，`tracking_errors.py` 统计可信运动观测误差。变更目录内 12 项测试通过。正式批次期间未改动冻结源和配置。后续回放与控制证据修复单独登记。
  - 首次计分（已撤销验收）　原批次运行 2640/2640，132 个场景组均为 20 个种子。6 条证据不完整，`complete=false`，108 项对照中 92 项有效、11 项仅描述、5 项无效。所有失败保留。同输入补充分析与正式闭环分列。预设 P95 和走廊优势均未获支持。详见 [首批结果与反例](tests/initial/matrix-report.md)。
  - 文件：`Utils/traj_analysis/config/dynamic_trials.yaml`、`Utils/traj_analysis/scripts/run_trials.py`、`Utils/traj_analysis/scripts/summarize_trials.py`、`Utils/traj_analysis/README.md`
  - 风险：medium
  - 验证：按设计第 8 节核对逐组种子、缺失、失败分母及配对区间。输出每条假设的支持情况，负结果不得删除或改写。
  - 覆盖 scenario：独立变化走廊与规划策略 / 失败样本保留在分母 / 未知场景闭环回归
  - 分系统影响：全链路
  - 依赖：10.1
  - 估时：8 h

## 实施记录

### 调用方核对

- 三个入口均包含规划与控制配置。`kino_replan.launch:61,157` 提供研究模式，`kino_replan_real.launch:55,131` 和 `kino_replan_real_reuse.launch:56,132` 延用兼容默认值。
- `planner_manager.cpp:315,319` 使用原候选接口。另有 `Utils/topo_prm_planner/src/TopoRpmPlan.h:183–184` 读取前后组，维持参数和返回值不变。`kino_replan_fsm.cpp:412` 调用原重规划分支，研究路径另行分流。
- `kino_replan_fsm.cpp:66,68` 与 `topo_replan_fsm.cpp:62,64` 发布轨迹和重规划信号。后者原样保留，`traj_server.cpp:361–362` 和 `car_mpc_nodelet.cpp:404–406` 仅在研究模式适配执行时刻。`planner_manager.cpp:213` 的旧模拟预测默认不接入。
- 1.1 干净构建发现 `poly_traj` 头文件路径缺失。`TGH_Planner/poly_traj/CMakeLists.txt` 与 `car_simulator/car_simulator/CMakeLists.txt` 使用导入的 Eigen 目标，避免依赖全局 include 环境，仅修正构建链。

### 研究分支接线及复审

- 研究入口在 `fast_planner_node.cpp` 参数校验后分流，`research_node.cpp` 负责同序回调、快照、试算和交接。关闭时沿用原 FSM。新增的 `research_planner.cpp`、`timed_search.cpp`、`passage_windows.cpp`、`route_candidates.cpp`、`local_guide.cpp` 将研究状态和历史缓存分开。控制与展示共用 `trajectory_handover.h`。
- `dynamicvoronoi` 的三参调用保留，四参调用用于带单调时钟截止的试算。回放中原可视化函数的 ROS 时间等待会卡住单步时钟，试算时禁止这些发布、休眠及旧路径写入。任务 4.1 的调用影响扩展至 `dynamicvoronoi/include/dvr/{GVG,voronoi_layer}.h` 和 `dynamicvoronoi/src/voronoi_layer.cpp`，见 `dynamicvoronoi/test/trial_plan.test`。
- 回放和仿真使用相同 30 m × 30 m 试验地图，原版启动默认仍为 100 m × 100 m。地图覆盖所有场景，车体和目标坐标用 world。未知栅格本身始终限制车体，额外扩张由自由空间可达的边界产生。仿真目标的已知内接半径为 0.35 m，无此假设时将 `hidden_min_radius` 设为零。原版激光雷达建图分支保持独立。
- 1 至 3、5、7 及 9 组有独立复核。复核发现并修正 Eigen 分配约定、相切漏检、失联目标退休、同段反向、停车漂移、同一轨迹重复计时、缺失原始记录被接受等问题。控制器额外 60 s 停车实测总漂移约 0.8 mm。第 4、6、8 组需再核对实际闭环执行，禁止用单元测试替代。
- 首批四场景闭环 `/tmp/tgh_apply_ws/four1` 只有横穿在 14.538 s 到达，最小净距约 0.94 m。岔路、停车等待与盲角均超时。后续诊断保留各批独立输出，单次调试和失败样本均不用于正式配对。不要把原版无硬截止的数据合并进固定 100 ms 的对比。
- 用户已确认四场景通过后，在本次任务内继续完整 2640 次配对试验。没有缩减样本或放宽验收标准。第 10 组需以冻结版本在同一批次重新验证。

### 同版闭环验收与正式登记

- 实际实现增加了 `execution.h` 和 `test_execution.cpp` 以复用编号和剩余轨迹复核。双路封闭恢复与单目标断流测试合并在 `test_replay.py`，同时运行发布和只读分支。跨包控制回归另含 `test_reference.cpp` 对短停车段实际 OSQP 输出的验证。
- 第 9.5 项对照夹具中，原点生成模型再瞬移会伴随轮组和车身分离。所有组在独立场景目录生成 `simulator.launch`，沿用 Gazebo 原启动定义，仅传入匹配里程计的初姿。原启动默认参数和实车入口保持不变。障碍物脚本、初始位置、雷达和评分判据不变。
- `full9`、`four11`、`replay31` 和正式矩阵的登记见 [验收记录](tests/validation.md)。矩阵从 2026-12-13 00:45（上海时间）开始，登记 2640 个唯一会话。试验工具逐次记录动作和模型，再从原始数据独立计分。任何失败都保留在分母内。

### 首次收尾复核

[首次报告](reviews/20261213-070026-closing.md) 指出三项阻塞及一项警告。撤销 four11 的通过结论，保留原始数据并另行复算。修复后使用新摘要重验功能、回放及完整矩阵。研究分支的计分不能把观测过期后恢复的到达计作成功。

### 续跑及调用方复核

- 2026-12-18 核对方案、设计和六份增量规范。基线有重叠，沿用原入口及非研究分支的行为。无相反的归档结论或待办。账本、用例和规范共 46 个场景，任务关联双向各 114 对。
- 实测 `kino_replan.launch:83,118,140,182` 分别接入规划、展示、车辆模拟和控制。两个实车入口沿用兼容默认值。`cmu_palnner/local_planner/src/pathExecution.cpp:18` 仍消费原引导话题，研究分支不启动 CMU。`plan_env/include/plan_env/sdf_map.h:352,356` 保留试算与原调用路径。`research_node.cpp:52–53` 与 `car_mpc_nodelet.cpp:625–627` 使用原消息，研究控制不订阅原重规划信号。分析脚本只读实录，没有新增业务调用。
- Ruling: 续用修正版登记，保留全部中断样本。新清单和配置逐字节一致，源码摘要未变。原临时构建目录已失，无法确认二进制逐字节一致。补做同一录包的三种真值回放，时刻换算到 ROS 纳秒后全部一致。跨构建浮点差异与验证命令见 [验证记录](tests/verification.md)。

### 9.1、10.1 与 10.2 复测排障

- Gate 0　依照原场景验收固定输入、真值隔离、整车行为及同预算配对。保留 100 ms 规划预算、原里程计时限、失败分母、旧实录与严格的版本比较。
- Gate 1　重建出现 Eigen 路径失效、PCL 不同版本链接、预检 xacro 失败。跨构建同输入精确比较被拒。七包首次并行回归有一次 `stale-scene`。独立闭环首批单通道停车未获验证，横穿录包回放在 1.123009 秒等不到新决策。
- Gate 2　用 CMake 缓存、`nm -DC` 及动态链接区分头文件与库，独立展开 xacro，逐条比较回放事件。旧基准的浮点差异在 ROS 纳秒精度下为零。单通道在 36.954 秒进入未知区域停车故障。横穿实录前两帧只相隔 29 ms，原回放算出 144 次时钟回退。1.023008 秒发目标后回到 1.021 秒，触发 `research_node.cpp:388–392` 清除目标。两起失败机制不同。
- Gate 3　在独立副本先复现 0.222 秒早于上一轮 0.223 秒。单纯将接收时刻调后又使首个目标帧的里程计过期。测试同时证实全为 FAULT 的三路回放曾被接受。修复 `Utils/traj_analysis/scripts/record_trial.py` 和 `test/test_isolation.py`，在目标前取消人为的 10 Hz 等待，接收时刻单调递增，拒绝三组全故障。规划中的周期、在线采集与评分均保持原样。
- Gate 4　短启动、重复帧、规划步进及隔离断言全部转绿。原失败录包在三种真值条件下各 137 次决策、136 次实际规划、0 次过期，结果一致。原七包故障独立三次通过，原因仍未确定。整车复测、各版源码摘要及可逆差异见 [验证记录](tests/verification.md)。第 4、6、8 组已用实车体仿真复核。

### 关键链 10.2 系统审计

本机记录为 `openspec/.td-state/audits/20261218-232930-current-change.md`。依据 35% 跨系统缓冲及 medium 级边界校验要求检查，未删减样本。审计未发现严重流程偏差，保留迎面碰撞、盲角估计越界、缺证与整车重复性风险。独立审查原文如下。

## Code Review：10.2 冻结配对实验与反例报告

### Spec Compliance
- 对照设计 §8、实验规范及 `tests/matrix-report.md`，核实源码摘要、冻结配置和 2,640 份会话记录一致。132 组各含种子 1 至 20，失败均按 60 秒计入。17 次证据不完整，保留 `complete=false`。108 项对照中 81 项有效、9 项仅描述、18 项无效。
- 用原评分器重算岔路 40 次、全部 17 次不完整记录及 `four13` 四次闭环。四项功能验收通过。岔路多到达 10 次，P95 差为 0 秒，配对 95% 区间为 [−43.228, 0.000] 秒。报告保留走廊证据不足及迎面会车 20 次碰撞的反例。

### Security
- 未发现硬编码凭证、绕过鉴权或将评测真值接入规划的红线问题。

### Code Quality
- 在 `tests/` 运行 `python3 -B -m unittest discover -v`，12 项全部通过。逐组核对跟踪误差、配对区间及发布记录。原评分确认 526 次碰撞，连续实测片段另确认 7 次，余 3 次无法判定，未改写冻结评分或配对资格。

### Code Consistency
- 导出与独立测量沿用 `Utils/traj_analysis` 的时间、坐标和扫掠判据。同输入诊断与闭环统计分列。报告相对链接修正后均可解析。

### Issues
- 无未解决问题。

### Verdict
APPROVED
reviewed-by: subagent
任务 10.2 的实验执行与报告通过复核。预设研究假设未获支持。

### 9.2–9.4 和 10.2 控制命令覆盖复核

[第二次收尾审查](reviews/20261218-233829-closing.md) 发现，`fork-01-C3_P3` 在计分窗内有 1,535 条控制命令，仅保留末 3 条仍能得到有效配对。转向峰值和加加速度平方积分均失真。原始数据未改动。

- Gate 0–2　设计第 8 节要求缺证时禁止配对。研究控制器停稳期间也发布命令，控制状态仅在变化时发布。旧评分仅检查命令非空，截断头、中、尾及移除状态的断言在旧实现失败。
- Gate 3　`score_trial.py` 对研究组的首尾和相邻命令采用与里程计相同的 100 ms 覆盖上限，要求有初始控制状态，有接管时须记录 TRACK。命令覆盖不全则相关两项指标留空，保留已证实的接触。原版在首条轨迹前可不发命令，仍仅作描述。
- Gate 4　`test_score.py` 补首、中、尾、空记录、碰撞保留和配对资格断言。独立复核用原岔路 40 条和 17 条缺证记录重算。完整的岔路 20 对仍可配对。在内存只保留前述末三条命令后，判 `MISSING_EXECUTION_EVIDENCE`、60 秒、禁止配对，转向与加加速度指标均空。9 条实际命令覆盖不足的会话均已在 17 条缺证记录内，原失败与接触保留。见 [最终验证](tests/verification.md)。

### 收尾结论与已知限制

- [最终独立复审](reviews/20261218-234842-closing.md) 的结论为 APPROVED，0 项 critical，0 项 warning。原阻塞反例逐一复验。39 项任务、46 个场景和 114 对关联均已核对，命令、分系统边界和各次失败记录见 [验证记录](tests/verification.md)。
- [配对报告](tests/matrix-report.md) 保留 17 次证据不完整、P95 未下降、C3 证据不足和迎面停稳后仍碰撞的反例。盲角速度估计出现越界，独立单通道停车验证有波动，并行回归曾出现一次未定位的场景过期。轨迹编号变化可能包含观察段切换。原版仍为默认入口，研究模式仅供仿真。
