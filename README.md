# TGH-Planner 与 EGVG

面向非完整约束车辆的二维导航工程。EGVG 提供全局拓扑路线，局部规划器结合激光点云、障碍物运动预测和车辆约束生成 B 样条轨迹，MPC 负责跟踪。默认入口运行动态避障仿真。

## 启动导航

安装[构建依赖](#构建依赖)后，从包含 `run_dynamic.sh` 的项目根目录运行以下命令。

```bash
./run_dynamic.sh
```

脚本自动编译、加载本项目的 ROS 工作区并启动 Gazebo 和 RViz。等点云出现后，在 RViz 中选择 **2D Nav Goal** 并拖出目标朝向。默认场景的起点在 `world` 坐标系的 `(-21.25, 0)`，第一次可选走廊内的 `(-10.12, 0.59)`。**2D Pose Estimate** 用于位姿估计，无法下发导航目标。

| 操作 | 根目录下的命令 |
| --- | --- |
| 只编译 | `./run_dynamic.sh --build-only` |
| 关闭 RViz 启动 | `./run_dynamic.sh headless:=true` |
| 限制编译并行度 | `TGH_BUILD_JOBS=2 ./run_dynamic.sh` |
| 查看构建日志 | `less .catkin_ws/build.log` |

若要直接使用 `roslaunch`，先编译一次，再在每个新终端加载工作区。第二行应指向本项目的 `src/planning/plan_manage`。

```bash
source .catkin_ws/devel/setup.bash
rospack find plan_manage
roslaunch plan_manage dynamic_research.launch headless:=false
```

## 工程结构

Catkin 只扫描 `src/`。ROS 包名保持不变，启动文件通过 `$(find 包名)` 定位资源。编译产物和本地构建日志都在 `.catkin_ws/`。

| 目录 | 职责与入口 |
| --- | --- |
| [src/planning](src/planning/) | 规划主节点、地图与感知、拓扑和时空搜索、轨迹生成与优化。入口为 [dynamic_research.launch](src/planning/plan_manage/launch/dynamic_research.launch)，参数见 [dynamic_research.yaml](src/planning/plan_manage/config/dynamic_research.yaml) |
| [src/vehicle](src/vehicle/) | MPC 跟踪、制动监督、运动学车辆仿真 |
| [src/interfaces](src/interfaces/) | 车辆控制消息和共用 ROS 服务。规划器的 Bspline 消息仍由 plan_manage 生成 |
| [src/simulation](src/simulation/) | Gazebo 场景、传感器、Jackal 模型和控制配置 |
| [src/cmu](src/cmu/) | CMU 局部规划对照、地形分析和传感器转换，包含运行时读取的路径表 |
| [src/tools](src/tools/) | 目标点生成、轨迹记录、动态场景与批量评测 |
| [third_party](third_party/) | 离线求解器源码包、可选的 RotorS 物理仿真依赖 |
| [docs](docs/) | [短视距动态避障与制动复核](docs/visibility-planning.md)、[会车实验](docs/encounters/README.md)、[轨迹交互回放](docs/encounters/oncoming.html)、[混合 A* 笔记](docs/hybrid-astar.md) 和演示素材 |
| [openspec](openspec/) | 功能规格、历史设计和归档 |

[迎面碰撞与里程计过期排查](docs/dynamic-diagnosis.md)给出了压力场景的避让能力边界、回调排队实测和修复后的并发验证。[前一轮动态规划对照](docs/dynamic-review.md)记录了时空搜索、交接复核和低速跟踪的结果。

## 运行模式与数据

全局选路先检查直连，必要时在 [EGVG 拓扑图](src/planning/dynavoro/include/dvr/GVG.h) 上用 A* 搜索。局部算法由启动入口和参数决定。

| 启动方式 | 局部规划和控制 | 目标处理 |
| --- | --- | --- |
| `./run_dynamic.sh` 或 `dynamic_research.launch` | 默认 C3、P3。[TimedSearch](src/planning/path_searching/src/timed_search.cpp) 按时间分层做束搜索，每层最多保留 5 个状态，随后优化 B 样条并用 MPC 跟踪 | 按平面位置停车，末端朝向由轨迹决定 |
| `kino_replan.launch B_Spline_LocalPlanner:=true sim_pose:=true` | [KinodynamicAstar2D](src/planning/path_searching/src/kinodynamic_astar_2D.cpp) 搜索加速度和转角，再拟合、优化 B 样条并用 MPC 跟踪 | 手动目标指定平面位置、朝向和零终速 |
| `kino_replan.launch` 默认参数 | [CMU](src/cmu/local_planner/) 对预生成路径进行筛选，由 `pathFollower` 输出速度指令 | 进入目标邻域后停车对齐朝向 |

详细参数、只读回放、停车诊断见[规划器说明](src/planning/plan_manage/README.md)。要单独运行 TGH 的 Kinodynamic A* 分支，加载工作区后执行以下命令。

```bash
roslaunch plan_manage kino_replan.launch B_Spline_LocalPlanner:=true sim_pose:=true
```

- 运行仓库自带的 CMU 仿真时，保留旧入口的 `B_Spline_LocalPlanner:=false sim_pose:=false`。该组合启动点云转换节点并使用 Gazebo 物理驱动，需要先单独构建并加载 [RotorS 插件](third_party/rotors/)。默认动态导航使用车辆运动学仿真，无需构建 RotorS。
- 原版的定点路线见 [waypts_2d.yaml](src/planning/plan_manage/config/waypts_2d.yaml)，将 [kino_replan.launch](src/planning/plan_manage/launch/kino_replan.launch) 的 `waypoint_type` 设为 `waypts-target-2D` 后，用 RViz 目标触发。
- 旧模式的 `FilePath` 默认指向 ROS 节点工作目录，通常是 `~/.ros/`。可传入 `FilePath:="$PWD/outputs"` 指定保存位置。在 [kino_algorithm.xml](src/planning/plan_manage/launch/kino_algorithm.xml) 中启用 `manager/save_traj_info` 后，B 样条记录写入该位置的 `bspline_data/`。批量评测由 `--out` 指定独立目录。
- 独立的 [Gazebo 记录器](src/simulation/gazebo_simulator/launch/record_gazebo_data.launch) 读取 `world → SQ01s` 位姿并发布预设目标。默认在节点工作目录写入 `gazebo_traj_real.txt`，可通过 `output_file` 指定路径。
- 实车配置保留在 [kino_replan_real.launch](src/planning/plan_manage/launch/kino_replan_real.launch) 和 [kino_replan_real_reuse.launch](src/planning/plan_manage/launch/kino_replan_real_reuse.launch)。接入 Fast-LIO2 等里程计时要提供线速度和角速度。

## 回归测试

完成编译后在根目录运行。两个 Gazebo 测试依次启动，GPU 激光雷达需要可用的渲染环境。

```bash
source .catkin_ws/devel/setup.bash
python3 -B -m unittest discover -s src/planning/plan_manage/test -p test_modes.py
python3 -B -m unittest discover -s src/tools/traj_analysis/test
rostest traj_analysis default_navigation.test
rostest traj_analysis closed_loop.test
```

第一项仿真检查默认走廊中车辆能否到达并停稳，同时检查 Gazebo 模型的位置。第二项覆盖四种动态场景与回放隔离。批量实验、评分规则和结果目录见[评测说明](src/tools/traj_analysis/README.md)。

[路径规划性能报告](docs/planning-performance.md)给出了局部规划耗时、直线停车终点误差和离线基准的复现步骤。[观测到控制接管的时延对照](docs/handover-latency.md)记录了四场景实测、交接余量和未采用的方案。

## 构建依赖

开发环境为 Ubuntu 20.04、ROS 1 Noetic、Gazebo 11、C++17、Python 3.8。安装 ROS Noetic 桌面完整版后，按需补充以下依赖。

```bash
sudo apt-get install build-essential cmake libeigen3-dev libopencv-dev libpcl-dev \
  libjsoncpp-dev python3-dev python3-numpy python3-matplotlib python3-nose \
  ros-noetic-navigation ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control \
  ros-noetic-ros-controllers ros-noetic-pcl-ros ros-noetic-cv-bridge \
  ros-noetic-velodyne-simulator ros-noetic-pointgrey-camera-description \
  ros-noetic-twist-mux ros-noetic-teleop-twist-joy ros-noetic-lms1xx \
  ros-noetic-interactive-marker-twist-server xterm
```

CMake 还需能找到 NLopt 2.7.1 和 OSQP 0.6.3。若环境已安装，可直接编译。否则将 [3rd.zip](third_party/3rd.zip) 解压到项目外的临时目录，解开其中的 OSQP 源码压缩包，在 NLopt 和 OSQP 各自的源码目录分别执行以下命令。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
sudo cmake --install build
sudo ldconfig
```

预先将场景需要的 [Gazebo 模型](https://github.com/osrf/gazebo_models) 放入 `~/.gazebo/models/`。默认地图使用 `grey_wall` 等模型。可选的 `scene_sprase.world` 与 `zigzag7.world` 中的地图导出功能另需 [collision_map_creator_plugin](https://github.com/tik0/collision_map_creator_plugin) 和它的消息库。

## 论文与演示

- [TGH 论文](https://www.techrxiv.org/users/897374/articles/1274757-tgh-planner-topology-guided-hierarchical-planner-for-nonholonomic-robots-in-unknown-and-complex-environments?commit=1f84764f4edc345d91a809fd2cc0ea9d6597c29c) · [演示视频](https://www.bilibili.com/video/BV1xeWvznE8J) · [实车实验](docs/assets/realworld_experiment.png)
- [EGVG 论文](https://www.techrxiv.org/users/897374/articles/1346772-enveloped-generalized-voronoi-graph-and-multi-topology-path-planning-for-navigation-in-unknown-environments) · [演示视频](https://www.bilibili.com/video/BV1zCWYzvE4W/) · [全局导航结果](docs/assets/全局导航结果2.png)

<p align="center">
  <img src="docs/assets/TGH-Planner.gif" alt="TGH 局部轨迹规划" width="48%">
  <img src="docs/assets/EGVG-Simulation2.gif" alt="EGVG 全局导航" width="48%">
</p>

本项目基于 [Fast-Planner](https://github.com/HKUST-Aerial-Robotics/Fast-Planner) 开发。许可条款见 [LICENSE](LICENSE)。
