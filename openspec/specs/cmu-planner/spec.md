# cmu-planner Specification

## Purpose

CMU 局部规划模块将传感器观测转换为车辆状态与地形信息，沿全局引导路径选择局部路径并输出速度指令。

## Requirements

### Requirement: 点云配准、车辆里程计与地形高度

本模块 SHALL 将同步的激光点云和传感器里程计转换为 `world` 坐标系下的配准点云和车体里程计，并以相对地面高度标记地形点。

#### Scenario: 仿真观测配对成功

- **WHEN** 仿真模式下坐标变换已就绪，节点收到一对匹配的点云和里程计
- **THEN** 节点在 `/registered_point_cloud` 发布保留点云时间戳的降采样点云，并在配置的车辆里程计话题发布保留里程计时间戳、子坐标系为 `base_link` 的位姿与速度。

#### Scenario: 地形点高度编码

- **WHEN** 地形分析节点按默认设置处理配准点云并保留地形点
- **THEN** 节点在 `/terrain_map` 发布标记为 `map` 坐标系的点云，各保留点的 `intensity` 表示该点高出所在网格地面的距离。

### Requirement: 全局引导路径的前视点

前视点节点 SHALL 从 `/TopoPlan/guide_path` 的插值路径中选取局部目标，在 `/path_execution_node/look_ahead_goal` 发布 `geometry_msgs/PointStamped`。

#### Scenario: 前方路径充足

- **WHEN** 从距车辆最近的路径采样点沿路径向前还有至少 2 米
- **THEN** 节点选择平面累计路程首次达到或超过 2 米的采样点。

#### Scenario: 接近路径末端

- **WHEN** 引导路径非空且从最近采样点到末端的剩余路程不足 2 米
- **THEN** 节点将路径末点作为局部目标发布。

### Requirement: 局部路径输出

局部规划器 SHALL 在收到局部目标并处理新地形点云后，在 `/track_path` 发布以 `base_link` 为坐标系的 `nav_msgs/Path`。

#### Scenario: 选中候选路径

- **WHEN** 在自主模式下，局部规划器根据 `/terrain_map` 和目标方向选出候选路径组
- **THEN** 输出所选路径组的起始段，路径点的平面距离受当前搜索范围和局部目标距离限制。

#### Scenario: 未找到可选路径

- **WHEN** 缩小路径尺度和搜索范围后仍无可选路径组
- **THEN** 输出仅含一个位置为 `(0, 0, 0)` 的路径点。

### Requirement: 速度输出与终点判定

路径跟踪器 SHALL 根据车辆里程计和局部路径在 `/cmd_vel` 发布 `geometry_msgs/Twist`，并按 `/move_base_simple/goal` 中的终点位姿判定是否到达。

#### Scenario: 到达目标位姿

- **WHEN** 跟踪器已接收路径，首次进入距终点小于 0.2 米的范围且归一化航向误差绝对值不超过 `2 / 57.3` 弧度
- **THEN** 跟踪器将线速度和角速度均设为零，并持续发布零速度指令直至收到新目标。
