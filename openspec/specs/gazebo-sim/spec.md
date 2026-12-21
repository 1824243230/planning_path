# gazebo-sim Specification

## Purpose

Gazebo 场景仿真模块加载实验环境和车辆模型，按位姿来源选择底盘控制方式，并提供可单独启动的目标发布与轨迹记录功能。

## Requirements

### Requirement: 场景与车辆模型加载

仿真入口 SHALL 加载 `world_file` 指定的场景，以 `robot_model_name` 指定的名称生成 Jackal 车辆模型，并启动关节状态和机器人状态发布节点。

#### Scenario: 使用默认模型名

- **WHEN** 指定场景启动仿真，且未覆盖 `robot_model_name`
- **THEN** 场景中的 Jackal 模型名为 `simple_box`。

### Requirement: 按位姿来源选择底盘控制

仿真入口 SHALL 仅在 `sim_pose=false` 时启动 Jackal 底盘控制。

#### Scenario: 使用物理仿真位姿

- **WHEN** 以 `sim_pose=false` 启动场景
- **THEN** 仿真入口启动 Jackal 控制器和速度指令复用节点。

#### Scenario: 使用外部更新的位姿

- **WHEN** 以 `sim_pose=true` 启动场景
- **THEN** 仿真入口仍加载车辆模型，跳过 Jackal 底盘控制的启动。

### Requirement: 仿真轨迹记录与目标切换

独立轨迹记录节点 SHALL 将位姿样本写成八列文本，并按平面距离判断何时切换目标或结束记录。

#### Scenario: 获取位姿样本

- **WHEN** 输出文件已打开，且节点成功查询到 `SQ01s` 在 `world` 坐标系下的位姿
- **THEN** 节点依次写入当前 ROS 时间、平面坐标 x 和 y、固定高度 -0.5 以及四元数分量 qx、qy、qz、qw。

#### Scenario: 到达当前目标

- **WHEN** 本次采样的平面位置距当前目标小于 0.15 米
- **THEN** 若还有后续目标，节点在 `/move_base_simple/goal` 发布下一个目标位姿，否则结束记录并关闭输出文件。
