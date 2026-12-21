# dynamicvoronoi Specification

## Purpose

从当前二维占据栅格生成障碍物距离场和包络广义 Voronoi 图（EGVG），提供全局几何路径候选。

## Requirements

### Requirement: 按占据变化更新距离场与拓扑图

Voronoi 图层 SHALL 按 `x + y × width` 读取二维栅格，将直接传入的值 `1` 或 `/sdf_map/occupancy_2D` 消息中的值 `-1` 识别为各自接口的占据标记。

#### Scenario: 内部栅格占据发生变化

- **WHEN** `update_by_occupancy_map` 在扫描范围内检测到新增或移除的占据栅格
- **THEN** 图层更新障碍物距离和 Voronoi 骨架，重建拓扑图并返回 `true`，`getESDFMap` 导出的内部栅格距离按分辨率换算为米。

#### Scenario: 重复输入同一张地图

- **WHEN** 已完成更新，再次以相同尺寸和相同占据状态调用 `update_by_occupancy_map`
- **THEN** 图层返回 `false`，保留已有拓扑图并再次发布 `/voronoi/gvg_markers` 和 `/voronoi/gridmap`。

### Requirement: 返回本次规划的几何路径候选

`plan` SHALL 在每次请求开始时清空上一轮结果，按起终点的平面坐标规划，并通过 `getVoroPaths(ground_height)` 输出世界坐标系下的折线路径，每个点的高度取调用方指定值。

#### Scenario: 起终点直接可见

- **WHEN** 起终点通过净空检查且两点之间的线段通过可见性检查
- **THEN** 规划返回 `true`，候选集只包含由原始起终点平面坐标组成的两点路径。

#### Scenario: 经拓扑图绕行

- **WHEN** 起终点需要绕行、成功接入同一个图且图搜索找到路径
- **THEN** 规划返回 `true`，本轮提供一至三条经过捷径处理的候选路径。

#### Scenario: 起终点分别接入不同的图

- **WHEN** 进入图搜索分支且起终点连接到不同的连通图
- **THEN** 规划返回 `false`，本轮候选集为空。
