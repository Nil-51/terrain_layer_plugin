# terrain_costmap_layer

Nav2 代价地图图层插件 `terrain_costmap_layer::TerrainLayer`，用于将外部地形地图（`nav_msgs/OccupancyGrid`）融合进 Nav2 的 costmap。

## 功能简介

- 继承自 `nav2_costmap_2d::CostmapLayer`，作为一个可插拔的 costmap layer 使用（可放在 local_costmap 或 global_costmap 中）。
- 订阅一个地形地图话题（默认 `/terrain_costmap`），将收到的 `OccupancyGrid` 按世界坐标重采样到图层内部代价地图。
- 通过 `updateWithMax` 与主代价地图做最大值融合，可与 `stvl_voxel_layer`、`inflation_layer` 等图层叠加。
- 支持 `reset`（可清空图层数据），未收到地形数据前不产生任何代价。

## 数据转换规则

| 地形地图值 (`int8`) | 代价地图值 |
| --- | --- |
| `< 0`（未知） | 跳过，不写入 |
| `0`（自由） | `FREE_SPACE` |
| `1 ~ 99` | 线性映射到 `1 ~ 252` |
| `>= 100` | `LETHAL_OBSTACLE` |

## 坐标要求

地形地图的 `header.frame_id` 必须与 Nav2 主代价地图的 `global_frame` 一致，否则该帧消息会被丢弃并打印警告（本插件不进行坐标变换）。

## 参数

| 参数 | 类型 | 默认值 | 说明 |
| --- | --- | --- | --- |
| `enabled` | bool | `true` | 是否启用该图层 |
| `topic` | string | `/terrain_costmap` | 地形地图话题名（`nav_msgs/OccupancyGrid`） |


## 编译

```bash
colcon build --packages-select terrain_costmap_layer
source install/setup.bash
```
