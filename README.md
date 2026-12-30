# plan_env

`plan_env` 根据里程计和点云更新局部滚动占据地图，提供障碍膨胀、占据查询和边界显示。
默认采用[整格滚动](#滚动地图与局部更新区)，地图窗口随传感器移动，世界坐标系中的格线保持固定。

## 文件结构

```text
include/plan_env/
  voxel_grid_geometry.h        体素地图几何、边界、索引和地址转换
  binary_occupancy_layer.h     原始未膨胀二值占据层
  binary_inflation_layer.h     膨胀后二值占据层
  occupancy_grid.h             占据地图基础组件聚合头文件
  grid_map.h                   ROS 建图入口和 planner 查询接口

src/
  voxel_grid_geometry.cpp
  binary_occupancy_layer.cpp
  binary_inflation_layer.cpp
  grid_map.cpp
```

## 核心组件

### VoxelGridGeometry

`VoxelGridGeometry` 保存地图尺寸、分辨率、最小边界、最大边界和体素数量。它只处理几何关系，不保存占据数据。

主要接口：

- `initializeFromMapSize(map_min_boundary, map_size, resolution)`
  按物理尺寸初始化地图几何，各轴体素数向上取整。
- `initializeFromVoxelCounts(map_min_boundary, voxel_counts, resolution)`
  按体素数量初始化地图几何，适用于网格数量已知的局部搜索窗口。
- `setMapBoundariesFromMinBoundary(map_min_boundary)`：重设格线基准和上下界，清零窗口偏移。
- `moveWindowInWholeVoxels(center_position)`：保持格线不动，按整格平移窗口，
  使窗口中心尽量靠近指定的世界坐标。调用方负责更新窗口内的占据数据。
- `positionToIndexUnchecked(position, index)`：世界坐标转体素索引，不检查坐标是否在地图内。
- `indexToPositionUnchecked(index, position)`：体素索引转体素中心世界坐标，不检查索引是否在地图内。
- `addressUnchecked(index)` / `addressUnchecked(x, y, z)`：三维索引转一维 buffer 地址，不检查索引是否在地图内。
- `positionToIndexIfInMap(position, index)`：仅当世界坐标在地图内时转换为体素索引。
- `indexToPositionIfInMap(index, position)`：仅当体素索引在地图内时转换为体素中心世界坐标。
- `addressIfInMap(index, buffer_address)`：仅当体素索引在地图内时转换为一维 buffer 地址。
- `clampedIndex(index)`：把索引裁剪到地图范围内。
- `isInMap(position/index)`：判断世界坐标或索引是否在地图内；世界坐标版本会把 NaN/inf 这类非有限坐标直接判为地图外。

### BinaryOccupancyLayer

`BinaryOccupancyLayer` 保存原始、未膨胀的二值障碍物。点云输入会先写入这个层，再生成膨胀层。

主要接口：

- `initialize(grid_geometry)`：绑定共享地图几何，并初始化 buffer。
- `clearRegion(min_position, max_position, padding)`：清空指定世界坐标区域。
- `setRawOccupied(position)`：把世界坐标所在体素设为原始占据。
- `setRawOccupancy(buffer_index, occupancy_value)`：按一维地址设置原始占据值。
- `getRawOccupancy(buffer_index/position)`：查询原始二值占据，越界返回 `-1`。
- `isRawOccupied(index)`：按体素索引判断是否为原始占据。

### BinaryInflationLayer

`BinaryInflationLayer` 保存点云膨胀结果和滚动边界。
查询时用 `GridMap::getInflatedOccupancy()` 取得包含[固定高度边界](#固定高度与滚动边界)的结果。

主要接口：

- `initialize(grid_geometry)`：绑定共享地图几何，并初始化膨胀 buffer。
- `clearRegion(min_position, max_position, padding)`：清空指定世界坐标区域的膨胀占据。
- `setInflatedOccupied(position)`：把世界坐标所在体素设为膨胀占据。
- `setInflatedOccupancy(buffer_index, occupancy_value)`：按一维地址设置膨胀占据值。
- `getInflatedOccupancy(buffer_index/position)`：查询膨胀占据，越界返回 `-1`。
- `isInflatedOccupied(index)`：按体素索引判断是否膨胀占据。
- `inflatePoint(center_index, inflation_step, inflated_indices)`：生成统一步数的立方体膨胀索引。
- `inflatePoint()` 的四参数重载用 `xy_inflation_step` 和 `z_inflation_step`
  分别指定水平和竖直膨胀步数，生成长方体内的体素索引。

## GridMap

`GridMap` 是 ROS 侧入口。它持有配置参数、运行时状态、地图几何和两个二值占据层：

```cpp
MappingParameters mapping_parameters_;
MappingData runtime_state_;
VoxelGridGeometry voxel_grid_geometry_;
BinaryOccupancyLayer raw_binary_occupancy_layer_;
BinaryInflationLayer binary_inflation_layer_;
```

外部主要使用的 C++ 接口：

- `initMap(node)`：读取 ROS 参数，初始化地图、占据层、订阅器、发布器和定时器。
- `getInflatedOccupancy(position)` 合并固定高度边界和膨胀层的占据结果。
  占据返回 `1`，空闲返回 `0`，地图外返回 `-1`。
- `positionToVoxelCenterIfInMap(position, voxel_center)`：当世界坐标位于当前滚动地图内时，返回该点所在体素的中心世界坐标。
- `getResolution()`：获取体素分辨率。
- `getVoxelNum()`：获取滚动地图 buffer 在 x/y/z 方向上的体素数量。
- `getRollingMapSize()`：获取滚动地图 buffer 在 x/y/z 方向上的物理尺寸。
- `getRollingMapMinBoundary()`：获取当前滚动地图最小世界坐标边界。
- `getRollingMapMaxBoundary()`：获取当前滚动地图最大世界坐标边界。
- `hasUpdatedLocalMap()` 判断是否收到里程计和点云，并完成过一次局部地图边界更新。
  需要查询地图时先检查此项，单独收到点云无法保证膨胀层已经就绪。
- `isPointWithinCurrentLocalUpdateRange(point)` 判断世界坐标点是否落在局部更新区内。
  范围由当前传感器位置与 `grid_map/local_update_half_range_*` 决定。
  未收到里程计时返回 `false`。

阅读 `grid_map.h` 时，先看公开的初始化与查询接口，再看私有的回调、更新和发布函数。
文件末尾列出了这些函数共用的配置与运行时状态。

## 点云建图路线

输入是已经在地图坐标系下的点云和里程计：

1. `odometryCallback()` 更新当前传感器位置。
2. `pointCloudCallback()` 接收 `grid_map/cloud` 点云。
3. `mergeRecentPointClouds()` 缓存并合并最近若干帧点云。
4. `preparePointCloudLocalMap()` 移动滚动窗口，以传感器实测位置为中心清空局部占据数据。
5. `collectUniqueRawOccupiedVoxelsFromPointCloud()` 过滤非有限点、近机点和局部更新区外的点，
   再按体素索引去重。历史点和当前帧的点使用同一套过滤条件。
6. `inflateRawOccupiedVoxels()` 对原始占据体素执行 xy/z 分离膨胀。
7. `updatePointCloudLocalBounds()` 更新本轮局部发布边界。
8. 依次添加滚动地板、滚动天花板、固定地板和固定天花板。
   每个入口先检查[对应开关](#固定高度与滚动边界)。
   滚动边界在本轮局部水平范围内标记窗口最底层或最顶层。
   固定边界按世界高度更新整个窗口的占据层范围。

可视化定时器独立发布两类数据。

- `publishInflatedOccupancyMap()` 发布膨胀占据点云。
- `publishMapBoundaryMarkers()` 发布滚动窗口和局部更新区的边框。

## ROS 接口

### 订阅

- `grid_map/cloud`：点云输入，点坐标应与 `grid_map/frame_id` 一致。
- `grid_map/odom`：里程计输入，`pose.position` 被用作当前传感器位置。

### 发布

- `grid_map/occupancy_inflate` 显示膨胀占据点云。固定边界覆盖整个滚动窗口的水平范围，
  点云障碍和滚动边界只在本轮局部发布范围内显示。
- `grid_map/boundary_markers` 发布 `visualization_msgs::msg::MarkerArray`，
  包含两个 `LINE_LIST` 边框。
  - `rolling_map_size` 是滚动窗口边界，收到首帧有效点云前显示初始边界。
  - `local_update_half_range` 是以最新传感器位置为中心的局部更新区。

## 关键参数

地图几何：

- `grid_map/resolution` 为体素边长（m）。
- `grid_map/use_whole_voxel_rolling`：启动时选择[滚动方式](#滚动地图与局部更新区)，默认开启。
- `grid_map/rolling_map_size_x`：滚动地图 x 方向全边长，单位为米。
- `grid_map/rolling_map_size_y`：滚动地图 y 方向全边长，单位为米。
- `grid_map/rolling_map_size_z`：滚动地图 z 方向全边长，单位为米。
- `grid_map/local_update_half_range_x`：以当前传感器位置为中心的局部更新 x 方向半边长，单位为米。
- `grid_map/local_update_half_range_y`：以当前传感器位置为中心的局部更新 y 方向半边长，单位为米。
- `grid_map/local_update_half_range_z`：以当前传感器位置为中心的局部更新 z 方向半边长，单位为米。
- `grid_map/frame_id`

障碍膨胀：

- `grid_map/xy_obstacle_inflation_meters`：x/y 方向膨胀尺寸，单位为米。
- `grid_map/z_obstacle_inflation_meters`：z 方向膨胀尺寸，单位为米。

膨胀占据点云发布：

- `grid_map/min_published_z_meters` 和 `grid_map/max_published_z_meters`
  分别指定膨胀占据点云的发布高度下限和上限（m）。显示裁剪不影响占据查询。

### 固定高度与滚动边界

需要限定世界系中的飞行高度时，使用固定边界。两个开关默认关闭，可分别启用。

下表中的参数均以 `grid_map/` 为前缀。表面高度是 `grid_map/frame_id` 中的 Z 坐标。

| 边界 | 开关 | 表面高度（m） |
| --- | --- | --- |
| 地板 | `use_virtual_fixed_floor` | `virtual_fixed_floor_height` |
| 天花板 | `use_virtual_fixed_ceiling` | `virtual_fixed_ceiling_height` |

启用的表面高度必须有限。两面同时启用时，地板须低于天花板。
地板所在层及以下各层、天花板所在层及以上各层均算占据。
地板向上、天花板向下再膨胀若干层，层数与点云相同，
由 `grid_map/z_obstacle_inflation_meters` 除以 `grid_map/resolution` 后向上取整。
两侧膨胀区相接或重叠时，中间没有空闲层。

固定边界不依赖点云能否看到表面。窗口移动时，`GridMap` 用同一世界高度重新计算表面所在层。
在连续滚动模式下，格线移动会改变表面在格内的位置。窗口外仍返回 `-1`。

若只想标记滚动窗口的最底层或最顶层，用 `grid_map/use_virtual_rolling_floor`
或 `grid_map/use_virtual_rolling_ceiling`。这两层随窗口升降，只覆盖本轮局部发布范围的
水平投影。两类边界可以同时启用，任一边界占据的格子都算占据。

## 滚动地图与局部更新区

**蓝框**表示地图可查询的范围，三轴全长由 `grid_map/rolling_map_size_*` 决定。
启动参数 `grid_map/use_whole_voxel_rolling` 控制蓝框移动方式。
下表中的传感器位置取自本次有效点云更新时已收到的最新里程计。

| 开关 | 蓝框中心 | 静止障碍点在世界系中的格子 |
| --- | --- | --- |
| `true` | 按整格移动，每轴距传感器最多半格 | 格线固定，点始终落在同一个格子里 |
| `false` | 与传感器位置重合 | 格线随传感器移动，点可能换格 |

整格模式以初始地图下界为格线基准。初始地图以世界原点为中心，各轴下界为负半长。
将传感器相对初始中心的位移除以 `grid_map/resolution`，逐轴取最近整数，
恰好半格时向远离初始中心的方向取整。查点时先按固定基准算格号，
再减去窗口的整格偏移，得到数组索引。

**橙框**决定哪些点参与本轮建图。两种模式都以传感器实测位置为中心，
各轴半长为 `grid_map/local_update_half_range_*`。即使蓝框未移动，
有效点云仍会触发局部清空、落格和膨胀。点云缓存、近机过滤或可见范围变化时，
同一格的占据状态仍可能改变。

## 设计注意事项

- `VoxelGridGeometry` 是共享几何对象，两个占据层内部保存的是指向它的指针。调用方必须保证几何对象生命周期长于占据层。
- 局部搜索窗口可以单独使用 `VoxelGridGeometry`。即使两个窗口的体素数和分辨率一样，
  它们的中心和覆盖范围也可以不同。
- `getVoxelNum()` 给出各轴体素数，`getResolution()` 给出体素边长。
  若窗口边长不是体素边长的整数倍，靠近上界的最外层体素只有一部分在蓝框内。
- 用 `getRollingMapMinBoundary()` 和 `getRollingMapMaxBoundary()` 读取蓝框的实际世界坐标边界。
  用 `isPointWithinCurrentLocalUpdateRange(point)` 判断点是否在橙框内。
- `getInflatedOccupancy(position)` 返回 `1` 表示膨胀占据，`0` 表示空闲。
  坐标超出蓝框或含非有限分量时返回 `-1`。调用方应区分地图外和图内空闲。
- 目标点可以在橙框外。若需要检查整条路径的占据情况，应同时核对路径是否在蓝框内。
  即使起终点都在蓝框内，绕障路径也可能离开蓝框。
- 对齐到相同格线的两个窗口，边界仍可能不同。使用独立搜索窗口时，
  除了检查地图覆盖范围，还要检查端点在搜索窗口中是否有足够的邻格。
- 在节点中创建 `GridMap` 并调用 `initMap(node)` 即可接入点云和里程计。
  该节点直接查询自身的地图，无需另起独立建图节点。
- 只对目标点做空闲检查，无法保证来自里程计的起点也空闲。
  判断起点是否被膨胀层覆盖时，直接查询起点的世界坐标。
- 当前没有显式 mutex 或双 buffer。默认单线程 ROS spin 下回调顺序执行；如果未来使用多线程回调，需要重新审查地图清空、写入和查询之间的一致性。

## 作者与致谢

当前 ROS 2 版本的 `plan_env` 由 plkdz 重新设计和重写，主要实现包括 `GridMap`、
`VoxelGridGeometry`、`BinaryOccupancyLayer` 和 `BinaryInflationLayer`。

本包最早参考 EGO-Planner 中 `plan_env` 模块的规划侧地图接口语义，
用于提供局部体素地图、膨胀占据查询和 ESDF-free 局部规划所需的地图访问能力。
感谢 EGO-Planner 原始作者 Xin Zhou、Zhepei Wang、Hongkai Ye、Chao Xu、Fei Gao
对该类局部规划框架和开源实现的贡献。

## License

本项目使用 GPL-3.0-only 许可证，详见 [LICENSE](LICENSE)。
