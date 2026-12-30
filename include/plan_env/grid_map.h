#ifndef GRID_MAP_H_
#define GRID_MAP_H_

#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <memory>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <visualization_msgs/msg/marker_array.hpp>
#include <vector>

#include <plan_env/occupancy_grid.h>

struct MapGeometryParameters
{
  bool use_whole_voxel_rolling_; // 开启时窗口按整格移动，关闭时窗口中心连续跟随传感器。
  Eigen::Vector3d local_update_half_range_meters_; // 局部更新范围的半边长，单位为米。
  std::string frame_id_; // 地图点云发布和输入点云期望使用的坐标系名称。
};

struct InflationParameters
{
  double xy_obstacle_inflation_meters_; // 水平 x/y 方向障碍膨胀尺寸，单位为米。
  double z_obstacle_inflation_meters_; // 垂直 z 方向障碍膨胀尺寸，单位为米。
};

struct VirtualRollingBoundaryParameters
{
  bool use_virtual_rolling_floor_; // 是否将滚动地图最低 z 体素标记为占据。
  bool use_virtual_rolling_ceiling_; // 是否将滚动地图最高 z 体素标记为占据。
};

struct VirtualFixedBoundaryParameters
{
  bool use_virtual_fixed_floor_;     ///< 是否在世界坐标系下设置固定地板。
  double virtual_fixed_floor_height_; ///< 地板表面的世界系 Z 坐标 (m)，未计入膨胀。
  bool use_virtual_fixed_ceiling_;    ///< 是否在世界坐标系下设置固定天花板。
  double virtual_fixed_ceiling_height_; ///< 天花板表面的世界系 Z 坐标 (m)，未计入膨胀。
};

struct OccupancyMapPublishingParameters
{
  double min_published_z_meters_; // 发布膨胀占据点云时允许输出的最小 z 坐标，单位为米。
  double max_published_z_meters_; // 发布膨胀占据点云时允许输出的最大 z 坐标，单位为米。
};

struct MappingParameters
{
  MapGeometryParameters map_; // 地图几何和局部更新半范围配置。
  InflationParameters inflation_; // 障碍物膨胀配置。
  VirtualRollingBoundaryParameters virtual_rolling_boundaries_; // 滚动地图虚拟地板和天花板配置。
  VirtualFixedBoundaryParameters virtual_fixed_boundaries_; // 世界系固定地板和天花板配置。
  OccupancyMapPublishingParameters publishing_; // 膨胀占据点云发布配置。
};

struct SensorPoseState
{
  Eigen::Vector3d sensor_position_; // 当前点云传感器在地图坐标系下的位置，单位为米。
};

struct MappingStatus
{
  bool has_updated_local_bounds_; // 是否已经有可用于发布的本轮局部地图边界。
  bool has_odometry_; // 是否已经收到至少一帧里程计。
  bool has_point_cloud_; // 是否已经收到至少一帧点云。
};

struct LocalUpdateBounds
{
  Eigen::Vector3i min_voxel_index_; // 本轮更新区域的最小体素索引。
  Eigen::Vector3i max_voxel_index_; // 本轮更新区域的最大体素索引。
};

struct PointCloudRuntimeState
{
  std::vector<pcl::PointCloud<pcl::PointXYZ>> recent_point_clouds_; // 最近若干帧点云缓存。
};

struct MappingData
{
  SensorPoseState sensor_pose_; // 当前传感器位姿相关运行时状态。
  MappingStatus mapping_status_; // 建图输入和局部边界更新状态。
  LocalUpdateBounds local_bounds_; // 最近一次有效更新覆盖的局部体素边界。
  PointCloudRuntimeState point_cloud_state_; // 点云缓存和合并相关运行时状态。
};

class GridMap
{
public:
  /**
   * @brief 构造空 GridMap 对象。
   * @note 不初始化 ROS 接口、地图几何或占据层；必须先调用 initMap()。
   */
  GridMap() = default;

  /**
   * @brief 析构 GridMap 对象。
   * @note ROS 订阅器、发布器、定时器和智能指针成员按默认析构流程释放。
   */
  ~GridMap() = default;

  /**
   * @brief 从 ROS 参数读取点云建图参数并初始化地图、二值占据层、订阅器、发布器和定时器。
   * @param node 输入 ROS2 节点；读取 grid_map 命名空间参数，并创建点云、里程计、可视化 topic 接口。
   * @note 写入 mapping_parameters_、runtime_state_、voxel_grid_geometry_、raw_binary_occupancy_layer_
   * 和 binary_inflation_layer_，按初始窗口设置固定边界层索引。
   */
  void initMap(const rclcpp::Node::SharedPtr &node);

  /**
   * @brief 查询世界坐标对应体素的膨胀占据状态。
   * @param position 输入查询点的世界坐标，单位为米。
   * @return 1 表示膨胀占据，0 表示空闲，-1 表示越界。
   * @note 先检查滚动地图范围，再合并固定高度占据和 binary_inflation_layer_ 的占据结果。
   */
  int getInflatedOccupancy(const Eigen::Vector3d &position) const;

  /**
   * @brief 查询世界坐标所在体素的中心世界坐标。
   * @param position 输入查询点的世界坐标，单位为米。
   * @param voxel_center 输出该查询点所在体素的中心世界坐标，仅在返回 true 时有效。
   * @return position 位于当前滚动体素地图内时返回 true，否则返回 false。
   * @note 读取 voxel_grid_geometry_ 中的坐标和索引转换状态。
   */
  bool positionToVoxelCenterIfInMap(const Eigen::Vector3d &position,
                                    Eigen::Vector3d &voxel_center) const;

  /**
   * @brief 获取体素地图分辨率。
   * @return 单个体素边长，单位为米。
   * @note 读取 voxel_grid_geometry_ 中的 resolution。
   */
  double getResolution() const;

  /**
   * @brief 获取滚动体素地图在 x/y/z 三个方向上的体素数量。
   * @return 地图体素数量，只读引用。
   * @note 读取 voxel_grid_geometry_ 中的 voxel_num。
   */
  const Eigen::Vector3i& getVoxelNum() const;

  /**
   * @brief 获取滚动体素地图在 x/y/z 三个方向上的物理尺寸。
   * @return 地图物理尺寸，只读引用，单位为米。
   * @note 读取 voxel_grid_geometry_ 中的 map_size。
   */
  const Eigen::Vector3d& getRollingMapSize() const;

  /**
   * @brief 获取当前滚动体素地图的最小世界坐标边界。
   * @return 当前地图最小边界，只读引用，单位为米。
   * @note 读取 voxel_grid_geometry_ 中的 min_boundary。
   */
  const Eigen::Vector3d& getRollingMapMinBoundary() const;

  /**
   * @brief 获取当前滚动体素地图的最大世界坐标边界。
   * @return 当前地图最大边界，只读引用，单位为米。
   * @note 读取 voxel_grid_geometry_ 中的 max_boundary。
   */
  const Eigen::Vector3d& getRollingMapMaxBoundary() const;

  /**
   * @brief 判断当前局部膨胀占据地图是否已经完成过一次有效更新。
   * @return 已收到里程计、点云，并完成过局部地图边界更新时返回 true。
   * @note 读取 runtime_state_.mapping_status_。
   */
  bool hasUpdatedLocalMap() const;

  /**
   * @brief 判断世界坐标点是否位于当前局部更新半范围方框内。
   * @param point 输入世界坐标点，单位为米。
   * @return 已收到里程计且点相对当前传感器位置位于 local_update_half_range 内时返回 true。
   * @note 读取 runtime_state_.sensor_pose_ 和 mapping_parameters_.map_。
   */
  bool isPointWithinCurrentLocalUpdateRange(const Eigen::Vector3d &point) const;

  typedef std::shared_ptr<GridMap> Ptr;

  // 保证包含固定大小 Eigen 成员的 GridMap 在堆上分配时满足 Eigen 内存对齐要求。
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  /**
   * @brief 清空指定世界坐标区域内的二值占据缓存。
   * @param min_position 输入清空区域的世界坐标最小角点，单位为米。
   * @param max_position 输入清空区域的世界坐标最大角点，单位为米。
   * @note 读取 voxel_grid_geometry_ 的当前地图几何。
   * @note 修改 raw_binary_occupancy_layer_ 和 binary_inflation_layer_ 对应区域。
   */
  void clearBinaryOccupancyRegion(const Eigen::Vector3d &min_position,
                                  const Eigen::Vector3d &max_position);

  /**
   * @brief 接收里程计输入并更新当前传感器位置状态。
   * @param odometry 输入里程计消息，pose.position 被用作当前传感器位置。
   * @note 修改 runtime_state_.sensor_pose_.sensor_position_ 和 runtime_state_.mapping_status_.has_odometry_。
   */
  void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &odometry);

  /**
   * @brief 将当前点云加入最近帧缓存，并输出最近帧合并点云。
   * @param current_point_cloud_message 输入当前点云消息。
   * @param merged_point_cloud 输出最近帧缓存合并后的点云。
   * @note 修改 runtime_state_.point_cloud_state_.recent_point_clouds_。
  */
  void mergeRecentPointClouds(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &current_point_cloud_message,
                              pcl::PointCloud<pcl::PointXYZ> &merged_point_cloud);

  /**
   * @brief 判断点云路线当前是否具备更新二值占据地图的条件。
   * @param merged_point_cloud 输入最近帧缓存合并后的点云。
   * @return 可以更新返回 true，否则返回 false。
   * @note 读取 runtime_state_.mapping_status_ 和 runtime_state_.sensor_pose_。
   */
  bool isPointCloudUpdateReady(const pcl::PointCloud<pcl::PointXYZ> &merged_point_cloud) const;

  /**
   * @brief 按配置移动地图窗口，以传感器实测位置为中心清空局部占据数据。
   * @note 读取传感器位置和滚动窗口配置。
   * @note 更新 voxel_grid_geometry_，清空局部原始占据和膨胀占据。
   */
  void preparePointCloudLocalMap();

  /**
   * @brief 判断点云点坐标是否为有限数值。
   * @param point 输入 PCL 点。
   * @return xyz 坐标均为有限数值返回 true，否则返回 false。
   */
  bool isFinitePointCloudPoint(const pcl::PointXYZ &point) const;

  /**
   * @brief 判断点云点相对传感器的位置是否位于局部更新半范围内。范围外的点云哪怕是累帧的历史点云也会被删除。
   * @param point_offset 输入点相对当前传感器位置的偏移量，单位为米。
   * @return 在局部更新范围内返回 true，否则返回 false。
   * @note 读取 mapping_parameters_.map_.local_update_half_range_meters_。
   */
  bool isPointWithinLocalUpdateHalfRange(const Eigen::Vector3d &point_offset) const;

  /**
   * @brief 从合并点云中收集去重后的原始占据体素，并写入原始二值占据层。
   * @param merged_point_cloud 输入最近帧缓存合并后的点云。
   * @param raw_occupied_voxel_indices 输出去重后的原始占据体素索引集合。
   * @note 读取 runtime_state_.sensor_pose_、mapping_parameters_.map_ 和 voxel_grid_geometry_。
   * @note 修改 raw_binary_occupancy_layer_。
   */
  void collectUniqueRawOccupiedVoxelsFromPointCloud(
      const pcl::PointCloud<pcl::PointXYZ> &merged_point_cloud,
      std::vector<Eigen::Vector3i> &raw_occupied_voxel_indices);

  /**
   * @brief 根据地图分辨率和 Z 向膨胀距离计算点云和固定边界共用的膨胀格数。
   * @return 膨胀距离除以分辨率后向上取整的格数。
   */
  int verticalInflationSteps() const;

  /**
   * @brief 对去重后的原始占据体素进行膨胀，并写入膨胀二值占据层。
   * @param raw_occupied_voxel_indices 输入去重后的原始占据体素索引集合。
   * @param min_position 输出本轮膨胀体素覆盖区域的最小世界坐标。
   * @param max_position 输出本轮膨胀体素覆盖区域的最大世界坐标。
   * @note 读取 mapping_parameters_.inflation_、mapping_parameters_.map_ 和 voxel_grid_geometry_。
   * @note 修改 binary_inflation_layer_。
   */
  void inflateRawOccupiedVoxels(const std::vector<Eigen::Vector3i> &raw_occupied_voxel_indices,
                                Eigen::Vector3d &min_position,
                                Eigen::Vector3d &max_position);

  /**
   * @brief 使用合并后的点云更新原始二值占据层和膨胀二值占据层。
   * @param merged_point_cloud 输入最近帧缓存合并后的点云。
   * @param min_position 输出本轮膨胀点云覆盖区域的最小世界坐标。
   * @param max_position 输出本轮膨胀点云覆盖区域的最大世界坐标。
   * @note 读取 runtime_state_.sensor_pose_、mapping_parameters_ 和 voxel_grid_geometry_。
   * @note 修改 raw_binary_occupancy_layer_ 和 binary_inflation_layer_。
   */
  void updateBinaryOccupancyFromPointCloud(const pcl::PointCloud<pcl::PointXYZ> &merged_point_cloud,
                                           Eigen::Vector3d &min_position,
                                           Eigen::Vector3d &max_position);

  /**
   * @brief 根据本轮点云覆盖区域更新局部体素边界。
   * @param min_position 输入本轮覆盖区域的最小世界坐标。
   * @param max_position 输入本轮覆盖区域的最大世界坐标。
   * @note 读取 runtime_state_.sensor_pose_、mapping_parameters_.map_ 和 voxel_grid_geometry_。
   * @note 修改 runtime_state_.local_bounds_。
   */
  void updatePointCloudLocalBounds(const Eigen::Vector3d &min_position,
                                   const Eigen::Vector3d &max_position);

  // 四种边界独立开关。滚动边界写局部体素，固定边界记录整层范围，避免窗口升降后残留旧障碍。
  /**
   * @brief 将滚动地板加入膨胀占据，覆盖窗口最底层的局部水平范围。
   * @note 开启时按 runtime_state_.local_bounds_ 写入 binary_inflation_layer_。
   */
  void addVirtualRollingFloorToInflatedOccupancy();

  /**
   * @brief 将滚动天花板加入膨胀占据，覆盖窗口最顶层的局部水平范围。
   * @note 开启时按 runtime_state_.local_bounds_ 写入 binary_inflation_layer_。
   */
  void addVirtualRollingCeilingToInflatedOccupancy();

  /**
   * @brief 将固定地板加入膨胀占据，覆盖向上膨胀后的边界层及以下各层。
   * @note 开启时按地板高度、窗口格线和 Z 向膨胀距离更新 fixed_floor_top_index_。
   */
  void addVirtualFixedFloorToInflatedOccupancy();

  /**
   * @brief 将固定天花板加入膨胀占据，覆盖向下膨胀后的边界层及以上各层。
   * @note 开启时按天花板高度、窗口格线和 Z 向膨胀距离更新 fixed_ceiling_bottom_index_。
   */
  void addVirtualFixedCeilingToInflatedOccupancy();

  /**
   * @brief 将指定层在本轮局部水平范围内的体素标为占据。
   * @param z_index 当前窗口的 Z 层索引。
   * @note 在 updatePointCloudLocalBounds() 确定范围后调用，写入 binary_inflation_layer_。
   */
  void markLocalLayerOccupied(int z_index);

  /**
   * @brief 按当前窗口的格线将固定表面高度换算为膨胀后的层索引。
   * @param surface_height 表面的世界系 Z 坐标 (m)。
   * @param layer_offset 膨胀格数，向上为正，向下为负。
   * @return 相对窗口底层的占据边界索引，允许落在窗口外。
   */
  int inflatedFixedBoundaryLayer(double surface_height, int layer_offset) const;

  /**
   * @brief 检查整层是否被固定地板或天花板占据。
   * @param z_index 当前窗口内的 Z 层索引。
   * @return 位于任一固定边界的占据范围内时为 true。
   */
  bool isFixedBoundaryLayer(int z_index) const
  {
    return z_index <= fixed_floor_top_index_ || z_index >= fixed_ceiling_bottom_index_;
  }

  /**
   * @brief 接收点云输入并直接更新原始二值占据层和膨胀占据层。
   * @param current_point_cloud_message 输入点云消息，点坐标应与地图 frame 一致。
   * @note 读取地图、膨胀和两类虚拟边界配置，以及传感器位置和建图状态。
   * @note 更新点云缓存。点云和里程计可用时，更新滚动窗口、固定边界层索引、
   * 局部发布范围、原始占据层、膨胀占据层和建图状态。
   */
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &current_point_cloud_message);

  /**
   * @brief 发布膨胀后的二值占据地图点云。
   * @note 输入来自 runtime_state_.local_bounds_、mapping_parameters_.map_、mapping_parameters_.publishing_、
   * voxel_grid_geometry_、固定边界层索引和 binary_inflation_layer_。
   * @note 输出到 inflated_occupancy_map_publisher_ 对应 ROS topic；无订阅者时直接返回。
   */
  void publishInflatedOccupancyMap();

  /**
   * @brief 发布滚动地图边界和局部更新范围边界。
   * @note 输入来自 runtime_state_.sensor_pose_、mapping_parameters_.map_ 和 voxel_grid_geometry_。
   * @note 输出到 map_boundary_marker_publisher_。
   */
  void publishMapBoundaryMarkers();

  /**
   * @brief 定时发布膨胀占据地图和地图边界可视化。
   * @note 读取 runtime_state_、mapping_parameters_、voxel_grid_geometry_ 和 binary_inflation_layer_。
   * @note 输出到 inflated_occupancy_map_publisher_ 和 map_boundary_marker_publisher_。
   */
  void visualizationCallback();

  MappingParameters mapping_parameters_; // GridMap 初始化后固定使用的建图参数集合。
  MappingData runtime_state_; // GridMap 回调运行期间持续更新的建图状态集合。
  VoxelGridGeometry voxel_grid_geometry_; // 滚动体素地图的几何、边界、索引和地址转换对象。
  int fixed_floor_top_index_{-1};     ///< 含膨胀的地板最高占据层。关闭时为 -1。
  int fixed_ceiling_bottom_index_{};  ///< 含膨胀的天花板最低占据层。关闭时为窗口总层数。
  BinaryOccupancyLayer raw_binary_occupancy_layer_; // 点云直接写入的原始未膨胀二值占据层。
  BinaryInflationLayer binary_inflation_layer_; // 由原始占据层膨胀得到、供规划查询的二值占据层。

  rclcpp::Node::SharedPtr node_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr independent_cloud_subscriber_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr independent_odometry_subscriber_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr inflated_occupancy_map_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr map_boundary_marker_publisher_;
  rclcpp::TimerBase::SharedPtr visualization_timer_;
};

#endif // GRID_MAP_H_
