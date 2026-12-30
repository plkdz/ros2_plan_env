// 通过实际里程计、点云和占据查询复测固定世界高度与滚动边界。
#include <plan_env/grid_map.h>
#include <pcl_conversions/pcl_conversions.h>

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

namespace {
using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Odometry = nav_msgs::msg::Odometry;

void checkInvalidHeights(double floor_height, double ceiling_height, const std::string& parameter)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"grid_map/resolution", 0.25},
      {"grid_map/rolling_map_size_x", 2.0}, {"grid_map/rolling_map_size_y", 2.0},
      {"grid_map/rolling_map_size_z", 2.0},
      {"grid_map/use_virtual_fixed_floor", true}, {"grid_map/virtual_fixed_floor_height", floor_height},
      {"grid_map/use_virtual_fixed_ceiling", true}, {"grid_map/virtual_fixed_ceiling_height", ceiling_height}});
  auto node = rclcpp::Node::make_shared("check_fixed_heights", options);
  GridMap map;
  try
  {
    map.initMap(node);
  }
  catch (const std::invalid_argument& error)
  {
    if (std::string(error.what()).find(parameter) == std::string::npos) throw;
    return;
  }
  throw std::runtime_error("未拒绝非法高度参数 " + parameter);
}

struct BoundarySwitches
{
  bool floor;
  bool ceiling;
};

void checkBoundaries(const std::string& name, BoundarySwitches fixed, BoundarySwitches rolling,
                     bool whole_voxel = true)
{
  const auto check = [&](bool condition, const char* failure) {
    if (!condition) throw std::runtime_error(name + ": " + failure);
  };
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"grid_map/resolution", 0.25},
      {"grid_map/rolling_map_size_x", 10.0}, {"grid_map/rolling_map_size_y", 10.1},
      {"grid_map/rolling_map_size_z", 8.0}, {"grid_map/use_whole_voxel_rolling", whole_voxel},
      {"grid_map/local_update_half_range_x", 1.5}, {"grid_map/local_update_half_range_y", 1.5},
      {"grid_map/local_update_half_range_z", 0.5},
      {"grid_map/xy_obstacle_inflation_meters", 0.0}, {"grid_map/z_obstacle_inflation_meters", 0.26},
      {"grid_map/min_published_z_meters", -2.5}, {"grid_map/max_published_z_meters", 2.5}});
  // 默认用例不传任何边界参数。两类边界可单独开启，也可叠加。
  if (fixed.floor || fixed.ceiling)
  {
    options.append_parameter_override("grid_map/use_virtual_fixed_floor", fixed.floor);
    options.append_parameter_override("grid_map/virtual_fixed_floor_height", -1.33);
    options.append_parameter_override("grid_map/use_virtual_fixed_ceiling", fixed.ceiling);
    options.append_parameter_override("grid_map/virtual_fixed_ceiling_height", 1.17);
  }
  if (rolling.floor) options.append_parameter_override("grid_map/use_virtual_rolling_floor", true);
  if (rolling.ceiling) options.append_parameter_override("grid_map/use_virtual_rolling_ceiling", true);

  const std::string ns = "/check_fixed_boundaries_" + std::to_string(getpid()) + "/" + name;
  auto node = rclcpp::Node::make_shared("map", ns, options);
  GridMap map;
  map.initMap(node);
  // 窗口在初始化时已经确定。滚动边界要等首帧点云提供局部水平范围。
  check(map.getInflatedOccupancy({0.0, 0.0, -3.875}) == fixed.floor &&
        map.getInflatedOccupancy({0.0, 0.0, 3.875}) == fixed.ceiling, "首帧前应仅有固定边界");
  auto odom_pub = node->create_publisher<Odometry>("grid_map/odom", 1);
  auto cloud_pub = node->create_publisher<Cloud>("grid_map/cloud", 1);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto update = [&](double height, double expected_bottom) {
    Odometry odometry;
    odometry.header.frame_id = "world";
    odometry.pose.pose.position.z = height;
    pcl::PointCloud<pcl::PointXYZ> points;
    points.push_back(pcl::PointXYZ(1.0f, 0.0f, static_cast<float>(height)));
    Cloud cloud;
    pcl::toROSMsg(points, cloud);
    cloud.header.frame_id = "world";
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    do
    {
      odom_pub->publish(odometry);
      executor.spin_some();
      cloud_pub->publish(cloud);
      executor.spin_some();
      check(std::chrono::steady_clock::now() < deadline, "等待滚动窗口更新超时");
      std::this_thread::sleep_for(10ms);
    } while (!map.hasUpdatedLocalMap() ||
             std::abs(map.getRollingMapMinBoundary().z() - expected_bottom) > 1e-9);

    // 窗口到位后再用 volatile 订阅，避免升降前已发布的旧帧参与本次核对。
    Cloud::ConstSharedPtr published;
    auto subscription = node->create_subscription<Cloud>(
        "grid_map/occupancy_inflate", 1, [&](Cloud::ConstSharedPtr message) { published = message; });
    while (!published)
    {
      executor.spin_once(50ms);
      check(std::chrono::steady_clock::now() < deadline, "等待新窗口的膨胀点云超时");
    }
    pcl::PointCloud<pcl::PointXYZ> visible;
    pcl::fromROSMsg(*published, visible);
    bool lower = false, upper = false;
    for (const auto& point : visible)
    {
      check(point.z >= -2.5 && point.z <= 2.5, "发布点超出配置的高度范围");
      check(map.getInflatedOccupancy({point.x, point.y, point.z}) == 1, "发布点回查不是占据格");
      if (point.x != 4.625f || point.y != 4.825f) continue;
      lower |= point.z < 0;
      upper |= point.z > 0;
    }
    check(lower == fixed.floor && upper == fixed.ceiling, "蓝框远侧固定禁飞区的发布与查询不一致");
  };

  update(0.0, -4.0);
  // x=4.5 在蓝框内、局部清空区外。按 0.25 m 落格，0.26 m 向上取整膨胀两层。
  const auto occupied = [&](double z) { return map.getInflatedOccupancy({4.5, 0.0, z}); };
  check(occupied(-0.76) == fixed.floor && occupied(-0.74) == 0, "地板向上膨胀层数错误");
  check(occupied(0.51) == fixed.ceiling && occupied(0.49) == 0, "天花板向下膨胀层数错误");
  check(occupied(-3.875) == fixed.floor && occupied(3.875) == fixed.ceiling, "固定禁飞区缺失或滚动面范围扩大");
  check(occupied(4.1) == -1 && occupied(-4.1) == -1 &&
        map.getInflatedOccupancy({5.1, 0.0, -2.0}) == -1, "蓝框外应返回 -1");
  check(map.getInflatedOccupancy({1.0, 0.0, 0.0}) == 1, "原有点云障碍丢失");
  check(map.getInflatedOccupancy({0.0, 0.0, -3.875}) == (fixed.floor || rolling.floor) &&
        map.getInflatedOccupancy({0.0, 0.0, 3.875}) == (fixed.ceiling || rolling.ceiling),
        "局部范围内地板或天花板开关未独立生效");

  // Y 末格只覆盖 [4.95, 5.05) m，格心 5.075 m 已越界。不能因发布裁剪而漏掉图内部分。
  check(map.getInflatedOccupancy({4.625, 5.0, -2.0}) == fixed.floor &&
        map.getInflatedOccupancy({4.625, 5.0, 2.0}) == fixed.ceiling &&
        map.getInflatedOccupancy({4.625, 5.075, 2.0}) == -1, "Y 末格的图内外判定错误");

  if (!fixed.floor || !fixed.ceiling) return;
  // 升降后 z=0 会复用旧地板或旧天花板的数组槽。连续模式的格线还会多移动 0.09 m。
  update(1.09, whole_voxel ? -3.0 : -2.91);
  check(occupied(0.0) == 0 && occupied(-0.70) == !whole_voxel, "上移后残留旧地板或落格错误");
  update(-1.09, whole_voxel ? -5.0 : -5.09);
  check(occupied(0.0) == 0 && occupied(0.60) == whole_voxel, "下移后残留旧天花板或落格错误");
  // 固定平面移出蓝框后，只有伸入窗口的膨胀层仍占据。
  update(3.0, -1.0);
  check(occupied(-0.875) == 1 && occupied(-0.625) == 0, "窗外地板应只覆盖最底层");
  update(-3.0, -7.0);
  check(occupied(0.625) == 1 && occupied(0.375) == 0, "窗外天花板应覆盖最高两层");
}
}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    checkInvalidHeights(std::numeric_limits<double>::quiet_NaN(), 1.0, "grid_map/virtual_fixed_floor_height");
    checkInvalidHeights(0.0, std::numeric_limits<double>::infinity(), "grid_map/virtual_fixed_ceiling_height");
    checkInvalidHeights(1.0, 1.0, "grid_map/virtual_fixed_floor_height");
    checkInvalidHeights(1.0, -1.0, "grid_map/virtual_fixed_floor_height");

    constexpr BoundarySwitches neither{false, false}, both{true, true};
    constexpr BoundarySwitches floor_only{true, false}, ceiling_only{false, true};
    checkBoundaries("defaults", neither, neither);
    checkBoundaries("rolling_floor", neither, floor_only);
    checkBoundaries("rolling_ceiling", neither, ceiling_only);
    checkBoundaries("fixed_floor", floor_only, neither);
    checkBoundaries("fixed_ceiling", ceiling_only, neither);
    checkBoundaries("fixed_floor_with_rolling", floor_only, both);
    checkBoundaries("fixed_ceiling_with_rolling", ceiling_only, both);
    checkBoundaries("both", both, neither);
    checkBoundaries("continuous", both, neither, false);
  }
  catch (const std::exception& error)
  {
    std::cerr << error.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  std::cout << "固定地板、天花板、滚动边界和膨胀点云复测通过。" << std::endl;
  return 0;
}
