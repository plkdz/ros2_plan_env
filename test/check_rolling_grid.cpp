#include <plan_env/voxel_grid_geometry.h>

#include <iostream>
#include <stdexcept>

namespace {
void check(bool condition, const char* failure)
{
  if (!condition) throw std::runtime_error(failure);
}
}  // namespace

int main()
{
  using Eigen::Vector3d;
  using Eigen::Vector3i;

  const double resolution = 0.18;
  const Vector3d size(20.0, 20.0, 8.0);
  const Vector3d origin = -0.5 * size;
  VoxelGridGeometry geometry;
  geometry.initializeFromMapSize(origin, size, resolution);

  // x=-1 恰在格线上。若每次用移动后的下界重新落格，平移 3 格和 4 格会得到不同的世界格号。
  const Vector3d point(-1.0, -6.436, 1.158);
  Vector3i initial_index;
  Vector3d initial_center;
  check(geometry.positionToIndexIfInMap(point, initial_index), "初始点越界");
  check(geometry.indexToPositionIfInMap(initial_index, initial_center), "初始索引越界");

  auto check_window = [&](const Vector3d& position, const Vector3i& offset) {
    geometry.moveWindowInWholeVoxels(position);
    const Vector3d lower = origin + offset.cast<double>() * resolution;
    check(geometry.getMinBoundary().isApprox(lower), "窗口下界没有按最近整格移动");
    check(geometry.getMaxBoundary().isApprox(lower + size), "窗口尺寸变化");
    Vector3i index;
    Vector3d center;
    check(geometry.positionToIndexIfInMap(point, index) && index + offset == initial_index,
          "同一世界点在滚动后换格");
    check(geometry.indexToPositionIfInMap(index, center) && center == initial_center,
          "滚动后体素中心漂移");
  };
  check_window({0.08, -0.08, 0.0}, {0, 0, 0});
  check_window({0.10, -0.10, 0.09}, {1, -1, 1});
  check_window({0.54, 0.0, -0.09}, {3, 0, -1});
  check_window({0.72, 0.0, 0.0}, {4, 0, 0});
  check_window({-1.960, -7.764, 1.022}, {-11, -43, 6});
  check_window({-1.960, -7.744, 1.022}, {-11, -43, 6});
  check_window({-1.960, -7.784, 1.022}, {-11, -43, 6});
  check_window({-1.960, -7.584, 1.022}, {-11, -42, 6});
  check_window({-1.960, -7.944, 1.022}, {-11, -44, 6});
  check_window({0.0, 0.0, 0.0}, {0, 0, 0});

  // 连续滚动时直接指定下界，体素中心应同步平移，不保留整格偏移。
  geometry.moveWindowInWholeVoxels({1.0, -2.0, 3.0});
  const Vector3d displacement(0.01, -0.02, 0.03);
  geometry.setMapBoundariesFromMinBoundary(origin + displacement);
  Vector3d center;
  geometry.indexToPositionUnchecked(initial_index, center);
  check(center.isApprox(initial_center + displacement), "连续滚动没有跟随指定下界");

  // 重新初始化独立搜索窗口时，不能继承上个窗口的偏移。
  geometry.moveWindowInWholeVoxels({1.0, -2.0, 3.0});
  geometry.initializeFromVoxelCounts(point, {10, 10, 10}, resolution);
  geometry.indexToPositionUnchecked(Vector3i::Zero(), center);
  check(center.isApprox(point + Vector3d::Constant(0.5 * resolution)), "重新初始化后格线基准错误");
  std::cout << "滚动窗口边界、固定世界格线和重新初始化检查通过。" << std::endl;
  return 0;
}
