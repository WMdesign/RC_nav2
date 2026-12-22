#include "robocon_costmap/cost_adapter.hpp"
#include "robocon_costmap/cost.hpp"
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <chrono>
#include <limits>

namespace rc {
Costs makeCosts(const grid_map::GridMap& map) {
  const auto begin = std::chrono::steady_clock::now();
  if (!map.exists("traversability"))
    throw std::invalid_argument("missing traversability");
  const auto& scores = map["traversability"];
  const auto size = map.getSize();
  const auto start = map.getStartIndex();
  const double r = map.getResolution();
  const grid_map::Position origin = map.getPosition() - 0.5 * map.getLength().matrix();
  if ((size <= 0).any() || (start < 0).any() || (start >= size).any() ||
      scores.rows() != size.x() || scores.cols() != size.y() ||
      !origin.allFinite() || !(r > 0 && r <= std::numeric_limits<float>::max()) ||
      static_cast<float>(r) == 0)
    throw std::invalid_argument("invalid cost grid geometry");

  Costs result;
  auto& view = result.view;
  view.info.width = size.x();
  view.info.height = size.y();
  view.info.resolution = static_cast<float>(r);
  view.info.origin.position.x = origin.x();
  view.info.origin.position.y = origin.y();
  view.info.origin.orientation.w = 1.0;
  view.data.resize(static_cast<size_t>(size.x()) * size.y());

  grid_map::GridMap raw;
  raw.setGeometry(map.getLength(), r, map.getPosition());
  raw.setStartIndex(start);
  raw.setFrameId(map.getFrameId());
  raw.setTimestamp(map.getTimestamp());
  // -1 不在原始编码内，作为本帧尚未写入的标记。
  raw.add("terrain_cost", -1.f);
  auto& costs = raw["terrain_cost"];
  for (int y = 0; y < size.y(); ++y) {
    for (int x = 0; x < size.x(); ++x) {
      const grid_map::Position pos = origin + r * grid_map::Position(x + .5, y + .5);
      grid_map::Index i;
      // getIndex 同时处理轴反向和循环起点。遍历 N 个格心且禁止重复，即覆盖全部 N 格。
      if (!pos.allFinite() || !map.getIndex(pos, i) || costs(i.x(), i.y()) != -1.f)
        throw std::invalid_argument("invalid or duplicate grid cell at world center");
      const auto cell = terrainCost(scores(i.x(), i.y()));
      costs(i.x(), i.y()) = cell.raw;
      view.data[static_cast<size_t>(y) * size.x() + x] = cell.display;
      if (cell.abnormal) ++result.abnormal;
      else if (cell.raw == unknown_cost) ++result.missing;
    }
  }
  result.raw = grid_map::GridMapRosConverter::toMessage(raw);
  view.header = result.raw->header;
  view.info.map_load_time = view.header.stamp;
  result.ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - begin).count();
  return result;
}
}
