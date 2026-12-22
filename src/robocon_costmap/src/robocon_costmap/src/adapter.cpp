#include "robocon_costmap/adapter.hpp"
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <chrono>
#include <set>

namespace rc {
static void check(const Msg& msg, const std::string& name) {
  const auto& g = msg.info;
  const auto& q = g.pose.orientation;
  const auto& p = g.pose.position;
  if (!(q.x == 0 && q.y == 0 && q.z == 0 && std::abs(q.w) == 1 && p.z == 0))
    throw std::invalid_argument("unsupported GridMap pose, require identity and z=0");
  const double r = g.resolution;
  const double nx = std::round(g.length_x/r), ny = std::round(g.length_y/r);
  if (!(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(r) && r > 0 &&
        nx > msg.outer_start_index && ny > msg.inner_start_index &&
        nx*ny <= INT32_MAX && std::abs(g.length_x/r-nx) < 1e-6 &&
        std::abs(g.length_y/r-ny) < 1e-6))
    throw std::invalid_argument("invalid geometry or circular index");
  std::set<std::string> names(msg.layers.begin(), msg.layers.end());
  if (names.size() != msg.layers.size() || msg.layers.size() != msg.data.size())
    throw std::invalid_argument("duplicate layers or missing data");
  if (!names.count(name)) {
    std::string why = "missing " + name + ", available:";
    for (const auto& s : msg.layers) why += " " + s;
    throw std::invalid_argument(why);
  }
  for (auto s : layers) if (names.count(s))
    throw std::invalid_argument(std::string("reserved layer: ") + s);
  for (const auto& a : msg.data) {
    const auto& d = a.layout.dim;
    // Humble 转换器按列主序读取连续内存。先检查尺寸，避免畸形帧越界。
    if (d.size()!=2 || d[0].label!="column_index" || d[1].label!="row_index" ||
        d[0].size!=ny || d[1].size!=nx || a.data.size()!=nx*ny || a.layout.data_offset)
      throw std::invalid_argument("expected contiguous column-major GridMap");
  }
}

std::unique_ptr<Msg> process(const Msg& msg, const std::string& name, const Params& params,
                             Stats& stats, double& ms, Costs* costs) {
  check(msg,name);
  grid_map::GridMap map;
  if (!grid_map::GridMapRosConverter::fromMessage(msg,map))
    throw std::invalid_argument("GridMap conversion failed");
  // 展开所有层后再按世界边界截断，物理缓冲区首尾不构成邻接关系。
  map.convertToDefaultStartIndex();
  std::array<grid_map::Matrix,8> out;
  const auto t = std::chrono::steady_clock::now();
  stats = compute(map[name],map.getResolution(),params,out);
  ms = std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t).count();
  for (size_t k = 0; k < layers.size(); ++k) map.add(layers[k],out[k]);
  map.setBasicLayers({"terrain_elevation"});
  if (costs) {
    *costs = makeCosts(map);
    costs->raw->header = costs->view.header = msg.header;
    costs->view.info.map_load_time = msg.header.stamp;
    costs->raw->info = msg.info;
  }
  auto result = grid_map::GridMapRosConverter::toMessage(map);
  result->header = msg.header;
  result->info = msg.info;
  return result;
}
}
