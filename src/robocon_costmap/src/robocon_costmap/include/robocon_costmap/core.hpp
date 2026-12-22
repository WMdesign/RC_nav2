#pragma once
#include <grid_map_core/grid_map_core.hpp>
#include <array>
#include <vector>

namespace rc {
using Triple = std::array<double, 3>;  // 顺序始终为高差、坡度、粗糙度
struct Params {
  double radius = 0.10;
  Triple half{0.15, 30., 0.05};
  Triple weight{0.4, 0.3, 0.3};
  void validate() const;
};
inline constexpr std::array<const char*, 8> layers{
  "terrain_elevation", "step_height", "slope_deg", "roughness",
  "traversability_step", "traversability_slope", "traversability_roughness",
  "traversability"};
struct Stats {
  size_t center = 0, window = 0, few = 0, rank = 0, valid = 0;
};
struct Sample { double x, y, z; bool adjacent; };
using Points = std::vector<Sample>;
using Plane = Eigen::Vector3d;
bool fit(const Points&, Plane&);
double step(const Points&, const Plane&);
double slope(const Plane&);
double roughness(const Points&, const Plane&);
double score(double x, double half);
double fuse(const Triple& scores, const Triple& weights);
// 直接使用 GridMap 库的矩阵，源矩阵已展开，输出数组按 layers 排列。
Stats compute(const grid_map::Matrix&, double resolution, const Params&,
              std::array<grid_map::Matrix, 8>&);
}  // namespace rc
