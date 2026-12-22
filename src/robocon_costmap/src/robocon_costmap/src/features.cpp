#include "robocon_costmap/core.hpp"
#include <cmath>

namespace rc {
double step(const Points& pts, const Plane& p) {
  // 两个观测点作差，截距抵消。仅沿共边格比较，单位 m。
  double result = 0;
  for (const auto& q : pts) if (q.adjacent)
    result = std::max(result, std::abs(q.z - p[0]*q.x - p[1]*q.y));
  return result;
}

double slope(const Plane& p) {
  return std::atan(std::hypot(p[0], p[1])) * 180. / std::acos(-1.);
}

double roughness(const Points& pts, const Plane& p) {
  // 垂直残差投到单位法向，再按全部 N 个样本取 RMS，单位 m。
  const double norm = std::hypot(p[0], p[1], 1.);
  double sum = 0;
  for (const auto& q : pts) {
    double dist = (q.z - p[0]*q.x - p[1]*q.y - p[2]) / norm;
    sum += dist * dist;
  }
  return std::sqrt(sum / pts.size());
}
}  // namespace rc
