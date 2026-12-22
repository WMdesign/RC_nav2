#include "robocon_costmap/core.hpp"
#include <Eigen/QR>
#include <cmath>
#include <stdexcept>

namespace rc {
bool fit(const Points& points, Plane& p) {
  Eigen::MatrixXd a(points.size(), 3);
  Eigen::VectorXd z(points.size());
  for (size_t k = 0; k < points.size(); ++k) {
    const auto& q = points[k];
    a.row(k) << q.x, q.y, 1.;
    z(k) = q.z;
  }
  // 列主元 QR 避免形成正规方程。单行、单列等退化窗口不能确定平面。
  auto qr = a.colPivHouseholderQr();
  if (qr.rank() != 3) return false;
  p = qr.solve(z);
  return p.allFinite();
}

Stats compute(const grid_map::Matrix& z, double r, const Params& params,
              std::array<grid_map::Matrix, 8>& out) {
  params.validate();
  const double radius = params.radius;
  if (!std::isfinite(r) || r <= 0 || radius < r)
    throw std::invalid_argument("radius_m must cover one cell at input resolution");
  const int nx = z.rows(), ny = z.cols();
  out[0] = z;
  for (size_t k = 1; k < out.size(); ++k)
    out[k].setConstant(nx, ny, std::numeric_limits<float>::quiet_NaN());
  // 只为几何上可能存在的偏移建表。圆周允许浮点舍入误差。
  const int n = static_cast<int>(std::min<double>(std::max(nx, ny), std::ceil(radius / r)));
  std::vector<grid_map::Index> disk;
  for (int u = -std::min(n,nx-1); u <= std::min(n,nx-1); ++u)
    for (int v = -std::min(n,ny-1); v <= std::min(n,ny-1); ++v)
      if (std::hypot(u, v) * r <= radius * (1. + 1e-12)) disk.emplace_back(u, v);

  Stats stats;
  Points pts;
  pts.reserve(disk.size());
  for (int j = 0; j < ny; ++j) for (int i = 0; i < nx; ++i) {
    const double center = z(i,j);
    if (!std::isfinite(center)) { ++stats.center; continue; }
    pts.clear();
    bool missing = false;
    for (const auto& d : disk) {
      const int x = i+d[0], y = j+d[1];
      if (x < 0 || x >= nx || y < 0 || y >= ny) continue;
      if (!std::isfinite(z(x,y))) { missing = true; break; }
      // 默认 GridMap 索引沿世界 -X/-Y 递增。相对高度减轻大基准值的影响。
      pts.push_back({-d[0]*r, -d[1]*r, z(x,y)-center, d.abs().sum() == 1});
    }
    if (missing) { ++stats.window; continue; }
    if (pts.size() < 4) { ++stats.few; continue; }
    Plane plane;
    if (!fit(pts, plane)) { ++stats.rank; continue; }
    const Triple features{step(pts,plane), slope(plane), roughness(pts,plane)};
    Triple scores;
    for (int k = 0; k < 3; ++k) {
      out[k+1](i,j) = features[k];
      scores[k] = score(features[k], params.half[k]);
      out[k+4](i,j) = scores[k];
    }
    out[7](i,j) = fuse(scores, params.weight);
    ++stats.valid;
  }
  return stats;
}
}  // namespace rc
