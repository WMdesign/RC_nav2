#pragma once
#include <cstdint>
#include <vector>
#include <string>
#include <cstddef>

namespace rc::r07 {
using Cells = std::vector<uint8_t>;
struct Grid {
  int w, h;
  double res, x, y; // 左下外边界，内部一律按 y*w+x 排列
  std::string frame;
  size_t size() const;
};
struct Options {
  double radius = .30, decay = 6.;
  double hard_radius=0, hard_decay=6.;
  bool independent_boundary=false;
  double boundary_radius=.30, boundary_decay=15.;
  int64_t boundary_max=100;
  void validate(double inscribed=0) const;
  uint8_t boundaryCost(double line_distance, double inscribed) const;
};
struct Result {
  std::vector<double> terrain_distance, obstacle_distance;
  Cells soft, hard, cost, boundary_soft, obstacle_soft;
  std::vector<double> boundary_distance, hard_distance;
  size_t covered = 0, unknown = 0;
  double terrain_ms, soft_ms, obstacle_ms, fusion_ms, total_ms;
};
struct Engine {
  Result run(const Grid&, const Cells& terrain, const Cells& mask, double inscribed,
             Options options = {}, const Cells& boundary = {},
             const std::vector<double>& line_distance = {});
 private:
  struct Offset { int x, y; double weight; };
  int w_ = 0, h_ = 0;
  double res_ = 0;
  Options cached_;
  std::vector<Offset> disk_;
  void prepare(const Grid&, Options);
};
int8_t display(uint8_t c);
struct Point { double x,y; };
using Polygon = std::vector<Point>;
struct Object {
  std::string id;
  Point center{};
  double radius = 0;
  Polygon vertices;
};
struct Field {
  Grid grid;
  std::vector<Object> objects;
  double inscribed;
  std::string source;
  Polygon boundary;
};
Polygon outwardBoundary(const Field& reference, double offset);
double inscribedRadius(const Polygon&);
Field loadField(const std::string& path);
struct Raster {
  Cells mask;
  Cells boundary;
  std::vector<double> line_distance;
  std::vector<std::vector<size_t>> hits;
};
Raster rasterize(const Grid&, const Field&, bool measure_line=false);
}
