#pragma once
#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <memory>

namespace rc {
using Display = nav_msgs::msg::OccupancyGrid;

struct Costs {
  std::unique_ptr<grid_map_msgs::msg::GridMap> raw;
  Display view;
  size_t missing = 0;
  size_t abnormal = 0;
  double ms = 0;
};

Costs makeCosts(const grid_map::GridMap& map);
}
