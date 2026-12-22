#pragma once
#include "robocon_costmap/core.hpp"
#include <grid_map_msgs/msg/grid_map.hpp>
#include <memory>
#include "robocon_costmap/cost_adapter.hpp"
namespace rc {
using Msg = grid_map_msgs::msg::GridMap;
std::unique_ptr<Msg> process(const Msg&, const std::string&, const Params&, Stats&, double&, Costs* costs = nullptr);
}
