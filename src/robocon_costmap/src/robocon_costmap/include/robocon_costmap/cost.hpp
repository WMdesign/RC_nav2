#pragma once
#include <cstdint>
#include <cmath>

namespace rc {
constexpr uint8_t unknown_cost = 255;

struct CostCell {
  uint8_t raw;
  int8_t display;
  bool abnormal;  // NaN 属于常规缺测，只有无穷和越界需要告警。
};

inline CostCell terrainCost(double t) {
  if (!std::isfinite(t) || t < 0.0 || t > 1.0)
    return {unknown_cost, -1, !std::isnan(t)};
  // 两次独立量化。非负数恰好半整数时，lround 向上取整。
  const auto c = static_cast<uint8_t>(std::lround(252.0 * (1.0 - t)));
  return {c, static_cast<int8_t>(std::lround(99.0 * c / 252.0)), false};
}
}
