#include "robocon_costmap/core.hpp"
#include <cmath>
#include <numeric>
#include <stdexcept>

namespace rc {
void Params::validate() const {
  if (!std::isfinite(radius) || radius <= 0) throw std::invalid_argument("invalid radius_m");
  for (double s : half) if (!std::isfinite(s) || s <= 0)
    throw std::invalid_argument("half_points must be positive and finite");
  for (double w : weight) if (!std::isfinite(w) || w < 0)
    throw std::invalid_argument("weights must be nonnegative and finite");
  double sum = std::accumulate(weight.begin(), weight.end(), 0.);
  if (!std::isfinite(sum) || sum <= 0) throw std::invalid_argument("invalid weight sum");
}

double score(double x, double half) {
  const double t = x/half;
  return 1. / (1. + t*t);
}

double fuse(const Triple& scores, const Triple& weights) {
  // 即使权重为零也要求该项已知。合法零分保留。
  double value = 0, sum = 0;
  for (int k = 0; k < 3; ++k) {
    if (!std::isfinite(scores[k])) return std::numeric_limits<double>::quiet_NaN();
    value += weights[k]*scores[k];
    sum += weights[k];
  }
  return value/sum;
}
}  // namespace rc
