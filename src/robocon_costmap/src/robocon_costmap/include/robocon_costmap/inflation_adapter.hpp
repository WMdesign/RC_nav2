#pragma once
#include "robocon_costmap/adapter.hpp"
#include "robocon_costmap/inflation.hpp"

namespace rc::r07 {
struct Frame {
  Cells terrain;
  Raster raster;
  Result values;
  Msg raw,debug;
  Display view;
};
Frame convert(const Msg&,const Field&,Engine&,Options,bool debug);
}
