#pragma once
#include "robocon_costmap/adapter.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rc::crop {
// 对称裁剪。先展开逻辑起点，不能把保留区的两端当成相邻格。
inline void check(size_t w, size_t h, size_t n, size_t count) {
  if (!w || !h || w*h!=count || n>(std::min(w,h)-1)/2)
    throw std::invalid_argument("invalid crop or layer size");
}

inline void apply(Msg& m, size_t n) {
  if (!n) return;
  if (m.data.empty() || m.layers.size()!=m.data.size())
    throw std::invalid_argument("missing crop layer");
  const auto& dim=m.data.front().layout.dim;
  if (dim.size()!=2) throw std::invalid_argument("invalid crop dimensions");
  const size_t w=dim[1].size, h=dim[0].size;
  check(w,h,n,m.data.front().data.size());
  const size_t x0=m.outer_start_index, y0=m.inner_start_index;
  if (x0>=w || y0>=h) throw std::invalid_argument("bad circular start");
  const size_t W=w-2*n,H=h-2*n;
  for (auto& a:m.data) {
    auto& d=a.layout.dim;
    if (d.size()!=2 || d[1].size!=w || d[0].size!=h || a.layout.data_offset ||
        a.data.size()!=w*h || d[0].label!="column_index" || d[1].label!="row_index")
      throw std::invalid_argument("inconsistent crop layer");
    std::vector<float> out(W*H);
    for (size_t y=0;y<H;++y) {
      // 列主序，+X/+Y 端为第一格。按行拆分跨循环尾部的拷贝。
      const size_t row=((y+n+y0)%h)*w, x=(x0+n)%w, first=std::min(w-x,W);
      auto dst=std::copy_n(a.data.begin()+row+x,first,out.begin()+y*W);
      std::copy_n(a.data.begin()+row,W-first,dst);
    }
    a.data.swap(out);
    d[0].size=H; d[0].stride=W*H; d[1].size=d[1].stride=W;
  }
  m.outer_start_index=m.inner_start_index=0;
  m.info.length_x=W*m.info.resolution;
  m.info.length_y=H*m.info.resolution; // 中心和姿态原样保留
}

inline void apply(Display& m, size_t n, double resolution) {
  if (!n) return;
  auto& g=m.info;
  const size_t w=g.width,h=g.height;
  check(w,h,n,m.data.size());
  const size_t W=w-2*n,H=h-2*n;
  std::vector<int8_t> out(W*H);
  for (size_t y=0;y<H;++y)
    std::copy_n(m.data.begin()+(y+n)*w+n,W,out.begin()+y*W);
  m.data.swap(out);
  g.width=W; g.height=H;
  // OccupancyGrid 从左下角量起，用 GridMap 双精度分辨率避免 float 累积误差。
  const auto& q=g.origin.orientation;
  const double c=1-2*q.z*q.z,s=2*q.w*q.z;
  g.origin.position.x+=n*resolution*(c-s);
  g.origin.position.y+=n*resolution*(s+c);
}

// 用于读取已发布的显示格，越界、未知和两类硬码均不可通行。
inline bool passable(const Display& m, int x, int y) {
  if (x<0 || y<0 || unsigned(x)>=m.info.width || unsigned(y)>=m.info.height) return false;
  const size_t i=size_t(y)*m.info.width+x;
  return i<m.data.size() && m.data[i]>=0 && m.data[i]<99;
}
}
