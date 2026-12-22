#include "robocon_costmap/inflation_adapter.hpp"
#include <cmath>
#include <stdexcept>

namespace rc::r07 {
Frame convert(const Msg& in,const Field& field,Engine& engine,Options params,bool debug) {
  if (in.layers.size()!=1 || in.layers.front()!="terrain_cost" || in.data.size()!=1)
    throw std::invalid_argument("expected single terrain_cost layer");
  auto& a=in.data[0];
  auto& d=a.layout.dim;
  auto& info=in.info;
  auto& p=info.pose.position;
  auto& q=info.pose.orientation;
  if (!(p.z==0 && q.x==0 && q.y==0 && q.z==0 && std::abs(q.w)==1))
    throw std::invalid_argument("unsupported R07 pose");
  if (d.size()!=2 || d[0].label!="column_index" || d[1].label!="row_index" ||
      d[1].size<=in.outer_start_index || d[0].size<=in.inner_start_index ||
      d[1].size>INT32_MAX || d[0].size>INT32_MAX || a.layout.data_offset ||
      d[0].stride!=a.data.size() || d[1].stride!=d[1].size)
    throw std::invalid_argument("invalid R07 layout or circular start");
  Grid g{int(d[1].size),int(d[0].size),info.resolution,
         p.x-info.length_x*.5,p.y-info.length_y*.5,in.header.frame_id};
  const size_t n=g.size();
  if (n!=a.data.size() || std::abs(info.length_x/g.res-g.w)>1e-6 ||
      std::abs(info.length_y/g.res-g.h)>1e-6 || !std::isfinite(float(g.res)) || float(g.res)==0)
    throw std::invalid_argument("invalid R07 layer size/resolution");

  // 右上角格对应循环起点，沿世界 +X、+Y 均要反向，再加起点取模。
  auto index=[&](size_t i) {
    auto u=(g.w-1-i%g.w+in.outer_start_index)%g.w;
    auto v=(g.h-1-i/g.w+in.inner_start_index)%g.h;
    return u+v*g.w;
  };
  Frame out;
  out.terrain.resize(n);
  for (size_t i=0;i<n;++i) {
    float t=a.data[index(i)];
    if (t!=255 && !(std::isfinite(t) && t>=0 && t<=252 && t==std::floor(t)))
      throw std::invalid_argument("invalid terrain_cost at "+std::to_string(i)+": "+std::to_string(t));
    out.terrain[i]=uint8_t(t);
  }
  out.raster=rasterize(g,field,params.independent_boundary);
  auto& z=out.values;
  z=engine.run(g,out.terrain,out.raster.mask,field.inscribed,params,out.raster.boundary,
               out.raster.line_distance);
  auto init=[&](Msg& m) {
    m.info=in.info; m.header=in.header;
    m.outer_start_index=in.outer_start_index;
    m.inner_start_index=in.inner_start_index;
    // 距离无穷仅表示无源，不纳入 basic_layers 有效性判定。
    m.basic_layers={"global_costmap"};
  };
  auto add=[&](Msg& m,const char* name,const auto& data) {
    m.layers.emplace_back(name);
    auto& dst=m.data.emplace_back();
    dst.layout=a.layout;
    dst.data.resize(n);
    for (size_t i=0;i<n;++i) dst.data[index(i)]=float(data[i]);
  };
  init(out.raw);
  add(out.raw,"global_costmap",z.cost);
  if (debug) {
    auto& m=out.debug;
    init(m);
    add(m,"terrain_cost",out.terrain);
    add(m,"terrain_distance",z.terrain_distance);
    add(m,"soft_inflation",z.soft);
    add(m,"obstacle_mask",out.raster.mask);
    add(m,"obstacle_distance",z.obstacle_distance);
    add(m,"hard_inflation",z.hard);
    if (!z.obstacle_soft.empty()) {
      add(m,"terrain_soft_inflation",z.soft);
      add(m,"obstacle_soft_inflation",z.obstacle_soft);
    }
    if (!out.raster.boundary.empty()) {
      add(m,"boundary_mask",out.raster.boundary);
      add(m,"boundary_distance",z.boundary_distance);
      if (params.independent_boundary) add(m,"boundary_line_distance",out.raster.line_distance);
      add(m,"hard_distance",z.hard_distance);
      add(m,"boundary_soft_inflation",z.boundary_soft);
    }
    add(m,"global_costmap",z.cost);
  }
  auto& v=out.view;
  v.header=in.header;
  v.info.map_load_time=in.header.stamp;
  v.info.width=g.w; v.info.height=g.h; v.info.resolution=g.res;
  v.info.origin.position.x=g.x; v.info.origin.position.y=g.y;
  v.info.origin.orientation.w=1;
  v.data.resize(n);
  for (size_t i=0;i<n;++i) v.data[i]=display(z.cost[i]);
  return out;
}
}
