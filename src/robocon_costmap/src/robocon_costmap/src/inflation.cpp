#include "robocon_costmap/inflation.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace rc::r07 {
using Clock = std::chrono::steady_clock;
static double elapsed(Clock::time_point t) {
  return std::chrono::duration<double,std::milli>(Clock::now()-t).count();
}
size_t Grid::size() const {
  if (w<=0 || h<=0 || int64_t(w)*h>INT32_MAX || !std::isfinite(res) || res<=0 ||
      !std::isfinite(x) || !std::isfinite(y) || frame.empty() ||
      !std::isfinite(x+w*res) || !std::isfinite(y+h*res))
    throw std::invalid_argument("invalid R07 geometry");
  return size_t(w)*h;
}
uint8_t Options::boundaryCost(double d,double r) const {
  // R 从场地线量起，正值取最近整数，恰好半整数时向上。硬区由调用处的旧 EDT 判断。
  if (d<=0 || d>=boundary_radius) return 0;
  return uint8_t(std::lround(boundary_max*std::exp(-boundary_decay*std::max(0.,d-r))));
}
void Options::validate(double inscribed) const {
  if (independent_boundary && (!std::isfinite(boundary_radius) || boundary_radius<=inscribed ||
      !std::isfinite(boundary_decay) || boundary_decay<=0 || boundary_max<1 || boundary_max>252))
    throw std::invalid_argument("invalid boundary soft options: R > r, k > 0, max in [1,252]");
  if (!std::isfinite(hard_radius) || !std::isfinite(hard_decay) || hard_radius<0 || hard_decay<0)
    throw std::invalid_argument("invalid hard inflation options");
  if (!std::isfinite(radius) || !std::isfinite(decay) || radius<0 || decay<0)
    throw std::invalid_argument("soft_radius_m and soft_decay_per_m must be finite and nonnegative");
}

// 精确平方欧氏变换。先按行做一维最小化，再按列做。
// 一维问题是 min_i(f[i]+(x-i)^2)，维护抛物线下包络及生效区间左端点。
// 正无穷不参与交点计算，空行或空列维持正无穷。
static std::vector<double> edt(const Grid& g, const Cells& seeds) {
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> d(g.size(),inf);
  bool any = false;
  for (size_t i=0;i<d.size();++i)
    if (seeds[i] && seeds[i]!=255) { d[i]=0; any=true; }
  if (!any) return d;
  int len=std::max(g.w,g.h);
  std::vector<double> f(len), left(len);
  std::vector<int> site(len);
  auto line = [&](int start,int stride,int n) {
    int top=-1;
    for (int i=0;i<n;++i) {
      f[i]=d[start+i*stride];
      if (!std::isfinite(f[i])) continue;
      double s=-inf;
      while (top>=0) {
        int j=site[top];
        s=((f[i]-f[j])/(i-j)+double(i)+j)*.5;
        if (s>left[top]) break;
        --top;
      }
      site[++top]=i;
      left[top]=top==0 ? -inf : s;
    }
    if (top<0) return;
    int k=0;
    for (int i=0;i<n;++i) {
      while (k<top && left[k+1]<=i) ++k;
      double dx=i-site[k];
      d[start+i*stride]=f[site[k]]+dx*dx;
    }
  };
  for (int y=0;y<g.h;++y) line(y*g.w,1,g.w);
  for (int x=0;x<g.w;++x) line(x,g.w,g.h);
  for (auto& v:d) v=std::sqrt(v)*g.res;
  return d;
}

// 允许乘法末位误差，例如 6*0.05 比 0.30 多一个 ULP。
static bool inside(double d,double r) {
  return std::isfinite(d) && (d<=r || (r>0 && d<=std::nextafter(r,INFINITY)));
}
void Engine::prepare(const Grid& g,Options p) {
  if (g.w==w_ && g.h==h_ && g.res==res_ && p.radius==cached_.radius &&
      p.decay==cached_.decay) return;
  std::vector<Offset> disk;
  auto limit=[&](int n) {return int(std::min(double(n-1),std::ceil(p.radius/g.res)));};
  int dx=limit(g.w), dy=limit(g.h);
  for (int y=-dy;y<=dy;++y) for (int x=-dx;x<=dx;++x) {
    double d=g.res*std::hypot(x,y);
    if (inside(d,p.radius)) disk.push_back({x,y,std::exp(-p.decay*d)});
  }
  disk_.swap(disk);
  w_=g.w; h_=g.h; res_=g.res; cached_=p;
}

Result Engine::run(const Grid& g,const Cells& t,const Cells& mask,double r,Options p,const Cells& boundary,
                   const std::vector<double>& line_distance) {
  auto start=Clock::now();
  size_t n=g.size();
  p.validate(r);
  if (p.independent_boundary && (boundary.empty() || line_distance.size()!=n))
    throw std::invalid_argument("O07 requires boundary mask and line distances");
  if (t.size()!=n || mask.size()!=n || !std::isfinite(r) || r<=0)
    throw std::invalid_argument("invalid R07 size or inscribed radius");
  for (size_t i=0;i<n;++i)
    if (mask[i]>1 || t[i]==253 || t[i]==254)
      throw std::invalid_argument("invalid mask or reserved terrain code");
  if (!boundary.empty() && (boundary.size()!=n || *std::max_element(boundary.begin(),boundary.end())>1))
    throw std::invalid_argument("invalid boundary mask");
  if (p.hard_radius>0 && p.hard_radius<=r)
    throw std::invalid_argument("hard_radius_m must exceed inscribed radius");
  Result a;
  auto tick=Clock::now();
  a.terrain_distance=edt(g,t);
  a.terrain_ms=elapsed(tick);
  tick=Clock::now();
  prepare(g,p);
  a.soft.resize(n);
  if (p.hard_radius>0) {
    // 稀疏地形从源向外散播，直接读取原 T，绝不把本轮已更新的软值再次传播。
    // floor 单调，逐项取整再求 max 与最后统一取整等价。
    a.obstacle_soft.resize(n);
    for (int y=0;y<g.h;++y) for (int x=0;x<g.w;++x) {
      auto c=t[y*g.w+x];
      if (!c || c==255) continue;
      for (const auto& o:disk_) {
        int64_t u=int64_t(x)+o.x,v=int64_t(y)+o.y;
        if (u<0 || u>=g.w || v<0 || v>=g.h) continue;
        auto& dst=a.soft[v*g.w+u];
        dst=std::max(dst,uint8_t(c*o.weight));
      }
    }
  } else for (int y=0;y<g.h;++y) for (int x=0;x<g.w;++x) {
    int i=y*g.w+x;
    // EDT 只排除过远目标。圆盘已精确复核，所有贡献只读本帧 T。
    if (!inside(a.terrain_distance[i],std::nextafter(p.radius,INFINITY))) continue;
    double best=0;
    for (auto o:disk_) {
      int64_t u=int64_t(x)+o.x, v=int64_t(y)+o.y;
      if (u<0 || u>=g.w || v<0 || v>=g.h) continue;
      auto c=t[v*g.w+u];
      if (c!=255) best=std::max(best,c*o.weight);
    }
    a.soft[i]=uint8_t(std::floor(best));
  }
  a.soft_ms=elapsed(tick);
  tick=Clock::now();
  a.obstacle_distance=edt(g,mask);
  if (!boundary.empty()) {
    a.boundary_distance=edt(g,boundary);
    a.boundary_soft.resize(n);
    a.hard_distance.resize(n);
  }
  a.obstacle_ms=elapsed(tick);
  tick=Clock::now();
  a.cost.resize(n); a.hard.resize(n);
  for (size_t i=0;i<n;++i) {
    double d=a.obstacle_distance[i];
    uint8_t soft=a.soft[i];
    // 实体层与地形有效性无关。从内切区外缘开始指数衰减，硬区稍后按优先级覆盖。
    if (p.hard_radius>0 && inside(d,p.hard_radius)) {
      a.obstacle_soft[i]=uint8_t(std::floor(252*std::exp(-p.hard_decay*std::max(0.,d-r))));
      soft=std::max(soft,a.obstacle_soft[i]);
    }
    if (!boundary.empty()) {
      // 到并集的最短距离等于两个最短距离的较小者，省去第三次 EDT。
      double db=a.boundary_distance[i];
      d=a.hard_distance[i]=std::min(d,db);
      // 两种边界软层互斥。只屏蔽边界自己的硬区，实体禁止值仍在融合末端覆盖。
      if (p.independent_boundary) {
        const double line=line_distance[i];
        if (!std::isfinite(line) || line<0 || (line==0)!=bool(boundary[i]))
          throw std::invalid_argument("invalid line distance");
        if (!inside(db,r)) a.boundary_soft[i]=p.boundaryCost(line,r);
      } else if (p.hard_radius>0 && inside(db,p.hard_radius))
        a.boundary_soft[i]=uint8_t(std::floor(252*std::exp(-p.hard_decay*std::max(0.,db-r))));
      soft=std::max(soft,a.boundary_soft[i]);
    }
    auto h=a.hard[i]=d==0?254:(inside(d,r)?253:0);
    // 只有真实硬区能覆盖未知。不能让 255 参与普通最大值。
    a.cost[i]=h?h:(t[i]==255?255:std::max(t[i],soft));
    a.covered+=h && t[i]==255;
    a.unknown+=a.cost[i]==255;
  }
  a.fusion_ms=elapsed(tick);
  a.total_ms=elapsed(start);
  return a;
}
int8_t display(uint8_t c) {
  return c==255?-1:c==254?100:c==253?99:(98*c+126)/252;
}
}
