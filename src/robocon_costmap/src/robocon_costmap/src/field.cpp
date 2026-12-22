#include "robocon_costmap/inflation.hpp"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

namespace rc::r07 {
namespace {
constexpr double eps=1e-12;
void require(bool ok,const std::string& reason) {
  if (!ok) throw std::invalid_argument("R07 field: "+reason);
}
Point point(const YAML::Node& n) {
  require(n.IsSequence() && n.size()==2,"expected XY pair");
  Point p{n[0].as<double>(),n[1].as<double>()};
  require(std::isfinite(p.x) && std::isfinite(p.y),"nonfinite point");
  return p;
}
double cross(Point a,Point b,Point p) {
  return (b.x-a.x)*(p.y-a.y)-(b.y-a.y)*(p.x-a.x);
}
// 每条有向边的其余顶点必须严格同侧，拒绝自交、凹陷及退化边。
Polygon convex(Polygon v) {
  const size_t n=v.size();
  require(n>=3,"polygon too small");
  if (cross(v[0],v[1],v[2])<0) std::reverse(v.begin(),v.end());
  for (size_t i=0;i<n;++i) {
    const auto j=(i+1)%n;
    for (size_t k=0;k<n;++k) if (k!=i && k!=j)
      require(cross(v[i],v[j],v[k])>eps,"invalid convex polygon");
  }
  return v;
}
Polygon polygon(const YAML::Node& n) {
  Polygon v;
  for (auto p:n) v.push_back(point(p));
  return convex(v);
}
}
double inscribedRadius(const Polygon& input) {
  const auto v=convex(input);
  double r=INFINITY;
  for (size_t i=0;i<v.size();++i) {
    auto a=v[i], b=v[(i+1)%v.size()];
    require(cross(a,b,{0,0})>eps,"base_link origin outside or on edge");
    double dx=b.x-a.x,dy=b.y-a.y;
    double t=std::clamp(-(a.x*dx+a.y*dy)/(dx*dx+dy*dy),0.,1.);
    r=std::min(r,std::hypot(a.x+t*dx,a.y+t*dy));
  }
  require(std::isfinite(r) && r>0,"bad inscribed radius");
  return r;
}
Field loadField(const std::string& path) {
  auto doc=YAML::LoadFile(path);
  auto o=point(doc["origin"]);
  Field f{};
  f.grid={doc["width"].as<int>(),doc["height"].as<int>(),doc["resolution"].as<double>(),
          o.x,o.y,doc["frame_id"].as<std::string>()};
  f.grid.size();
  require(doc["units"].as<std::string>()=="m" && doc["world_to_map"].as<std::string>()=="identity",
          "need map coordinates in metres");
  if (doc["boundary"]) f.boundary=polygon(doc["boundary"]);
  auto robot=doc["robot"];
  f.source=robot["source"].as<std::string>("");
  require(robot["frame_id"].as<std::string>()=="base_link" && !f.source.empty(),"robot provenance");
  require(bool(robot["vertices"])!=bool(robot["calibrated_radius_m"]),"choose one robot footprint or radius");
  f.inscribed=robot["vertices"] ? inscribedRadius(polygon(robot["vertices"])) :
      robot["calibrated_radius_m"].as<double>();
  require(std::isfinite(f.inscribed) && f.inscribed>0,"bad robot radius");

  std::set<std::string> expected;
  for (int i=0;i<4;++i) expected.insert("limit_frame_pillar_"+std::to_string(i)+"_collision");
  for (auto name:{"corner","negX1","negX2","negX3","posY1","posY2"})
    expected.insert(std::string("L_pile_")+name+"_collision");
  require(doc["object_count"].as<size_t>()==expected.size(),"object count");
  for (auto n:doc["objects"]) {
    Object a;
    a.id=n["id"].as<std::string>();
    require(expected.erase(a.id)==1,"duplicate or forbidden ID "+a.id);
    if (a.id.find("L_pile_")==0) {
      require(n["type"].as<std::string>()=="circle","expected pile circle");
      a.center=point(n["center"]);
      a.radius=n["radius"].as<double>();
      require(std::isfinite(a.radius) && a.radius>0,"bad pile radius");
    } else {
      require(n["type"].as<std::string>()=="polygon","expected pillar polygon");
      a.vertices=polygon(n["vertices"]);
    }
    f.objects.push_back(a);
  }
  require(expected.empty(),"incomplete field whitelist");
  return f;
}

// 输入始终是文件中的 F0。相邻两条单位外法线各走 d，交点即为 Fd 顶点。
// 用边自身的局部坐标，旋转矩形同样适用。画布和实体都不参与平移。
Polygon outwardBoundary(const Field& reference, double offset) {
  require(std::isfinite(offset) && offset>=0,"invalid outward_offset");
  if (offset==0) return reference.boundary;  // 兼容历史空边界和一般凸多边形
  const auto& g=reference.grid;
  g.size();
  const auto v=convex(reference.boundary);
  require(v.size()==4,"O08 requires a rectangle");
  Point n[4];
  for (size_t i=0;i<4;++i) {
    Point a=v[i], b=v[(i+1)%4];
    double len=std::hypot(b.x-a.x,b.y-a.y);
    n[i]={(b.y-a.y)/len,(a.x-b.x)/len};
  }
  Polygon result;
  for (size_t i=0;i<4;++i) {
    Point a=n[(i+3)%4], b=n[i];
    require(std::abs(a.x*b.x+a.y*b.y)<eps,"O08 requires perpendicular edges");
    Point p{v[i].x+offset*(a.x+b.x), v[i].y+offset*(a.y+b.y)};
    // 至少保留完整一格场外种子。地形邻域不补值，缺测由原管线处理。
    require(p.x>=g.x+g.res-eps && p.x<=g.x+(g.w-1)*g.res+eps &&
            p.y>=g.y+g.res-eps && p.y<=g.y+(g.h-1)*g.res+eps,
            "outward_offset leaves no exterior seed margin");
    result.push_back(p);
  }
  return result;
}

Raster rasterize(const Grid& g,const Field& f,bool measure_line) {
  auto& m=f.grid;
  require(g.frame==m.frame && g.w==m.w && g.h==m.h && g.res==m.res &&
          std::abs(g.x-m.x)<eps && std::abs(g.y-m.y)<eps,"frame or mask geometry mismatch");
  Raster out{Cells(g.size()),{},{},{}};
  require(!measure_line || f.boundary.size()>=3,"missing boundary for O07");
  if (!f.boundary.empty()) {
    // 逆时针凸多边形。格心在边线上或任一外侧均为禁行，留白不定义赛区。
    const auto& v=f.boundary;
    for (auto p:v) require(p.x>=g.x-eps && p.y>=g.y-eps &&
      p.x<=g.x+g.w*g.res+eps && p.y<=g.y+g.h*g.res+eps,"clipped boundary");
    out.boundary.resize(g.size());
    std::vector<double> inv;
    if (measure_line) {
      out.line_distance.resize(g.size());
      for (size_t k=0;k<v.size();++k) {
        auto a=v[k], b=v[(k+1)%v.size()];
        inv.push_back(1./std::hypot(b.x-a.x,b.y-a.y));
      }
    }
    for (int y=0;y<g.h;++y) for (int x=0;x<g.w;++x) {
      Point p{g.x+(x+.5)*g.res,g.y+(y+.5)*g.res};
      // 凸场地内到最近边线的距离是各半平面有向距离的最小值。
      // 原来的叉积判定和场外 EDT 不变，不能用此距离重新划硬区。
      const int i=y*g.w+x;
      double nearest=INFINITY;
      for (size_t k=0;k<v.size();++k) {
        double area=cross(v[k],v[(k+1)%v.size()],p);
        if (area<=eps) {
          out.boundary[i]=1;
          nearest=0;
          break;
        }
        if (measure_line) nearest=std::min(nearest,area*inv[k]);
      }
      if (measure_line) out.line_distance[i]=nearest;
    }
  }
  for (const auto& a:f.objects) {
    double l=a.center.x-a.radius, r=a.center.x+a.radius;
    double b=a.center.y-a.radius, t=a.center.y+a.radius;
    auto& v=a.vertices;
    if (!v.empty()) {
      l=r=v.front().x; b=t=v.front().y;
      for (auto p:v) {
        l=std::min(l,p.x); r=std::max(r,p.x);
        b=std::min(b,p.y); t=std::max(t,p.y);
      }
    }
    require(l>=g.x-eps && b>=g.y-eps && r<=g.x+g.w*g.res+eps && t<=g.y+g.h*g.res+eps,
            "out of map: "+a.id);
    auto& hits=out.hits.emplace_back();
    // 严格投影重叠：先检查格子的 XY 分离轴，再检查凸多边形的各边法线。
    // 圆用圆心到闭格的最近距离。相切、共边和共点均不计入。
    for (int y=0;y<g.h;++y) {
      double y0=g.y+y*g.res,y1=y0+g.res;
      if (y1<=b+eps || y0>=t-eps) continue;
      for (int x=0;x<g.w;++x) {
        double x0=g.x+x*g.res,x1=x0+g.res;
        if (x1<=l+eps || x0>=r-eps) continue;
        if (v.empty()) {
          double dx=a.center.x-std::clamp(a.center.x,x0,x1);
          double dy=a.center.y-std::clamp(a.center.y,y0,y1);
          if (std::hypot(dx,dy)>=a.radius-eps) continue;
        } else {
          bool separated=false;
          for (size_t j=0;j<v.size();++j) {
            auto p=v[j], q=v[(j+1)%v.size()];
            Point corner{q.y>p.y?x0:x1,q.x>p.x?y1:y0};
            if (cross(p,q,corner)<=eps*std::hypot(q.x-p.x,q.y-p.y)) separated=true;
          }
          if (separated) continue;
        }
        size_t k=y*g.w+x;
        require(!out.mask[k],"overlapping field objects: "+a.id);
        out.mask[k]=1; hits.push_back(k);
      }
    }
    require(!hits.empty(),"missed object "+a.id);
  }
  return out;
}
}
