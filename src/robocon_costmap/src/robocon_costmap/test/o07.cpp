#include "robocon_costmap/inflation.hpp"
#include <gtest/gtest.h>
#include <cmath>

using namespace rc::r07;
namespace {
Options config() { return {.30,10.,.45,6.,true,.30,15.,100}; }
constexpr double r=.21314050636660914;
Field square() {
  Field f{};
  f.grid={50,50,.025,-.125,-.125,"map"};
  f.boundary={{0,0},{1,0},{1,1},{0,1}};
  return f;
}
TEST(O07, Law) {
  auto p=config();
  EXPECT_EQ(p.boundaryCost(0,r),0);
  EXPECT_EQ(p.boundaryCost(.2125,r),100);
  EXPECT_EQ(p.boundaryCost(.25,r),58);
  EXPECT_EQ(p.boundaryCost(std::nextafter(.30,0.),r),27);
  EXPECT_EQ(p.boundaryCost(.30,r),0);
  EXPECT_EQ(p.boundaryCost(.31,r),0);
  EXPECT_EQ(display(100),39);
}
TEST(O07, Invalid) {
  auto p=config();
  for(double x:{0.,-1.,std::nan(""),HUGE_VAL}) {
    auto q=p; q.boundary_decay=x; EXPECT_THROW(q.validate(r),std::invalid_argument);
    q=p; q.boundary_radius=x; EXPECT_THROW(q.validate(r),std::invalid_argument);
  }
  for(int x:{-1,0,253,254,255,256}) {
    auto q=p; q.boundary_max=x; EXPECT_THROW(q.validate(r),std::invalid_argument);
  }
  p.boundary_radius=r;
  EXPECT_THROW(p.validate(r),std::invalid_argument);
  auto f=square();
  Cells t(f.grid.size());
  EXPECT_THROW(Engine().run(f.grid,t,t,r,config()),std::invalid_argument);
}
TEST(O07, FourEdgesAndCorners) {
  auto f=square();
  auto m=rasterize(f.grid,f,true);
  Cells t(f.grid.size());
  auto z=Engine().run(f.grid,t,m.mask,r,config(),m.boundary,m.line_distance);
  auto a=config(); a.independent_boundary=false;
  EXPECT_EQ(z.hard,Engine().run(f.grid,t,m.mask,r,a,m.boundary).hard);
  for(int y=0;y<50;y++) for(int x=0;x<50;x++) {
    int i=y*50+x, k=std::min({x-5,y-5,44-x,44-y});
    EXPECT_NEAR(m.line_distance[i],std::max(0.,(k+.5)*.025),1e-12);
    EXPECT_EQ(z.hard[i],k<0?254:k<8?253:0);
    EXPECT_EQ(z.boundary_soft[i],k<8||k>=12?0:config().boundaryCost((k+.5)*.025,r));
  }
}
TEST(O07, LegacyEquality) {
  auto f=square();
  auto m=rasterize(f.grid,f,true);
  Cells t(f.grid.size());
  auto z=Engine().run(f.grid,t,m.mask,.2,config(),m.boundary,m.line_distance);
  EXPECT_EQ(z.cost[25*50+12],253);  // EDT 等号属于原硬区
  EXPECT_EQ(z.boundary_soft[25*50+12],0);
  EXPECT_EQ(z.hard[25*50+13],0);
}
TEST(O07, FusionPriority) {
  auto f=square();
  auto m=rasterize(f.grid,f,true);
  Cells t(f.grid.size());
  int i=25*50+13;
  t[i]=180; t[i+50]=t[i-1]=255;
  m.mask[i+100]=1;
  auto z=Engine().run(f.grid,t,m.mask,r,config(),m.boundary,m.line_distance);
  EXPECT_EQ(z.cost[i],253);
  EXPECT_EQ(z.cost[i+100],254);
  EXPECT_EQ(z.cost[i-1],253);
  m.mask[i+100]=0;
  z=Engine().run(f.grid,t,m.mask,r,config(),m.boundary,m.line_distance);
  EXPECT_EQ(z.cost[i],180);
  EXPECT_EQ(z.cost[i+50],255);
  EXPECT_EQ(z.cost[i-50],z.soft[i-50]);
  EXPECT_GT(z.cost[i-50],100);
}
}  // namespace
