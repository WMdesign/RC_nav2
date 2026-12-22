#include "robocon_costmap/inflation.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <stdexcept>

using namespace rc::r07;
namespace {
Field bench() {
  Field f{};
  f.grid={80,80,.025,-.5,-.5,"map"};
  f.boundary={{0,0},{1,0},{1,1},{0,1}};
  f.inscribed=.21314050636660914;
  return f;
}
Options settings() { return {.30,10.,.45,6.,true,.30,15.,100}; }

TEST(O08, GuardMargin) {
  auto f=bench();
  for(double d:{-1.,-.01,HUGE_VAL,-HUGE_VAL,std::nan(""),.476,.5,1.})
    EXPECT_THROW(outwardBoundary(f,d),std::invalid_argument);
  EXPECT_NO_THROW(outwardBoundary(f,.475));
  f.boundary[1].x=.9;
  EXPECT_THROW(outwardBoundary(f,.1),std::invalid_argument);
  f.boundary.clear();
  EXPECT_THROW(outwardBoundary(f,.1),std::invalid_argument);
  EXPECT_TRUE(outwardBoundary(f,0.).empty());
}

TEST(O08, LocalNormal) {
  auto f=bench();
  f.boundary={{0.,.5},{.5,0.},{1.,.5},{.5,1.}};
  const auto v=outwardBoundary(f,.1);
  EXPECT_NEAR(v[0].x,-std::sqrt(2.)*.1,1e-12);
  EXPECT_DOUBLE_EQ(v[0].y,.5);
  EXPECT_NEAR(v[3].y,1+std::sqrt(2.)*.1,1e-12);
  EXPECT_THROW(outwardBoundary(f,.4),std::invalid_argument);
}

TEST(O08, SwitchFromOriginal) {
  const auto ref=bench();
  auto f=ref;
  Engine engine;
  Cells t(f.grid.size());
  for(int n:{0,4,8,12,8,0,12,0}) {
    f.boundary=outwardBoundary(ref,n*.025);
    auto m=rasterize(f.grid,f,true);
    auto z=engine.run(f.grid,t,m.mask,f.inscribed,settings(),m.boundary,m.line_distance);
    for(int y=0;y<80;++y) for(int x=0;x<80;++x) {
      int i=y*80+x,k=std::min({x,y,79-x,79-y})-20+n;
      ASSERT_EQ(m.boundary[i],k<0);
      ASSERT_NEAR(z.boundary_distance[i],std::max(0,k+1)*.025,1e-12);
      ASSERT_NEAR(m.line_distance[i],std::max(0.,(k+.5)*.025),1e-12);
      ASSERT_EQ(z.hard[i],k<0?254:k<8?253:0);
      ASSERT_EQ(z.boundary_soft[i],k<8?0:settings().boundaryCost((k+.5)*.025,f.inscribed));
    }
  }
  EXPECT_EQ(ref.boundary[0].x,0.);
}

TEST(O08, SubcellLineAndSeed) {
  auto f=bench();
  f.boundary=outwardBoundary(f,.0125);
  auto m=rasterize(f.grid,f,true);
  EXPECT_TRUE(m.boundary[19*80+40]);  // 在线格仍为种子
  EXPECT_NEAR(m.line_distance[20*80+40],.025,1e-12);
}

TEST(O08, RestoreUnderOldHard) {
  auto ref=bench();
  int i=20*80+40;
  Cells t(ref.grid.size());
  t[i]=165; t[i+1]=255; t[i-80]=255;
  for(double d:{0.,.2,.3,0.}) {
    auto f=ref;
    f.boundary=outwardBoundary(ref,d);
    auto m=rasterize(f.grid,f,true);
    auto z=Engine().run(f.grid,t,m.mask,f.inscribed,settings(),m.boundary,m.line_distance);
    EXPECT_EQ(z.cost[i],d?165:253);
    EXPECT_EQ(z.cost[i+1],d?255:253);
    EXPECT_EQ(z.cost[i-80],d==0?254:d==.2?253:255);
    if (d) {
      EXPECT_EQ(z.cost[i-1],128);  // floor(165 exp(-0.25))
      EXPECT_EQ(z.cost[i+2],100);  // floor(165 exp(-0.50))
    }
  }
}

TEST(O08, ObjectOverlap) {
  auto f=bench();
  Cells t(f.grid.size());
  int i=20*80+40;
  for(double d:{0.,.1,.2,.3}) {
    auto g=f;
    g.boundary=outwardBoundary(f,d);
    auto m=rasterize(g.grid,g,true);
    m.mask[i]=1;
    auto z=Engine().run(g.grid,t,m.mask,g.inscribed,settings(),m.boundary,m.line_distance);
    EXPECT_EQ(z.cost[i],254);
    EXPECT_EQ(z.cost[i+8],253);
    EXPECT_EQ(z.obstacle_soft[i+9],234);
    EXPECT_EQ(z.cost[i+9],d<.2?253:234);
  }
}
}  // namespace
