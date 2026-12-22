#include "robocon_costmap/cost.hpp"
#include "robocon_costmap/cost_adapter.hpp"
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <gtest/gtest.h>

using namespace grid_map;
using rc::terrainCost;

TEST(Cost, FixedTableAndTies) {
  struct Example { double t; int c, v; };
  for (auto row : std::vector<Example>{{1,0,0},{.79231,52,20},{.75,63,25},
       {.513943,122,48},{.5,126,50},{.25,189,74},{0,252,99},{NAN,255,-1},
       {.875,32,13},{.125,221,87}}) {
    const auto cell = terrainCost(row.t);
    EXPECT_EQ(cell.raw,row.c);
    EXPECT_EQ(cell.display,row.v);
    EXPECT_FALSE(cell.abnormal);
  }
  EXPECT_EQ(terrainCost(std::nextafter(.875,1.)).raw,31);
  for (double t : {-INFINITY*1.,INFINITY*1.,-1e-16,std::nextafter(1.,2.)}) {
    auto cell = terrainCost(t);
    EXPECT_TRUE(cell.abnormal);
    EXPECT_EQ(cell.raw,255);
    EXPECT_EQ(cell.display,-1);
  }
}

TEST(Cost, MonotoneAndReserved) {
  auto last = terrainCost(0);
  for (int n=1; n<=65536; ++n) {
    const auto c = terrainCost(n/65536.);
    ASSERT_LE(c.raw,last.raw);
    ASSERT_LE(c.display,last.display);
    ASSERT_GE(c.display,0);
    ASSERT_LE(c.raw,252);
    ASSERT_LE(c.display,99);
    ASSERT_EQ(c.display,(99*c.raw+126)/252);
    last=c;
  }
}

TEST(Cost, CircularWorldCenters) {
  GridMap m;
  m.setGeometry(Length(.55,.35),.05,Position(2.1,-3.4));
  m.setStartIndex(Index(8,3));
  m.setFrameId("field");
  m.setTimestamp(12345678901ULL);
  m.add("traversability",NAN);
  // 按世界格心写入 77 个不同代价，独立构造数值和坐标。
  for(int k=0;k<77;++k) {
    const Position pos(1.85+.05*(k%11),-3.55+.05*(k/11));
    m.atPosition("traversability",pos)=1.-k/252.;
  }
  const auto out=rc::makeCosts(m);
  const auto& v=out.view;
  ASSERT_EQ(v.info.width,11u);
  ASSERT_EQ(v.info.height,7u);
  ASSERT_EQ(v.data.size(),77u);
  EXPECT_EQ(v.header,out.raw->header);
  EXPECT_EQ(v.header.frame_id,"field");
  EXPECT_EQ(v.header.stamp.nanosec,345678901u);
  EXPECT_DOUBLE_EQ(v.info.origin.orientation.w,1.);
  EXPECT_NEAR(v.info.origin.position.x,1.825,1e-12);
  EXPECT_NEAR(v.info.origin.position.y,-3.575,1e-12);
  GridMap decoded;
  ASSERT_TRUE(GridMapRosConverter::fromMessage(*out.raw,decoded));
  for(int k=0;k<77;++k) {
    const Position pos(1.85+.05*(k%11),-3.55+.05*(k/11));
    EXPECT_FLOAT_EQ(decoded.atPosition("terrain_cost",pos),k);
    EXPECT_EQ(v.data[k],(99*k+126)/252);
  }
}

TEST(Cost, UnknownFlatAndRecovery) {
  GridMap m;
  m.setGeometry(Length(.3,.4),.05);
  EXPECT_THROW(rc::makeCosts(m),std::invalid_argument);
  m.add("traversability",NAN);
  auto a=rc::makeCosts(m);
  EXPECT_EQ(a.missing,48u);
  for(auto c:a.raw->data[0].data) EXPECT_EQ(c,255);
  for(auto v:a.view.data) EXPECT_EQ(v,-1);
  auto& t=m["traversability"];
  t(0,0)=INFINITY;
  t(2,3)=-.01;
  auto b=rc::makeCosts(m);
  EXPECT_EQ(b.abnormal,2u);
  EXPECT_EQ(b.missing,46u);
  for(auto c:b.raw->data[0].data) EXPECT_EQ(c,255);
  for(auto v:b.view.data) EXPECT_EQ(v,-1);
  t.setOnes();
  auto flat=rc::makeCosts(m);
  EXPECT_EQ(flat.missing+flat.abnormal,0u);
  for(auto c:flat.raw->data[0].data) EXPECT_EQ(c,0);
  for(auto v:flat.view.data) EXPECT_EQ(v,0);
  t.resize(1,1);
  EXPECT_THROW(rc::makeCosts(m),std::invalid_argument);
}
