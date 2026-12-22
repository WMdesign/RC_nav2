#include "robocon_costmap/adapter.hpp"
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <gtest/gtest.h>
using namespace rc;
using namespace grid_map;
struct Adapter : testing::Test {
  GridMap map;
  Stats stats;
  double ms;
  void SetUp() override {
    map.setFrameId("field");
    map.setTimestamp(12345678901ULL);
    map.setGeometry(Length(.44,.28),.04,Position(2.23,-3.14));
    map.setStartIndex(Index(8,3));
    map.add("surface_elevation",.5f);
    map.add("mask",NAN);
    map.setBasicLayers({"mask"});
    // 四个角相互不同，中间再加一个离散峰，专门检验方向和边界。
    for (int x=0;x<11;++x) for (int y=0;y<7;++y) {
      Position pos = map.getPosition()+Position((x-5)*.04,(y-3)*.04);
      if ((x%10==0 && y%6==0) || (x==2 && y==3))
        map.atPosition("surface_elevation",pos)=1+x+.1*y;
    }
  }
  auto apply(const Msg& m) { return process(m,"surface_elevation",Params{},stats,ms); }
};
TEST_F(Adapter, WorldRoundTrip) {
  auto input=GridMapRosConverter::toMessage(map);
  auto output=apply(*input);
  EXPECT_EQ(output->header,input->header);
  EXPECT_EQ(output->info,input->info);
  EXPECT_EQ(output->layers.size(),10u);
  EXPECT_EQ(stats.valid,77u);
  GridMap result;
  ASSERT_TRUE(GridMapRosConverter::fromMessage(*output,result));
  EXPECT_TRUE(result.isDefaultStartIndex());
  for (int x=0;x<11;++x) for (int y=0;y<7;++y) {
    Position pos = map.getPosition()+Position((x-5)*.04,(y-3)*.04);
    float v=map.atPosition("surface_elevation",pos);
    EXPECT_FLOAT_EQ(result.atPosition("surface_elevation",pos),v);
    EXPECT_FLOAT_EQ(result.atPosition("terrain_elevation",pos),v);
    EXPECT_TRUE(std::isnan(result.atPosition("mask",pos)));
    if (v>.5) EXPECT_LT(result.atPosition("traversability",pos),.99);
    if (x==10 && y==3) EXPECT_FLOAT_EQ(result.atPosition("traversability",pos),1.);
  }
}
TEST_F(Adapter, RejectBadFrames) {
  auto m=GridMapRosConverter::toMessage(map);
  m->info.pose.orientation.z=.2;
  EXPECT_THROW(apply(*m),std::invalid_argument);
  m->info.pose.orientation.z=0;
  m->layers[1]="roughness";
  EXPECT_THROW(apply(*m),std::invalid_argument);
  m->layers[1]="mask";
  m->layers[0]="ground_elevation";
  EXPECT_THROW(apply(*m),std::invalid_argument);
  m->layers[0]="surface_elevation";
  m->data[0].data.pop_back();
  EXPECT_THROW(apply(*m),std::invalid_argument);
}
