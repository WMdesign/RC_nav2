#include "robocon_costmap/crop.hpp"
#include <gtest/gtest.h>
using namespace rc;
namespace {
Display sample() {
  Display m;
  m.info.width=610; m.info.height=284;
  m.info.origin.orientation.w=1;
  m.info.origin.position.x=-7.75; m.info.origin.position.y=-3.6;
  m.data.resize(610*284);
  return m;
}
TEST(O09, Geometry) {
  auto m=sample();
  crop::apply(m,26,.025);
  EXPECT_EQ(m.info.width,558u); EXPECT_EQ(m.info.height,232u);
  EXPECT_NEAR(m.info.origin.position.x,-7.10,1e-12);
  EXPECT_NEAR(m.info.origin.position.y,-2.95,1e-12);
  EXPECT_EQ(m.data.size(),558*232u);
}
TEST(O09, YawShift) {
  auto m=sample();
  m.info.origin.orientation.z=m.info.origin.orientation.w=std::sqrt(.5);
  crop::apply(m,26,.025);
  EXPECT_NEAR(m.info.origin.position.x,-8.4,1e-12);
  EXPECT_NEAR(m.info.origin.position.y,-2.95,1e-12);
}
TEST(O09, Edges) {
  auto m=sample();
  crop::apply(m,26,.025);
  EXPECT_FALSE(crop::passable(m,-1,0)); EXPECT_FALSE(crop::passable(m,0,-1));
  EXPECT_FALSE(crop::passable(m,558,0)); EXPECT_FALSE(crop::passable(m,0,232));
  EXPECT_TRUE(crop::passable(m,557,231));
  for (int v:{-1,99,100}) {m.data[0]=v; EXPECT_FALSE(crop::passable(m,0,0));}
}
TEST(O09, RejectInvalid) {
  auto m=sample();
  EXPECT_THROW(crop::apply(m,142,.025),std::invalid_argument);
  EXPECT_THROW(crop::apply(m,-1,.025),std::invalid_argument);
  m.data.pop_back();
  EXPECT_THROW(crop::apply(m,26,.025),std::invalid_argument);
}
TEST(O09, CircularAndLayers) {
  for (int u=0;u<9;u++) for (int v=0;v<7;v++) {
    Msg m; m.info.resolution=.025;
    m.outer_start_index=u; m.inner_start_index=v;
    m.layers={"a","b"}; m.data.resize(2);
    for (int k=0;k<2;k++) {
      auto& a=m.data[k]; auto& d=a.layout.dim;
      d.resize(2); d[0].label="column_index"; d[1].label="row_index";
      d[0].size=7; d[1].size=9; a.data.resize(63);
      for(int j=0;j<7;j++) for(int i=0;i<9;i++)
        a.data[(j+v)%7*9+(i+u)%9]=k*100+j*10+i;
    }
    crop::apply(m,2);
    EXPECT_EQ(m.outer_start_index+m.inner_start_index,0);
    for(int k=0;k<2;k++) {
      EXPECT_EQ(m.data[k].layout.dim[0].stride,15u);
      for(int j=0;j<3;j++) for(int i=0;i<5;i++)
        EXPECT_EQ(m.data[k].data.at(j*5+i),k*100+(j+2)*10+i+2);
    }
  }
}
TEST(O09, NoCrop) {
  auto m=sample(); auto original=m;
  crop::apply(m,0,.025); EXPECT_EQ(m,original);
}
}
