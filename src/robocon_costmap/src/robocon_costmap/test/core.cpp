#include "robocon_costmap/core.hpp"
#include <gtest/gtest.h>
#include <iomanip>
using namespace rc;
using M = grid_map::Matrix;
struct Core : testing::Test {
  std::array<M,8> a;
  M z = M::Zero(9,9);
  Params p;
  Stats run() { return compute(z,.05,p,a); }
};
TEST_F(Core, FlatTranslationAndBorder) {
  EXPECT_EQ(run().valid,81u);
  EXPECT_FLOAT_EQ(a[7].minCoeff(),1.f);
  auto orig = a;
  z.setConstant(3.5f);
  run();
  for (int k=1;k<8;++k) EXPECT_TRUE(a[k].isApprox(orig[k]));
  p.radius=.05;
  EXPECT_EQ(run().few,4u);
  EXPECT_TRUE(std::isnan(a[7](0,0)));
}
TEST_F(Core, Ramps) {
  for (double angle : {0., std::acos(-1.), std::acos(-1.)/4}) {
    for (int x=0;x<9;++x) for (int y=0;y<9;++y)
      z(x,y)=.05*((x-4)*std::cos(angle)+(y-4)*std::sin(angle));
    run();
    std::cout << std::setprecision(10) << "angle=" << angle << " slope_error="
      << (a[2].array()-45).abs().maxCoeff() << " max_step=" << a[1].maxCoeff()
      << " max_rms=" << a[3].maxCoeff() << " T=" << a[7](4,4) << std::endl;
    EXPECT_LT((a[2].array()-45).abs().maxCoeff(),1e-4);
    EXPECT_LT(a[1].maxCoeff(),1e-6);
    EXPECT_LT(a[3].maxCoeff(),1e-6);
    EXPECT_LT((a[7].array()-.79231).abs().maxCoeff(),1e-4);
  }
}
TEST_F(Core, BothSteps) {
  for (double dz : {.2,-.2}) {
    z.rightCols(5).setConstant(dz);
    run();
    std::cout << std::setprecision(10) << "dz=" << dz << " center:";
    for (auto& m : a) std::cout << " " << m(4,4);
    std::cout << " profile=" << a[7].row(4) << std::endl;
    EXPECT_NEAR(a[1](4,4),.12857142857,1e-4);
    EXPECT_NEAR(a[7](4,4),.51394,1e-4);
    EXPECT_NEAR(a[7](4,3),a[7](4,4),1e-6);
    EXPECT_EQ((a[7].row(4).array()<.9999).count(),4);
    EXPECT_FLOAT_EQ(a[7](4,1),1.f);
    EXPECT_FLOAT_EQ(a[7](4,6),1.f);
  }
}
TEST_F(Core, RoughnessAndWeights) {
  z(4,4)=.02;
  run();
  float first=a[6](4,4);
  z*=3;
  run();
  EXPECT_LT(a[6](4,4),first);
  auto orig=a;
  for (int k=0;k<3;++k) {
    p.weight={0,0,0};
    p.weight[k]=1;
    run();
    EXPECT_TRUE(a[7].isApprox(a[4+k]));
    for (int i=0;i<7;++i) EXPECT_TRUE(a[i].isApprox(orig[i]));
  }
  EXPECT_DOUBLE_EQ(fuse({0,0,0},p.weight),0.);
  EXPECT_TRUE(std::isnan(fuse({NAN,1,1},p.weight)));
  EXPECT_DOUBLE_EQ(score(.15,.15),.5);
}
TEST_F(Core, MissingAndRank) {
  z(4,4)=NAN;
  auto s=run();
  EXPECT_EQ(s.center,1u);
  EXPECT_EQ(s.window,12u);
  EXPECT_EQ(s.valid,68u);
  EXPECT_EQ(a[0](4,6),0);
  EXPECT_TRUE(std::isnan(a[0](4,4)));
  for (int i=1;i<8;++i) {
    EXPECT_TRUE(std::isnan(a[i](4,4)));
    EXPECT_TRUE(std::isnan(a[i](4,6)));
    EXPECT_TRUE(std::isfinite(a[i](5,6)));
  }
  z=M::Zero(9,1);
  s=run();
  EXPECT_EQ(s.rank,7u);
  EXPECT_EQ(s.few,2u);
  EXPECT_EQ(s.valid,0u);
}
TEST_F(Core, RejectParameters) {
  for (double v : {-.1,0.,double(NAN),double(INFINITY)}) {
    p=Params{}; p.half[1]=v;
    EXPECT_THROW(run(),std::invalid_argument);
    p=Params{}; p.radius=v;
    EXPECT_THROW(run(),std::invalid_argument);
    p=Params{}; p.weight={v,0,0};
    EXPECT_THROW(run(),std::invalid_argument);
  }
  p=Params{}; p.radius=.049;
  EXPECT_THROW(run(),std::invalid_argument);
}
