#include "robocon_costmap/inflation.hpp"
#include <gtest/gtest.h>
#include <cmath>
using namespace rc::r07;
static Field field(){
  Field f{};
  f.grid={12,12,.1,-1,-.8,"map"};
  f.boundary={{-.8,-.6},{0,-.6},{0,.2},{-.8,.2}};
  return f;
}
TEST(Optimization,T40_Padding){
  auto f=field();
  auto a=rasterize(f.grid,f);
  auto g=f.grid;
  g.x-=.1;
  EXPECT_THROW(rasterize(g,f),std::invalid_argument);
  g.w++;
  f.grid=g;
  auto b=rasterize(g,f);
  for(int y=0;y<12;++y)for(int x=0;x<12;++x)
    EXPECT_EQ(a.boundary[y*12+x],b.boundary[y*13+x+1]);
  f.grid.w=8;
  EXPECT_THROW(rasterize(f.grid,f),std::invalid_argument);
}
static Result run(){
  auto f=field();
  auto m=rasterize(f.grid,f);
  return Engine().run(f.grid,Cells(144),m.mask,.11,{.3,6,.32,6},m.boundary);
}
TEST(Optimization,T41_Outside){
  auto z=run();
  for(int y=0;y<12;++y)for(int x=0;x<12;++x)
    EXPECT_EQ(z.cost[y*12+x]==254,x<2||y<2||x>=10||y>=10);
}
TEST(Optimization,T42_Inside){
  auto z=run();
  for(int i:{2+5*12,9+5*12,5+2*12,5+9*12})EXPECT_EQ(z.cost[i],253);
  EXPECT_EQ(z.cost[3+5*12],int(252*std::exp(-.09*6)));
  EXPECT_EQ(z.cost[5+5*12],0);
}
TEST(Optimization,T43_Corners){
  auto z=run();
  for(int y:{2,9})for(int x:{2,9}){
    EXPECT_DOUBLE_EQ(z.hard_distance[y*12+x],.1);
    EXPECT_EQ(z.hard[y*12+x],253);
  }
}
TEST(Optimization,T44_Decay){
  Grid g{15,1,.05,0,0,"map"};
  Cells t(15),m(15);
  t[0]=252;
  auto z=Engine().run(g,t,m,.1,{.3,6,.45,6});
  for(int i=0;i<15;++i)
    EXPECT_EQ(z.soft[i],i<=6?int(252*std::exp(-6*.05*i)):0);
}
TEST(Optimization,T45_Strongest){
  Grid g{11,1,.05,0,0,"map"};
  Cells t{3,0,4,240,0,255,40,0,0,0,0},m(11);
  auto z=Engine().run(g,t,m,.1,{.3,6,.45,6});
  EXPECT_GT(z.soft[0],3);
  EXPECT_EQ(z.soft,Engine().run(g,t,m,.1).soft);
  for(int i=0;i<11;++i){
    double best=0;
    for(int j=0;j<11;++j)if(t[j]!=255 && std::abs(i-j)<=6)
      best=std::max(best,t[j]*std::exp(-.3*std::abs(i-j)));
    EXPECT_EQ(z.soft[i],int(best));
  }
}
TEST(Optimization,T46_UnknownPost){
  Grid g{11,1,.05,0,0,"map"};
  Cells t(11),m(11);
  t[0]=t[5]=255;m[0]=1;
  auto z=Engine().run(g,t,m,.1,{.3,6,.45,6});
  EXPECT_EQ(z.cost[0],254);
  EXPECT_EQ(z.cost[3],int(252*std::exp(-.3)));
  EXPECT_EQ(z.cost[5],255);
  EXPECT_GT(z.obstacle_soft[5],0);
  EXPECT_EQ(z.obstacle_soft[10],0);
  EXPECT_THROW(Engine().run(g,t,m,.21,(Options{.3,6,.2,6})),std::invalid_argument);
}
TEST(Optimization,T48_Wall){
  auto f=field();
  auto m=rasterize(f.grid,f);
  Cells t(144);
  t[65]=252;
  auto z=Engine().run(f.grid,t,m.mask,.21,{.3,6,.45,6},m.boundary);
  EXPECT_EQ(z.cost[65],252);
  EXPECT_EQ(z.hard[64],0);
  EXPECT_EQ(z.hard[66],0);
}
TEST(Optimization,T49_Display){
  for(int i=0;i<=252;++i) EXPECT_EQ(display(i),std::lround(98.*i/252));
  EXPECT_EQ(display(253),99);
  EXPECT_EQ(display(254),100);
  EXPECT_EQ(display(255),-1);
}
