#include "robocon_costmap/inflation_adapter.hpp"
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <gtest/gtest.h>
#include <random>
#include <limits>
#include <fstream>
#include <yaml-cpp/yaml.h>
#include <filesystem>

using namespace rc::r07;
static const Grid g{16,9,.05,-1,-2,"map"};

TEST(R07, NumericalBoundary) {
  Cells t(g.size()), m(g.size());
  t[0]=252;
  Engine e;
  auto a=e.run(g,t,m,.15);
  for (auto [x,c]:std::vector<std::pair<int,int>>{{0,252},{1,186},{3,102},{6,41},{7,0}})
    EXPECT_EQ(a.soft[x],c);
  EXPECT_EQ(a.soft[6+g.w],0);
  EXPECT_EQ(a.hard,m);
  EXPECT_TRUE(std::isinf(a.obstacle_distance.back()));
  EXPECT_EQ(e.run(g,t,m,std::numeric_limits<double>::max()).hard,m);
  EXPECT_EQ(e.run(g,t,m,.15,{0,6}).soft,t);
  EXPECT_EQ(e.run(g,t,m,.15,{.30,0}).soft[6],252);
  EXPECT_EQ(e.run(g,t,m,.15).soft[6],41);
}
TEST(R07, Competition) {
  Cells t(g.size()),m(g.size());
  t[0]=50; t[4]=250; t[5]=1; t[6]=255;
  auto a=Engine().run(g,t,m,.15);
  EXPECT_EQ(a.soft[1],101);
  EXPECT_EQ(a.terrain_distance[5],0);
  EXPECT_GT(a.soft[5],1);
  EXPECT_DOUBLE_EQ(a.terrain_distance[6],.05);
  EXPECT_GT(a.soft[6],0);
  EXPECT_EQ(a.cost[6],255);
}
TEST(R07, HardAndUnknown) {
  Cells t(g.size(),255),m(g.size());
  m[0]=1;
  auto a=Engine().run(g,t,m,.15);
  EXPECT_EQ(Cells(a.hard.begin(),a.hard.begin()+5),Cells({254,253,253,253,0}));
  EXPECT_EQ(a.hard[2*g.w+2],253);
  EXPECT_EQ(a.hard[g.w+3],0);
  EXPECT_EQ(a.soft,Cells(g.size()));
  EXPECT_EQ(a.cost[0],254); EXPECT_EQ(a.cost[3],253); EXPECT_EQ(a.cost[4],255);
  EXPECT_EQ(a.covered+a.unknown,t.size());
  EXPECT_TRUE(std::isinf(a.terrain_distance.front()));
  EXPECT_EQ(Engine().run(g,Cells(g.size()),m,.15).soft,Cells(g.size()));
}
TEST(R07, BruteForce) {
  std::mt19937 rng(7007);
  Engine e;
  for (int rep=0;rep<105;++rep) {
    Grid s{int(1+rng()%20),int(1+rng()%13),rep%2?.05:.033,-1,-2,"map"};
    Cells t(s.size()),m(s.size());
    for (size_t j=0;j<s.size();++j) {
      t[j]=rng()%3==0?rng()%253:rng()%6?0:255;
      m[j]=rng()%9==0;
    }
    if (rep<3) {
      t=m=Cells(s.size());
      if (rep) m[0]=1,t[0]=172;
      if (rep==2) m.back()=1,t.back()=8;
    }
    auto a=e.run(s,t,m,.15);
    for (int i=0;i<s.w*s.h;++i) {
      double dt=INFINITY,dm=INFINITY,v=0;
      for (int j=0;j<s.w*s.h;++j) {
        double d=std::hypot(i%s.w-j%s.w,i/s.w-j/s.w)*s.res;
        if (m[j]) dm=std::min(dm,d);
        if (t[j]==0 || t[j]==255) continue;
        dt=std::min(dt,d);
        if (d<=.30+1e-14) v=std::max(v,t[j]*std::exp(-6*d));
      }
      int hard=m[i]?254:dm<=.15+1e-14?253:0;
      int c=hard?hard:t[i]==255?255:std::max(int(t[i]),int(v));
      EXPECT_DOUBLE_EQ(a.terrain_distance[i],dt);
      EXPECT_DOUBLE_EQ(a.obstacle_distance[i],dm);
      EXPECT_EQ(a.soft[i],int(v)); EXPECT_EQ(a.hard[i],hard);
      EXPECT_EQ(a.cost[i],c);
      EXPECT_EQ(display(a.cost[i]),c==255?-1:c==254?100:c==253?99:std::round(98.*c/252));
    }
  }
}
TEST(R07, Parameters) {
  Cells a(g.size());
  for (double x:{-1.,double(NAN),double(INFINITY)}) {
    EXPECT_THROW(Engine().run(g,a,a,.1,{x,0}),std::invalid_argument);
    EXPECT_THROW(Engine().run(g,a,a,.1,{0,x}),std::invalid_argument);
    EXPECT_THROW(Engine().run(g,a,a,x),std::invalid_argument);
  }
  EXPECT_THROW(Engine().run(g,a,a,0),std::invalid_argument);
  EXPECT_THROW(Engine().run(g,a,{},.1),std::invalid_argument);
  a[0]=253;
  EXPECT_THROW(Engine().run(g,a,Cells(g.size()),.1),std::invalid_argument);
}
TEST(R07, Footprint) {
  EXPECT_DOUBLE_EQ(inscribedRadius({{-.1,-.4},{-.1,.4},{.3,.4},{.3,-.4}}),.1);
  EXPECT_THROW(inscribedRadius({{0,0},{1,0},{0,1}}),std::invalid_argument);
  EXPECT_THROW(inscribedRadius({{1,1},{2,1},{2,2}}),std::invalid_argument);
  EXPECT_THROW(inscribedRadius({{-1,-1},{1,1},{1,-1},{-1,1}}),std::invalid_argument);
}
TEST(R07, Field) {
  auto f=loadField(FIELD_PATH);
  auto z=rasterize(f.grid,f);
  EXPECT_DOUBLE_EQ(f.inscribed,.07);
  ASSERT_EQ(z.hits.size(),10u);
  for (size_t i=0;i<10;++i) EXPECT_EQ(z.hits[i].size(),i<4?2u:4u);
  auto grid=f.grid;
  auto idx=[&](double x,double y) {
    return int((x-grid.x)/grid.res)+grid.w*int((y-grid.y)/grid.res);
  };
  Cells t(grid.size());
  t[idx(2,2)]=252;
  auto a=Engine().run(grid,t,z.mask,f.inscribed);
  EXPECT_EQ(a.hard[idx(2,2)],0);
  for (auto i:{idx(1,-1.6),idx(1,-2),idx(.58,-2),idx(1.42,-2),idx(1,-2.44)})
    EXPECT_EQ(a.hard[i],0);
  grid.x+=.05;
  EXPECT_THROW(rasterize(grid,f),std::invalid_argument);
  f.objects.back().center.x=20;
  EXPECT_THROW(rasterize(f.grid,f),std::invalid_argument);
}
TEST(R07, StrictIntersection) {
  Grid b{4,4,1,0,0,"map"};
  Field f{b,{{"diamond",{},0,{{1,0},{2,1},{1,2},{0,1}}},
             {"tiny",{3.5,3.5},.001,{}}},.07,"test"};
  auto z=rasterize(b,f);
  EXPECT_EQ(z.hits[0],std::vector<size_t>({0,1,4,5}));
  EXPECT_EQ(z.hits[1],std::vector<size_t>({15}));
}
TEST(R07, RejectConfig) {
  auto doc=YAML::LoadFile(FIELD_PATH);
  auto path=std::filesystem::temp_directory_path()/
      ("r07_"+std::to_string(std::random_device{}())+".yaml");
  auto tryConfig=[&]() {
    std::ofstream(path)<<doc;
    return loadField(path.string());
  };
  doc["robot"].remove("vertices");
  EXPECT_ANY_THROW(tryConfig());
  doc["robot"]["calibrated_radius_m"]=.11;
  EXPECT_DOUBLE_EQ(tryConfig().inscribed,.11);
  doc["objects"][1]["id"]="limit_frame_beam_x0_collision";
  EXPECT_ANY_THROW(tryConfig());
  doc["objects"].remove(1);
  EXPECT_ANY_THROW(tryConfig());
  std::filesystem::remove(path);
}
TEST(R07, CircularAndRecovery) {
  grid_map::GridMap map;
  map.setGeometry({.8,.45},.05,{-.6,-1.775});
  map.setFrameId("map");
  map.setStartIndex({5,3});
  map.add("terrain_cost",0.f);
  grid_map::Position pos(-.925,-1.825);
  map.atPosition("terrain_cost",pos)=180;
  auto msg=grid_map::GridMapRosConverter::toMessage(map);
  Field f{g,{{"tiny",{-.225,-1.575},.01,{}}},.07,"test"};
  Engine e;
  auto run=[&](){return convert(*msg,f,e,{},true);};
  auto a=run();
  EXPECT_EQ(a.terrain[49],180);
  EXPECT_EQ(a.view.data[49],70);
  EXPECT_EQ(a.view.data.back(),100);
  EXPECT_EQ(a.view.info.origin.position.x,-1);
  EXPECT_EQ(a.view.info.origin.position.y,-2);
  grid_map::GridMap reread;
  ASSERT_TRUE(grid_map::GridMapRosConverter::fromMessage(a.debug,reread));
  EXPECT_EQ(reread.atPosition("global_costmap",pos),180);
  auto original=*msg;
  for (float bad:{-1.f,1.2f,253.f,254.f,NAN,INFINITY,256.f}) {
    msg->data[0].data[0]=bad;
    EXPECT_THROW(run(),std::invalid_argument);
  }
  *msg=original; msg->layers.clear(); EXPECT_THROW(run(),std::invalid_argument);
  *msg=original; msg->info.pose.orientation.x=.3; EXPECT_THROW(run(),std::invalid_argument);
  *msg=original; msg->info.resolution=NAN; EXPECT_THROW(run(),std::invalid_argument);
  *msg=original; msg->info.length_x+=.05; EXPECT_THROW(run(),std::invalid_argument);
  *msg=original; msg->data[0].data.pop_back(); EXPECT_THROW(run(),std::invalid_argument);
  *msg=original; msg->header.frame_id="odom"; EXPECT_THROW(run(),std::invalid_argument);
  *msg=original;
  std::fill(msg->data[0].data.begin(),msg->data[0].data.end(),0.f);
  auto b=run();
  EXPECT_EQ(b.values.soft,Cells(g.size()));
  EXPECT_EQ(b.values.cost[49],0);
  EXPECT_EQ(b.debug.layers.size(),7u);
  EXPECT_TRUE(convert(*msg,f,e,{},false).debug.layers.empty());
}
TEST(R07, RandomCircularMessages) {
  std::mt19937 rng(707);
  Engine engine;
  for (int n=0;n<20;++n) {
    Grid s{int(3+rng()%14),int(3+rng()%11),.05,-3.,-4.,"map"};
    Field f{s,{{"pin",{s.x+.025,s.y+.025},.002,{}}},.07,"test"};
    grid_map::GridMap map;
    map.setGeometry({s.w*s.res,s.h*s.res},s.res,
                    {s.x+s.w*s.res/2,s.y+s.h*s.res/2});
    map.setStartIndex({int(rng()%s.w),int(rng()%s.h)});
    map.setFrameId(s.frame);
    map.add("terrain_cost",0.f);
    Cells t(s.size());
    auto center=[&](int i) {
      return grid_map::Position(s.x+(i%s.w+.5)*s.res,s.y+(i/s.w+.5)*s.res);
    };
    for (int i=0;i<s.w*s.h;++i)
      map.atPosition("terrain_cost",center(i))=t[i]=rng()%4?rng()%253:255;
    auto input=grid_map::GridMapRosConverter::toMessage(map);
    auto result=convert(*input,f,engine,{},true);
    grid_map::GridMap raw,debug;
    ASSERT_TRUE(grid_map::GridMapRosConverter::fromMessage(result.raw,raw));
    ASSERT_TRUE(grid_map::GridMapRosConverter::fromMessage(result.debug,debug));
    for (int i=0;i<s.w*s.h;++i) {
      double best=0,dt=INFINITY;
      for (int j=0;j<s.w*s.h;++j) {
        if (!t[j] || t[j]==255) continue;
        double d=(center(i)-center(j)).norm();
        dt=std::min(dt,d);
        if (d<.30+1e-12) best=std::max(best,t[j]*std::exp(-6*d));
      }
      int soft=std::floor(best);
      double dm=(center(i)-center(0)).norm();
      int hard=i==0?254:dm<=.07?253:0;
      int c=hard?hard:t[i]==255?255:std::max(soft,int(t[i]));
      auto pos=center(i);
      EXPECT_EQ(debug.atPosition("terrain_cost",pos),t[i]);
      EXPECT_NEAR(debug.atPosition("terrain_distance",pos),dt,1e-5);
      EXPECT_EQ(debug.atPosition("soft_inflation",pos),soft);
      EXPECT_EQ(debug.atPosition("obstacle_mask",pos),i==0);
      EXPECT_NEAR(debug.atPosition("obstacle_distance",pos),dm,1e-5);
      EXPECT_EQ(debug.atPosition("hard_inflation",pos),hard);
      EXPECT_EQ(debug.atPosition("global_costmap",pos),c);
      EXPECT_EQ(raw.atPosition("global_costmap",pos),c);
      EXPECT_EQ(result.view.data[i],c==255?-1:c==254?100:c==253?99:std::round(98.*c/252));
    }
  }
}
