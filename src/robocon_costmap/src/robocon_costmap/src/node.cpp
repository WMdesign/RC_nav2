#include "robocon_costmap/crop.hpp"
#include "robocon_costmap/adapter.hpp"
#include "robocon_costmap/inflation_adapter.hpp"
#include <rclcpp/rclcpp.hpp>

namespace {
rc::Triple triple(rclcpp::Node& n, const char* key, rc::Triple fallback) {
  auto values = n.declare_parameter<std::vector<double>>(key,
    std::vector<double>(fallback.begin(), fallback.end()));
  if (values.size() != 3) throw std::invalid_argument(std::string(key)+" needs 3 entries");
  std::copy(values.begin(),values.end(),fallback.begin());
  return fallback;
}
}

int main(int argc, char** argv) {
  rclcpp::init(argc,argv);
  auto node = std::make_shared<rclcpp::Node>("traversability_node");
  int status = 0;
  try {
    rc::Params p;
    p.radius = node->declare_parameter("radius_m",p.radius);
    p.half = triple(*node,"half_points",p.half);
    p.weight = triple(*node,"weights",p.weight);
    p.validate();
    auto layer = node->declare_parameter<std::string>("input_layer","surface_elevation");
    auto in = node->declare_parameter<std::string>("input_topic","/robocon/elevation_map");
    auto out = node->declare_parameter<std::string>("output_topic","/robocon/traversability_map");
    auto depth = node->declare_parameter<int>("input_depth",1);
    if (depth < 1 || layer.empty()) throw std::invalid_argument("invalid input_depth or layer");
    rclcpp::QoS qos(depth);
    if (node->declare_parameter("input_reliable",true)) qos.reliable();
    else qos.best_effort();
    if (node->declare_parameter("input_transient_local",true)) qos.transient_local();
    auto pub = node->create_publisher<rc::Msg>(out,rclcpp::QoS(1).reliable().transient_local());
    const auto output_qos = rclcpp::QoS(1).reliable().transient_local();
    auto raw = node->create_publisher<rc::Msg>(
        node->declare_parameter("raw_topic","/robocon/global_costmap_raw"),output_qos);
    auto view = node->create_publisher<rc::Display>(
        node->declare_parameter("cost_topic","/robocon/global_costmap"),output_qos);
    rc::r07::Engine engine;
    rc::r07::Options options;
    rc::r07::Field field{};
    rclcpp::Publisher<rc::Msg>::SharedPtr inflated, debug;
    rclcpp::Publisher<rc::Display>::SharedPtr final_view;
    int crop=0;
    if (node->declare_parameter("r07_enabled",false)) {
      options.radius=node->declare_parameter("soft_radius_m",.30);
      options.decay=node->declare_parameter("soft_decay_per_m",6.);
      options.hard_radius=node->declare_parameter("hard_radius_m",0.);
      options.hard_decay=node->declare_parameter("hard_decay_per_m",6.);
      options.independent_boundary=node->declare_parameter("independent_boundary",false);
      options.boundary_radius=node->declare_parameter("boundary_radius_m",options.boundary_radius);
      options.boundary_decay=node->declare_parameter("boundary_decay_per_m",options.boundary_decay);
      options.boundary_max=node->declare_parameter<int64_t>("boundary_max_cost",options.boundary_max);
      field=rc::r07::loadField(node->declare_parameter<std::string>("r07_field",""));
      options.validate(field.inscribed);
      const double offset=node->declare_parameter("boundary.outward_offset",0.);
      if (offset!=0 && !options.independent_boundary)
        throw std::invalid_argument("outward_offset requires independent_boundary");
      // 启动时从原始场地一次求解。每帧只用 Fd 栅格化，不混入 F0 场外种子。
      const auto original=field.boundary;
      field.boundary=rc::r07::outwardBoundary(field,offset);
      crop=node->declare_parameter<int>("output_crop_cells",0);
      if (crop) {
        const auto& g=field.grid;
        rc::crop::check(g.w,g.h,crop,g.size());
        if (!options.independent_boundary || field.boundary.empty())
          throw std::invalid_argument("crop requires independent boundary");
        for (const auto& v:field.boundary) {
          double gap=std::min({v.x-g.x,g.x+g.w*g.res-v.x,v.y-g.y,g.y+g.h*g.res-v.y});
          if (gap+1e-10<(crop+1)*g.res) throw std::invalid_argument("crop loses exterior seeds");
        }
        RCLCPP_INFO(node->get_logger(),"output=%dx%d origin=(%.9f,%.9f) crop=%d internal follows",
          g.w-2*crop,g.h-2*crop,g.x+crop*g.res,g.y+crop*g.res,crop);
      }
      for (size_t i=0;i<original.size();++i)
        RCLCPP_INFO(node->get_logger(),"vertex %zu F0=(%.6f,%.6f) Fd=(%.6f,%.6f)",
                    i,original[i].x,original[i].y,field.boundary[i].x,field.boundary[i].y);
      rc::r07::rasterize(field.grid,field,options.independent_boundary);
      if (!field.boundary.empty()) {
        auto& g=field.grid;
        double l=INFINITY,b=INFINITY,u=-INFINITY,t=-INFINITY;
        for (auto v:field.boundary) {
          l=std::min(l,v.x); u=std::max(u,v.x); b=std::min(b,v.y); t=std::max(t,v.y);
          RCLCPP_INFO(node->get_logger(),"field vertex %s (%.6f,%.6f)",g.frame.c_str(),v.x,v.y);
        }
        bool c=options.independent_boundary;
        RCLCPP_INFO(node->get_logger(),
          "grid=%dx%d q=%.6f origin=(%.6f,%.6f) padding(L,R,B,T)=(%.6f,%.6f,%.6f,%.6f) "
          "offset=%.9f hard=EDT r=%.17g obstacle=(%.6f,%.6f) boundary=%s R=%.6f k=%.6f max=%ld",
          g.w,g.h,g.res,g.x,g.y,l-g.x,g.x+g.w*g.res-u,b-g.y,g.y+g.h*g.res-t,offset,field.inscribed,
          options.hard_radius,options.hard_decay,c?"line":"EDT",
          c?options.boundary_radius:options.hard_radius,c?options.boundary_decay:options.hard_decay,
          long(c?options.boundary_max:252));
      }
      RCLCPP_INFO(node->get_logger(),"R07 %s r=%.6f m R=%.6f m k=%.6f /m",
                  field.source.c_str(),field.inscribed,options.radius,options.decay);
      inflated=node->create_publisher<rc::Msg>("/robocon/r07/global_costmap_raw",output_qos);
      final_view=node->create_publisher<rc::Display>("/robocon/r07/global_costmap",output_qos);
      if (node->declare_parameter("r07_debug",true))
        debug=node->create_publisher<rc::Msg>("/robocon/r07/debug",output_qos);
    }
    auto sub = node->create_subscription<rc::Msg>(in,qos,[&](rc::Msg::ConstSharedPtr msg) {
      try {
        rc::Stats s;
        double ms;
        rc::Costs costs;
        auto result = rc::process(*msg,layer,p,s,ms,&costs);
        if (costs.abnormal)
          RCLCPP_WARN(node->get_logger(),"invalid traversability (infinite/out of range): %zu",
                      costs.abnormal);
        // O09 的窗口计算和距离变换需要外圈观测。只在各路发布前收窄。
        rc::crop::apply(*result,crop);
        pub->publish(std::move(result));
        // 在 R06 移交所有权前只读同帧。R07 拒帧不能阻断 R06 输出。
        if (inflated) {
          try {
            auto frame=rc::r07::convert(*costs.raw,field,engine,options,bool(debug));
            std::string missing;
            for (size_t j=0;j<field.objects.size();++j) {
              const auto& hits=frame.raster.hits[j];
              if (std::none_of(hits.begin(),hits.end(),[&](size_t i) {
                    return frame.terrain[i]>0 && frame.terrain[i]<=252;
                  }))
                missing+=" "+field.objects[j].id;
            }
            if (!missing.empty())
              RCLCPP_WARN_THROTTLE(node->get_logger(),*node->get_clock(),30000,
                  "no R06 source, hard retained:%s",missing.c_str());
            rc::crop::apply(frame.raw,crop);
            rc::crop::apply(frame.view,crop,msg->info.resolution);
            if (debug) rc::crop::apply(frame.debug,crop);
            inflated->publish(frame.raw);
            final_view->publish(frame.view);
            if (debug) debug->publish(frame.debug);
            auto& a=frame.values;
            RCLCPP_INFO(node->get_logger(),
              "R07 covered=%zu unknown=%zu ms=%.6f,%.6f,%.6f,%.6f,%.6f",
              a.covered,a.unknown,a.terrain_ms,a.soft_ms,a.obstacle_ms,a.fusion_ms,a.total_ms);
          } catch (const std::exception& e) {
            RCLCPP_ERROR(node->get_logger(),"R07 rejected frame: %s",e.what());
          }
        }
        rc::crop::apply(*costs.raw,crop);
        rc::crop::apply(costs.view,crop,msg->info.resolution);
        raw->publish(std::move(costs.raw));
        view->publish(costs.view);
        RCLCPP_INFO(node->get_logger(),
          "layer=%s valid=%zu center=%zu window=%zu few=%zu rank=%zu core_ms=%.6f cost_ms=%.6f nan=%zu abnormal=%zu",
          layer.c_str(),s.valid,s.center,s.window,s.few,s.rank,ms,costs.ms,costs.missing,costs.abnormal);
      } catch (const std::exception& e) {
        RCLCPP_ERROR(node->get_logger(),"rejected frame: %s",e.what());
      }
    });
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(),"%s",e.what());
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
