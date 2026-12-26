#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace robocon_planner
{

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct Pt2D
{
  double x{0.0};
  double y{0.0};
};

inline double dist2D(const Pt2D & a, const Pt2D & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

inline double normalizeAngle(double a)
{
  while (a > kPi) {
    a -= 2.0 * kPi;
  }
  while (a < -kPi) {
    a += 2.0 * kPi;
  }
  return a;
}

std::vector<Pt2D> resampleArcLength(const std::vector<Pt2D> & raw, double step)
{
  if (raw.size() < 2 || step <= 1e-4) {
    return raw;
  }
  std::vector<double> arc(raw.size(), 0.0);
  for (size_t i = 1; i < raw.size(); ++i) {
    arc[i] = arc[i - 1] + dist2D(raw[i - 1], raw[i]);
  }
  const double total = arc.back();
  if (total < 1e-5) {
    return {raw.front(), raw.back()};
  }

  const size_t n_seg = std::max<size_t>(1, static_cast<size_t>(std::llround(total / step)));
  std::vector<Pt2D> out;
  out.reserve(n_seg + 1);
  size_t j = 0;
  for (size_t k = 0; k <= n_seg; ++k) {
    const double target = total * (static_cast<double>(k) / static_cast<double>(n_seg));
    while (j + 1 < arc.size() - 1 && arc[j + 1] < target) {
      ++j;
    }
    const double seg_len = std::max(arc[j + 1] - arc[j], 1e-9);
    const double w = std::clamp((target - arc[j]) / seg_len, 0.0, 1.0);
    out.push_back({
      raw[j].x + w * (raw[j + 1].x - raw[j].x),
      raw[j].y + w * (raw[j + 1].y - raw[j].y)
    });
  }
  return out;
}

std::vector<Pt2D> generateCatmullRomCentripetal(
  const std::vector<Pt2D> & ctrl, double step, double alpha = 0.5)
{
  if (ctrl.size() < 2) {
    return ctrl;
  }
  if (ctrl.size() == 2) {
    return resampleArcLength(ctrl, step);
  }

  // Mirrored virtual endpoints so the spline passes exactly through all control points.
  const Pt2D p0{2.0 * ctrl.front().x - ctrl[1].x, 2.0 * ctrl.front().y - ctrl[1].y};
  const Pt2D pn{
    2.0 * ctrl.back().x - ctrl[ctrl.size() - 2].x,
    2.0 * ctrl.back().y - ctrl[ctrl.size() - 2].y
  };

  std::vector<Pt2D> pts;
  pts.reserve(ctrl.size() + 2);
  pts.push_back(p0);
  pts.insert(pts.end(), ctrl.begin(), ctrl.end());
  pts.push_back(pn);

  std::vector<Pt2D> dense;
  constexpr int kSamples = 40;
  for (size_t i = 1; i + 2 < pts.size(); ++i) {
    const Pt2D & P0 = pts[i - 1];
    const Pt2D & P1 = pts[i];
    const Pt2D & P2 = pts[i + 1];
    const Pt2D & P3 = pts[i + 2];

    auto tj = [alpha](double ti, const Pt2D & a, const Pt2D & b) {
        return ti + std::pow(std::max(dist2D(a, b), 1e-4), alpha);
      };

    const double t0 = 0.0;
    const double t1 = tj(t0, P0, P1);
    const double t2 = tj(t1, P1, P2);
    const double t3 = tj(t2, P2, P3);

    const int s_end = (i + 3 < pts.size()) ? kSamples : (kSamples + 1);
    for (int s = 0; s < s_end; ++s) {
      const double t = t1 + (t2 - t1) * (static_cast<double>(s) / static_cast<double>(kSamples));
      auto lerp = [t](const Pt2D & a, const Pt2D & b, double ta, double tb) {
          const double w = (t - ta) / std::max(tb - ta, 1e-9);
          return Pt2D{(1.0 - w) * a.x + w * b.x, (1.0 - w) * a.y + w * b.y};
        };
      const Pt2D A1 = lerp(P0, P1, t0, t1);
      const Pt2D A2 = lerp(P1, P2, t1, t2);
      const Pt2D A3 = lerp(P2, P3, t2, t3);
      const Pt2D B1 = lerp(A1, A2, t0, t2);
      const Pt2D B2 = lerp(A2, A3, t1, t3);
      dense.push_back(lerp(B1, B2, t1, t2));
    }
  }
  return resampleArcLength(dense, step);
}

std::vector<Pt2D> generateFilletedPolyline(
  const std::vector<Pt2D> & corners, double fillet_radius, double step)
{
  if (corners.size() < 3 || fillet_radius <= 1e-4) {
    return resampleArcLength(corners, step);
  }

  std::vector<Pt2D> poly;
  poly.push_back(corners.front());

  for (size_t i = 1; i + 1 < corners.size(); ++i) {
    const Pt2D & p_prev = corners[i - 1];
    const Pt2D & p_curr = corners[i];
    const Pt2D & p_next = corners[i + 1];

    const double len_in = dist2D(p_curr, p_prev);
    const double len_out = dist2D(p_curr, p_next);
    if (len_in < 1e-4 || len_out < 1e-4) {
      poly.push_back(p_curr);
      continue;
    }

    const Pt2D u_in{(p_prev.x - p_curr.x) / len_in, (p_prev.y - p_curr.y) / len_in};
    const Pt2D u_out{(p_next.x - p_curr.x) / len_out, (p_next.y - p_curr.y) / len_out};
    const double dot = std::clamp(u_in.x * u_out.x + u_in.y * u_out.y, -1.0, 1.0);
    const double alpha = std::acos(dot);

    if (alpha < 0.05 || alpha > kPi - 0.05) {
      poly.push_back(p_curr);
      continue;
    }

    const double half_a = 0.5 * alpha;
    const double tan_half = std::tan(half_a);
    const double max_t = 0.45 * std::min(len_in, len_out);
    const double t = std::min(fillet_radius / std::max(tan_half, 1e-4), max_t);
    const double r_eff = t * tan_half;

    const Pt2D t1{p_curr.x + u_in.x * t, p_curr.y + u_in.y * t};
    const Pt2D t2{p_curr.x + u_out.x * t, p_curr.y + u_out.y * t};

    const double bx = u_in.x + u_out.x;
    const double by = u_in.y + u_out.y;
    const double bnorm = std::hypot(bx, by);
    if (bnorm < 1e-6) {
      poly.push_back(p_curr);
      continue;
    }
    const double center_dist = r_eff / std::max(std::sin(half_a), 1e-4);
    const Pt2D center{
      p_curr.x + (bx / bnorm) * center_dist,
      p_curr.y + (by / bnorm) * center_dist
    };

    const double a1 = std::atan2(t1.y - center.y, t1.x - center.x);
    const double a2 = std::atan2(t2.y - center.y, t2.x - center.x);
    const double sweep = normalizeAngle(a2 - a1);
    const int arc_steps = std::max(6, static_cast<int>(std::ceil(std::abs(sweep) * r_eff / 0.03)));

    for (int s = 0; s <= arc_steps; ++s) {
      const double ang = a1 + sweep * (static_cast<double>(s) / static_cast<double>(arc_steps));
      poly.push_back({center.x + r_eff * std::cos(ang), center.y + r_eff * std::sin(ang)});
    }
  }

  poly.push_back(corners.back());
  return resampleArcLength(poly, step);
}
}  // namespace

enum class MissionState
{
  IDLE,
  DISPATCHING,
  EXECUTING,
  DWELLING,
  PAUSED,
  COMPLETED,
  ABORTED
};

enum class WaypointStatus
{
  PENDING,
  ACTIVE,
  DONE,
  FAILED
};

enum class SegmentType
{
  YASTAR,
  LOCAL_STRAIGHT,
  LOCAL_POLYLINE,
  LOCAL_SPLINE
};

struct Waypoint
{
  std::string name;
  SegmentType type{SegmentType::YASTAR};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double fillet_radius{0.30};
  std::vector<Pt2D> points;
  std::vector<Pt2D> preview_pts;
  std::string profile_str;
  std::string action_mode{"NORMAL"};
  bool proxy_skip{false};
  double dwell_sec{0.5};
  double timeout_sec{35.0};
  WaypointStatus status{WaypointStatus::PENDING};
};

class MissionManagerNode : public rclcpp::Node
{
public:
  MissionManagerNode()
  : Node("mission_manager_node")
  {
    mission_yaml_ = this->declare_parameter<std::string>("mission_yaml", "");
    auto_start_ = this->declare_parameter<bool>("auto_start", false);
    proxy_mode_ = this->declare_parameter<bool>("proxy_mode", false);
    retry_limit_ = this->declare_parameter<int>("retry_limit", 2);
    skip_on_failure_ = this->declare_parameter<bool>("skip_on_failure", false);

    global_frame_ = this->declare_parameter<std::string>("global_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    goal_topic_ = this->declare_parameter<std::string>("goal_topic", "/yastar_goal");
    path_topic_ = this->declare_parameter<std::string>("path_topic", "/global_path");
    follower_event_topic_ =
      this->declare_parameter<std::string>("follower_event_topic", "/follower_event");
    mode_cmd_topic_ = this->declare_parameter<std::string>("mode_cmd_topic", "/locomotion/mode_cmd");
    profile_topic_ = this->declare_parameter<std::string>("profile_topic", "/follower_profile");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/mission_status");
    markers_topic_ = this->declare_parameter<std::string>("markers_topic", "/mission_waypoints");
    reached_debounce_sec_ = this->declare_parameter<double>("reached_debounce_sec", 0.25);
    profile_settle_sec_ = this->declare_parameter<double>("profile_settle_sec", 0.10);
    local_resample_step_ = this->declare_parameter<double>("local_resample_step", 0.05);

    loadWaypoints(mission_yaml_);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    const auto clock_type = this->get_clock()->get_clock_type();
    boot_time_ = rclcpp::Time(0, 0, clock_type);
    mission_start_time_ = rclcpp::Time(0, 0, clock_type);
    dispatch_time_ = rclcpp::Time(0, 0, clock_type);
    profile_sent_time_ = rclcpp::Time(0, 0, clock_type);
    dwell_start_time_ = rclcpp::Time(0, 0, clock_type);

    goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic_, 10);
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
      path_topic_, rclcpp::QoS(1).transient_local().reliable());
    mode_pub_ = this->create_publisher<std_msgs::msg::String>(
      mode_cmd_topic_, rclcpp::QoS(1).transient_local().reliable());
    profile_pub_ = this->create_publisher<std_msgs::msg::String>(
      profile_topic_, rclcpp::QoS(10).reliable());
    status_pub_ = this->create_publisher<std_msgs::msg::String>(status_topic_, 10);
    markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      markers_topic_, rclcpp::QoS(1).transient_local().reliable());

    event_sub_ = this->create_subscription<std_msgs::msg::String>(
      follower_event_topic_, 10,
      std::bind(&MissionManagerNode::followerEventCallback, this, std::placeholders::_1));

    start_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/mission/start",
      std::bind(
        &MissionManagerNode::handleStart, this, std::placeholders::_1, std::placeholders::_2));
    pause_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/mission/pause",
      std::bind(
        &MissionManagerNode::handlePause, this, std::placeholders::_1, std::placeholders::_2));
    reset_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "/mission/reset",
      std::bind(
        &MissionManagerNode::handleReset, this, std::placeholders::_1, std::placeholders::_2));

    // 20 Hz tick allows precise 0.10 s profile settle delay on ROS clock.
    timer_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration::from_seconds(0.05),
      std::bind(&MissionManagerNode::tick, this));

    publishMarkers();
    publishStatus();

    RCLCPP_INFO(
      this->get_logger(),
      "MissionManagerNode started | yaml=\"%s\" (%zu segments) | auto_start=%s | proxy_mode=%s | "
      "retry_limit=%d | skip_on_failure=%s | profile_settle=%.2fs | resample=%.2fm",
      mission_yaml_.c_str(), waypoints_.size(), auto_start_ ? "true" : "false",
      proxy_mode_ ? "true" : "false", retry_limit_, skip_on_failure_ ? "true" : "false",
      profile_settle_sec_, local_resample_step_);
  }

private:
  static SegmentType parseSegmentType(const std::string & s)
  {
    if (s == "LOCAL_STRAIGHT") {
      return SegmentType::LOCAL_STRAIGHT;
    }
    if (s == "LOCAL_POLYLINE") {
      return SegmentType::LOCAL_POLYLINE;
    }
    if (s == "LOCAL_SPLINE") {
      return SegmentType::LOCAL_SPLINE;
    }
    return SegmentType::YASTAR;
  }

  static const char * segmentTypeName(SegmentType t)
  {
    switch (t) {
      case SegmentType::LOCAL_STRAIGHT:
        return "LOCAL_STRAIGHT";
      case SegmentType::LOCAL_POLYLINE:
        return "LOCAL_POLYLINE";
      case SegmentType::LOCAL_SPLINE:
        return "LOCAL_SPLINE";
      case SegmentType::YASTAR:
      default:
        return "YASTAR";
    }
  }

  void loadWaypoints(const std::string & path)
  {
    waypoints_.clear();
    if (path.empty()) {
      RCLCPP_WARN(this->get_logger(), "mission_yaml parameter is empty.");
      return;
    }

    try {
      const YAML::Node root = YAML::LoadFile(path);
      const YAML::Node list = root["waypoints"];
      if (!list || !list.IsSequence()) {
        RCLCPP_ERROR(
          this->get_logger(), "Invalid mission YAML (missing 'waypoints' list): %s", path.c_str());
        return;
      }

      for (size_t i = 0; i < list.size(); ++i) {
        const auto & item = list[i];
        Waypoint wp;
        wp.name = item["name"] ? item["name"].as<std::string>() : ("wp_" + std::to_string(i + 1));
        if (item["type"]) {
          wp.type = parseSegmentType(item["type"].as<std::string>());
        }
        if (item["points"] && item["points"].IsSequence()) {
          for (const auto & p : item["points"]) {
            if (p.IsSequence() && p.size() >= 2) {
              wp.points.push_back({p[0].as<double>(), p[1].as<double>()});
            }
          }
        }
        if (item["x"] && item["y"]) {
          wp.x = item["x"].as<double>();
          wp.y = item["y"].as<double>();
        } else if (!wp.points.empty()) {
          wp.x = wp.points.back().x;
          wp.y = wp.points.back().y;
        }
        wp.yaw = item["yaw"] ? item["yaw"].as<double>() : 0.0;
        wp.fillet_radius = item["fillet_radius"] ? item["fillet_radius"].as<double>() : 0.30;
        wp.action_mode = item["action_mode"] ? item["action_mode"].as<std::string>() : "NORMAL";
        wp.proxy_skip = item["proxy_skip"] ? item["proxy_skip"].as<bool>() : false;
        wp.dwell_sec = item["dwell_sec"] ? item["dwell_sec"].as<double>() : 0.5;
        wp.timeout_sec = item["timeout_sec"] ? item["timeout_sec"].as<double>() : 35.0;

        if (wp.type != SegmentType::YASTAR && wp.points.size() >= 2) {
          if (wp.type == SegmentType::LOCAL_STRAIGHT) {
            wp.preview_pts = resampleArcLength(wp.points, local_resample_step_);
          } else if (wp.type == SegmentType::LOCAL_POLYLINE) {
            wp.preview_pts = generateFilletedPolyline(
              wp.points, wp.fillet_radius, local_resample_step_);
          } else if (wp.type == SegmentType::LOCAL_SPLINE) {
            wp.preview_pts = generateCatmullRomCentripetal(
              wp.points, local_resample_step_, 0.5);
          }
        }

        if (item["profile"] && item["profile"].IsMap()) {
          std::ostringstream pss;
          bool first = true;
          for (auto it = item["profile"].begin(); it != item["profile"].end(); ++it) {
            if (!first) {
              pss << ';';
            }
            first = false;
            pss << it->first.as<std::string>() << '=' << it->second.as<std::string>();
          }
          wp.profile_str = pss.str();
        }

        wp.status = WaypointStatus::PENDING;
        waypoints_.push_back(std::move(wp));
      }
    } catch (const std::exception & ex) {
      RCLCPP_ERROR(this->get_logger(), "Failed to parse mission YAML %s: %s", path.c_str(), ex.what());
      waypoints_.clear();
    }
  }

  void publishEmptyPathStop()
  {
    nav_msgs::msg::Path empty;
    empty.header.stamp = this->now();
    empty.header.frame_id = global_frame_;
    path_pub_->publish(empty);
  }

  nav_msgs::msg::Path buildPathFromPoints(
    const std::vector<Pt2D> & pts, double final_yaw, const rclcpp::Time & stamp) const
  {
    nav_msgs::msg::Path msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = global_frame_;
    msg.poses.reserve(pts.size());

    double last_yaw = final_yaw;
    for (size_t i = 0; i < pts.size(); ++i) {
      if (i + 1 < pts.size()) {
        const double dx = pts[i + 1].x - pts[i].x;
        const double dy = pts[i + 1].y - pts[i].y;
        if (std::hypot(dx, dy) > 1e-5) {
          last_yaw = std::atan2(dy, dx);
        }
      }

      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, (i + 1 == pts.size()) ? final_yaw : last_yaw);

      geometry_msgs::msg::PoseStamped pose;
      pose.header = msg.header;
      pose.pose.position.x = pts[i].x;
      pose.pose.position.y = pts[i].y;
      pose.pose.position.z = 0.0;
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      msg.poses.push_back(std::move(pose));
    }
    return msg;
  }

  bool dispatchLocalTrajectory(const Waypoint & wp, const rclcpp::Time & now)
  {
    std::vector<Pt2D> source_pts = wp.points;
    if (source_pts.empty()) {
      try {
        const auto tf_base = tf_buffer_->lookupTransform(
          global_frame_, base_frame_, tf2::TimePointZero);
        source_pts.push_back({
          tf_base.transform.translation.x,
          tf_base.transform.translation.y
        });
        source_pts.push_back({wp.x, wp.y});
      } catch (const tf2::TransformException & ex) {
        RCLCPP_ERROR(
          this->get_logger(),
          "LOCAL_* segment %s missing points and TF lookup failed: %s",
          wp.name.c_str(), ex.what());
        return false;
      }
    }

    std::vector<Pt2D> traj;
    if (wp.type == SegmentType::LOCAL_STRAIGHT) {
      traj = resampleArcLength(source_pts, local_resample_step_);
    } else if (wp.type == SegmentType::LOCAL_POLYLINE) {
      traj = generateFilletedPolyline(source_pts, wp.fillet_radius, local_resample_step_);
    } else {
      traj = generateCatmullRomCentripetal(source_pts, local_resample_step_, 0.5);
    }

    if (traj.size() < 2) {
      RCLCPP_ERROR(
        this->get_logger(), "Generated empty local trajectory for segment %s", wp.name.c_str());
      return false;
    }

    path_pub_->publish(buildPathFromPoints(traj, wp.yaw, now));
    RCLCPP_INFO(
      this->get_logger(),
      "Published %s [%zu/%zu] %s: %zu pts -> (%.2f, %.2f, yaw=%.2f) | mode=%s | retry=%d/%d",
      segmentTypeName(wp.type), current_idx_ + 1, waypoints_.size(), wp.name.c_str(),
      traj.size(), traj.back().x, traj.back().y, wp.yaw, wp.action_mode.c_str(),
      retries_, retry_limit_);
    return true;
  }

  void dispatchCurrentWaypoint(const rclcpp::Time & now)
  {
    if (current_idx_ >= waypoints_.size()) {
      finishMission();
      return;
    }

    auto & wp = waypoints_[current_idx_];

    if (proxy_mode_ && wp.proxy_skip) {
      wp.status = WaypointStatus::DONE;
      profile_sent_ = false;
      retries_ = 0;
      RCLCPP_INFO(
        this->get_logger(),
        "[PROXY SKIP] Skipping 3D obstacle segment [%zu/%zu] %s (mode=%s)",
        current_idx_ + 1, waypoints_.size(), wp.name.c_str(), wp.action_mode.c_str());
      ++current_idx_;
      if (current_idx_ >= waypoints_.size()) {
        finishMission();
      } else {
        state_ = MissionState::DISPATCHING;
      }
      return;
    }

    // Phase 1: publish mode_cmd + follower_profile, then wait profile_settle_sec_ on ROS clock.
    if (!profile_sent_) {
      wp.status = WaypointStatus::ACTIVE;

      std_msgs::msg::String mode_msg;
      mode_msg.data = wp.action_mode;
      mode_pub_->publish(mode_msg);

      std_msgs::msg::String prof_msg;
      prof_msg.data = wp.profile_str;
      profile_pub_->publish(prof_msg);

      profile_sent_time_ = now;
      profile_sent_ = true;
      return;
    }

    if ((now - profile_sent_time_).seconds() < profile_settle_sec_) {
      return;
    }

    // Phase 2: dispatch goal (YASTAR) or local trajectory (LOCAL_*).
    profile_sent_ = false;
    if (wp.type == SegmentType::YASTAR) {
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, wp.yaw);

      geometry_msgs::msg::PoseStamped goal;
      goal.header.stamp = now;
      goal.header.frame_id = global_frame_;
      goal.pose.position.x = wp.x;
      goal.pose.position.y = wp.y;
      goal.pose.position.z = 0.0;
      goal.pose.orientation.x = q.x();
      goal.pose.orientation.y = q.y();
      goal.pose.orientation.z = q.z();
      goal.pose.orientation.w = q.w();
      goal_pub_->publish(goal);

      RCLCPP_INFO(
        this->get_logger(),
        "Dispatched YASTAR [%zu/%zu] %s (%.2f, %.2f, yaw=%.2f) | mode=%s | retry=%d/%d",
        current_idx_ + 1, waypoints_.size(), wp.name.c_str(), wp.x, wp.y, wp.yaw,
        wp.action_mode.c_str(), retries_, retry_limit_);
    } else if (!dispatchLocalTrajectory(wp, now)) {
      handleFailure("local trajectory generation failed");
      return;
    }

    dispatch_time_ = now;
    state_ = MissionState::EXECUTING;
  }

  void finishMission()
  {
    const double total_s = (mission_start_time_.nanoseconds() > 0)
      ? (this->now() - mission_start_time_).seconds()
      : 0.0;
    state_ = MissionState::COMPLETED;
    profile_sent_ = false;
    RCLCPP_INFO(
      this->get_logger(),
      "Mission COMPLETED (%zu segments) in %.2f s.", waypoints_.size(), total_s);
  }

  void handleFailure(const std::string & reason)
  {
    if (current_idx_ >= waypoints_.size()) {
      return;
    }
    auto & wp = waypoints_[current_idx_];
    profile_sent_ = false;

    if (retries_ < retry_limit_) {
      ++retries_;
      RCLCPP_WARN(
        this->get_logger(),
        "Segment [%zu/%zu] %s failed (%s). Retrying %d/%d.",
        current_idx_ + 1, waypoints_.size(), wp.name.c_str(), reason.c_str(),
        retries_, retry_limit_);
      state_ = MissionState::DISPATCHING;
      return;
    }

    wp.status = WaypointStatus::FAILED;
    if (skip_on_failure_) {
      RCLCPP_WARN(
        this->get_logger(),
        "Segment [%zu/%zu] %s exceeded retry_limit (%d). Skipping to next.",
        current_idx_ + 1, waypoints_.size(), wp.name.c_str(), retry_limit_);
      retries_ = 0;
      ++current_idx_;
      if (current_idx_ >= waypoints_.size()) {
        finishMission();
      } else {
        state_ = MissionState::DISPATCHING;
      }
    } else {
      RCLCPP_ERROR(
        this->get_logger(),
        "Segment [%zu/%zu] %s exceeded retry_limit (%d) (%s). Aborting mission.",
        current_idx_ + 1, waypoints_.size(), wp.name.c_str(), retry_limit_, reason.c_str());
      publishEmptyPathStop();
      state_ = MissionState::ABORTED;
    }
  }

  void followerEventCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    if (state_ != MissionState::EXECUTING || current_idx_ >= waypoints_.size()) {
      return;
    }

    const std::string & evt = msg->data;
    const rclcpp::Time now = this->now();
    const double since_dispatch = (dispatch_time_.nanoseconds() > 0)
      ? (now - dispatch_time_).seconds()
      : 0.0;

    if (evt == "REACHED") {
      if (since_dispatch < reached_debounce_sec_) {
        return;
      }
      auto & wp = waypoints_[current_idx_];
      wp.status = WaypointStatus::DONE;
      retries_ = 0;
      RCLCPP_INFO(
        this->get_logger(),
        "Reached [%zu/%zu] %s in %.2f s (dwell=%.2f s).",
        current_idx_ + 1, waypoints_.size(), wp.name.c_str(), since_dispatch, wp.dwell_sec);

      if (current_idx_ + 1 >= waypoints_.size() && wp.dwell_sec <= 0.0) {
        finishMission();
      } else {
        dwell_start_time_ = now;
        state_ = MissionState::DWELLING;
      }
    } else if (evt == "FAILED") {
      handleFailure("follower FAILED");
    } else if (evt == "BLOCKED") {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000,
        "Follower reported BLOCKED on [%zu/%zu] %s.",
        current_idx_ + 1, waypoints_.size(), waypoints_[current_idx_].name.c_str());
    }
  }

  void handleStart(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (waypoints_.empty()) {
      res->success = false;
      res->message = "No waypoints loaded.";
      return;
    }
    if (state_ == MissionState::COMPLETED || state_ == MissionState::ABORTED) {
      res->success = false;
      res->message = "Mission finished or aborted; call /mission/reset first.";
      return;
    }
    if (state_ == MissionState::EXECUTING || state_ == MissionState::DISPATCHING ||
      state_ == MissionState::DWELLING)
    {
      res->success = true;
      res->message = "Mission already running.";
      return;
    }
    if (state_ == MissionState::IDLE) {
      mission_start_time_ = this->now();
    }
    retries_ = 0;
    profile_sent_ = false;
    state_ = MissionState::DISPATCHING;
    res->success = true;
    res->message = "Mission started/resumed.";
  }

  void handlePause(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (state_ == MissionState::DISPATCHING || state_ == MissionState::EXECUTING ||
      state_ == MissionState::DWELLING)
    {
      publishEmptyPathStop();
      profile_sent_ = false;
      state_ = MissionState::PAUSED;
      res->success = true;
      res->message = "Mission paused and robot stopped.";
      RCLCPP_INFO(
        this->get_logger(), "Mission PAUSED at [%zu/%zu].", current_idx_ + 1, waypoints_.size());
    } else {
      res->success = false;
      res->message = "Mission is not running.";
    }
  }

  void handleReset(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    publishEmptyPathStop();
    current_idx_ = 0;
    retries_ = 0;
    profile_sent_ = false;
    auto_started_ = true;  // Prevent immediate re-auto-start after manual reset.
    for (auto & wp : waypoints_) {
      wp.status = WaypointStatus::PENDING;
    }
    state_ = MissionState::IDLE;
    res->success = true;
    res->message = "Mission reset to segment 0 (IDLE).";
    RCLCPP_INFO(this->get_logger(), "Mission RESET to IDLE.");
  }

  void tick()
  {
    const rclcpp::Time now = this->now();
    if (now.nanoseconds() == 0) {
      return;
    }
    if (!boot_time_init_) {
      boot_time_ = now;
      boot_time_init_ = true;
    }

    if (auto_start_ && !auto_started_ && state_ == MissionState::IDLE && !waypoints_.empty()) {
      const double since_boot = (now - boot_time_).seconds();
      if (since_boot >= 1.5) {
        auto_started_ = true;
        mission_start_time_ = now;
        retries_ = 0;
        profile_sent_ = false;
        state_ = MissionState::DISPATCHING;
        RCLCPP_INFO(this->get_logger(), "Auto-starting mission after startup grace period.");
      }
    }

    switch (state_) {
      case MissionState::DISPATCHING:
        dispatchCurrentWaypoint(now);
        break;

      case MissionState::EXECUTING:
        if (current_idx_ < waypoints_.size() && dispatch_time_.nanoseconds() > 0) {
          const double elapsed = (now - dispatch_time_).seconds();
          if (elapsed >= waypoints_[current_idx_].timeout_sec) {
            handleFailure("timeout");
          }
        }
        break;

      case MissionState::DWELLING:
        if (current_idx_ < waypoints_.size() && dwell_start_time_.nanoseconds() > 0) {
          const double dwelled = (now - dwell_start_time_).seconds();
          if (dwelled >= waypoints_[current_idx_].dwell_sec) {
            ++current_idx_;
            if (current_idx_ >= waypoints_.size()) {
              finishMission();
            } else {
              profile_sent_ = false;
              state_ = MissionState::DISPATCHING;
            }
          }
        }
        break;

      case MissionState::IDLE:
      case MissionState::PAUSED:
      case MissionState::COMPLETED:
      case MissionState::ABORTED:
        break;
    }

    // Publish status/markers at 5 Hz (every 4th 20 Hz tick).
    if ((tick_count_++ % 4) == 0) {
      publishStatus();
      publishMarkers();
    }
  }

  void publishStatus() const
  {
    std::ostringstream oss;
    switch (state_) {
      case MissionState::IDLE:
        oss << "IDLE";
        break;
      case MissionState::DISPATCHING:
      case MissionState::EXECUTING:
        oss << "RUNNING";
        break;
      case MissionState::DWELLING:
        oss << "DWELLING";
        break;
      case MissionState::PAUSED:
        oss << "PAUSED";
        break;
      case MissionState::COMPLETED:
        oss << "COMPLETED";
        break;
      case MissionState::ABORTED:
        oss << "ABORTED";
        break;
    }

    if (!waypoints_.empty() && current_idx_ < waypoints_.size()) {
      const auto & wp = waypoints_[current_idx_];
      oss << " [" << (current_idx_ + 1) << "/" << waypoints_.size() << "] "
          << wp.name << " (" << segmentTypeName(wp.type) << ", mode=" << wp.action_mode << ")";
    } else if (!waypoints_.empty()) {
      oss << " [" << waypoints_.size() << "/" << waypoints_.size() << "]";
    }

    std_msgs::msg::String msg;
    msg.data = oss.str();
    status_pub_->publish(msg);
  }

  void publishMarkers() const
  {
    visualization_msgs::msg::MarkerArray arr;
    const rclcpp::Time stamp = this->now();
    int ctrl_id = 0;

    for (size_t i = 0; i < waypoints_.size(); ++i) {
      const auto & wp = waypoints_[i];

      float r = 0.78f;
      float g = 0.78f;
      float b = 0.78f;
      if (wp.status == WaypointStatus::DONE) {
        r = 0.1f;
        g = 0.9f;
        b = 0.2f;
      } else if (wp.status == WaypointStatus::ACTIVE) {
        r = 1.0f;
        g = 0.85f;
        b = 0.0f;
      } else if (wp.status == WaypointStatus::FAILED) {
        r = 1.0f;
        g = 0.15f;
        b = 0.15f;
      }

      visualization_msgs::msg::Marker sphere;
      sphere.header.stamp = stamp;
      sphere.header.frame_id = global_frame_;
      sphere.ns = "mission_spheres";
      sphere.id = static_cast<int>(i);
      sphere.type = visualization_msgs::msg::Marker::SPHERE;
      sphere.action = visualization_msgs::msg::Marker::ADD;
      sphere.pose.position.x = wp.x;
      sphere.pose.position.y = wp.y;
      sphere.pose.position.z = 0.12;
      sphere.pose.orientation.w = 1.0;
      sphere.scale.x = 0.22;
      sphere.scale.y = 0.22;
      sphere.scale.z = 0.22;
      sphere.color.r = r;
      sphere.color.g = g;
      sphere.color.b = b;
      sphere.color.a = 0.95f;
      arr.markers.push_back(std::move(sphere));

      visualization_msgs::msg::Marker label;
      label.header.stamp = stamp;
      label.header.frame_id = global_frame_;
      label.ns = "mission_labels";
      label.id = static_cast<int>(i);
      label.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      label.action = visualization_msgs::msg::Marker::ADD;
      label.pose.position.x = wp.x;
      label.pose.position.y = wp.y;
      label.pose.position.z = 0.42;
      label.pose.orientation.w = 1.0;
      label.scale.z = 0.18;
      label.color.r = 1.0f;
      label.color.g = 1.0f;
      label.color.b = 1.0f;
      label.color.a = 1.0f;
      label.text = std::to_string(i + 1) + ":" + wp.name;
      arr.markers.push_back(std::move(label));

      // Render translucent LINE_STRIP trajectory preview for all LOCAL_* segments.
      if (wp.type != SegmentType::YASTAR && wp.preview_pts.size() >= 2) {
        visualization_msgs::msg::Marker traj_m;
        traj_m.header.stamp = stamp;
        traj_m.header.frame_id = global_frame_;
        traj_m.ns = "local_traj_preview";
        traj_m.id = static_cast<int>(i);
        traj_m.type = visualization_msgs::msg::Marker::LINE_STRIP;
        traj_m.action = visualization_msgs::msg::Marker::ADD;
        traj_m.pose.orientation.w = 1.0;
        traj_m.scale.x = 0.035;
        if (wp.proxy_skip) {
          // 3D obstacle crossing preview: translucent warm orange/yellow.
          traj_m.color.r = 1.0f;
          traj_m.color.g = 0.65f;
          traj_m.color.b = 0.10f;
          traj_m.color.a = 0.65f;
        } else {
          // Planar local trajectory preview: translucent light cyan.
          traj_m.color.r = 0.10f;
          traj_m.color.g = 0.90f;
          traj_m.color.b = 1.0f;
          traj_m.color.a = 0.70f;
        }
        traj_m.points.reserve(wp.preview_pts.size());
        for (const auto & pt : wp.preview_pts) {
          geometry_msgs::msg::Point gp;
          gp.x = pt.x;
          gp.y = pt.y;
          gp.z = 0.04;
          traj_m.points.push_back(gp);
        }
        arr.markers.push_back(std::move(traj_m));
      }

      // Render spline control points for LOCAL_SPLINE segments.
      if (wp.type == SegmentType::LOCAL_SPLINE) {
        for (const auto & cp : wp.points) {
          visualization_msgs::msg::Marker m;
          m.header.stamp = stamp;
          m.header.frame_id = global_frame_;
          m.ns = "spline_ctrl_pts";
          m.id = ctrl_id++;
          m.type = visualization_msgs::msg::Marker::SPHERE;
          m.action = visualization_msgs::msg::Marker::ADD;
          m.pose.position.x = cp.x;
          m.pose.position.y = cp.y;
          m.pose.position.z = 0.06;
          m.pose.orientation.w = 1.0;
          m.scale.x = 0.09;
          m.scale.y = 0.09;
          m.scale.z = 0.09;
          m.color.r = 0.0f;
          m.color.g = 0.85f;
          m.color.b = 1.0f;
          m.color.a = 0.85f;
          arr.markers.push_back(std::move(m));
        }
      }
    }

    // Render the 3 slalom Ø300 mm mandatory reach zones as green LINE_STRIP rings.
    static constexpr double kReachCenters[3][2] = {
      {6.0000, 0.2500},    // L_reach_B (North)
      {6.3182, -2.3182},   // L_reach_C (SE corner)
      {2.8500, -2.0000}    // L_reach_A (West)
    };
    constexpr double kReachRadius = 0.15;
    constexpr int kRingSegs = 24;
    for (int ri = 0; ri < 3; ++ri) {
      visualization_msgs::msg::Marker ring;
      ring.header.stamp = stamp;
      ring.header.frame_id = global_frame_;
      ring.ns = "slalom_reach_rings";
      ring.id = ri;
      ring.type = visualization_msgs::msg::Marker::LINE_STRIP;
      ring.action = visualization_msgs::msg::Marker::ADD;
      ring.pose.orientation.w = 1.0;
      ring.scale.x = 0.03;
      ring.color.r = 0.1f;
      ring.color.g = 1.0f;
      ring.color.b = 0.2f;
      ring.color.a = 0.95f;
      ring.points.reserve(kRingSegs + 1);
      for (int s = 0; s <= kRingSegs; ++s) {
        const double ang = 2.0 * kPi * (static_cast<double>(s) / static_cast<double>(kRingSegs));
        geometry_msgs::msg::Point p;
        p.x = kReachCenters[ri][0] + kReachRadius * std::cos(ang);
        p.y = kReachCenters[ri][1] + kReachRadius * std::sin(ang);
        p.z = 0.03;
        ring.points.push_back(p);
      }
      arr.markers.push_back(std::move(ring));
    }

    markers_pub_->publish(arr);
  }

  // Parameters
  std::string mission_yaml_;
  bool auto_start_{false};
  bool proxy_mode_{false};
  int retry_limit_{2};
  bool skip_on_failure_{false};

  std::string global_frame_;
  std::string base_frame_;
  std::string goal_topic_;
  std::string path_topic_;
  std::string follower_event_topic_;
  std::string mode_cmd_topic_;
  std::string profile_topic_;
  std::string status_topic_;
  std::string markers_topic_;
  double reached_debounce_sec_{0.25};
  double profile_settle_sec_{0.10};
  double local_resample_step_{0.05};

  // State
  std::vector<Waypoint> waypoints_;
  size_t current_idx_{0};
  int retries_{0};
  size_t tick_count_{0};
  bool auto_started_{false};
  bool boot_time_init_{false};
  bool profile_sent_{false};
  MissionState state_{MissionState::IDLE};

  rclcpp::Time boot_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time mission_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time dispatch_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time profile_sent_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time dwell_start_time_{0, 0, RCL_ROS_TIME};

  // ROS interfaces
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr profile_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr event_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robocon_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robocon_planner::MissionManagerNode>());
  rclcpp::shutdown();
  return 0;
}
