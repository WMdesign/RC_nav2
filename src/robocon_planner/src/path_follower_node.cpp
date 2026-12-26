#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace robocon_planner
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
std::atomic<bool> g_stop_requested{false};

void signalHandler(int)
{
  g_stop_requested.store(true);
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

inline double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  tf2::Matrix3x3(tf2::Quaternion(q.x, q.y, q.z, q.w)).getRPY(roll, pitch, yaw);
  return yaw;
}

inline double applyAccelLimit(double curr, double target, double max_delta)
{
  return std::clamp(target, curr - max_delta, curr + max_delta);
}
}  // namespace

enum class FollowerState
{
  IDLE,
  ALIGN_START,
  TRACKING,
  ALIGN_GOAL,
  BLOCKED
};

class PathFollowerNode : public rclcpp::Node
{
public:
  PathFollowerNode()
  : Node("path_follower_node")
  {
    control_rate_ = this->declare_parameter<double>("control_rate", 20.0);
    global_frame_ = this->declare_parameter<std::string>("global_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");

    path_topic_ = this->declare_parameter<std::string>("path_topic", "/global_path");
    costmap_topic_ = this->declare_parameter<std::string>("costmap_topic", "/elevation_costmap");
    cmd_vel_topic_ = this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    lookahead_topic_ = this->declare_parameter<std::string>("lookahead_topic", "/follower_lookahead");
    replan_goal_topic_ = this->declare_parameter<std::string>("replan_goal_topic", "/yastar_goal");
    event_topic_ = this->declare_parameter<std::string>("event_topic", "/follower_event");
    profile_topic_ = this->declare_parameter<std::string>("profile_topic", "/follower_profile");

    max_vx_ = this->declare_parameter<double>("max_vx", 0.45);
    min_vx_ = this->declare_parameter<double>("min_vx", 0.12);
    restricted_max_vx_ = this->declare_parameter<double>("restricted_max_vx", 0.22);
    max_vy_ = this->declare_parameter<double>("max_vy", 0.25);
    max_wz_ = this->declare_parameter<double>("max_wz", 1.0);
    min_align_wz_ = this->declare_parameter<double>("min_align_wz", 0.18);
    max_acc_x_ = this->declare_parameter<double>("max_acc_x", 0.8);
    max_acc_w_ = this->declare_parameter<double>("max_acc_w", 2.0);

    stanley_k_ = this->declare_parameter<double>("stanley_k", 1.6);
    stanley_softening_ = this->declare_parameter<double>("stanley_softening", 0.40);
    kp_yaw_ = this->declare_parameter<double>("kp_yaw", 1.8);
    lookahead_dist_ = this->declare_parameter<double>("lookahead_dist", 0.30);
    slowdown_dist_ = this->declare_parameter<double>("slowdown_dist", 0.60);

    rotate_in_place_angle_ = this->declare_parameter<double>("rotate_in_place_angle", 0.80);
    tracking_align_angle_ = this->declare_parameter<double>("tracking_align_angle", 1.15);
    rotate_in_place_exit_angle_ =
      this->declare_parameter<double>("rotate_in_place_exit_angle", 0.35);

    xy_goal_tolerance_ = this->declare_parameter<double>("xy_goal_tolerance", 0.12);
    yaw_goal_tolerance_ = this->declare_parameter<double>("yaw_goal_tolerance", 0.15);
    enable_goal_yaw_align_ = this->declare_parameter<bool>("enable_goal_yaw_align", false);
    ignore_guard_ = this->declare_parameter<bool>("ignore_guard", false);
    allow_replan_ = this->declare_parameter<bool>("allow_replan", true);

    // Save node defaults so missing profile keys cleanly revert to defaults.
    default_max_vx_ = max_vx_;
    default_restricted_max_vx_ = restricted_max_vx_;
    default_max_wz_ = max_wz_;
    default_lookahead_dist_ = lookahead_dist_;
    default_stanley_k_ = stanley_k_;
    default_xy_goal_tolerance_ = xy_goal_tolerance_;
    default_yaw_goal_tolerance_ = yaw_goal_tolerance_;
    default_enable_goal_yaw_align_ = enable_goal_yaw_align_;
    default_ignore_guard_ = ignore_guard_;
    default_allow_replan_ = allow_replan_;

    safety_check_dist_ = this->declare_parameter<double>("safety_check_dist", 0.40);
    path_safety_check_dist_ = this->declare_parameter<double>("path_safety_check_dist", 0.60);
    restricted_check_dist_ = this->declare_parameter<double>("restricted_check_dist", 0.35);

    replan_cooldown_ = this->declare_parameter<double>("replan_cooldown", 1.0);
    max_replan_attempts_ = this->declare_parameter<int>("max_replan_attempts", 5);
    holonomic_ = this->declare_parameter<bool>("holonomic", false);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic_, 10);
    lookahead_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(lookahead_topic_, 10);
    replan_goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(replan_goal_topic_, 10);
    event_pub_ = this->create_publisher<std_msgs::msg::String>(event_topic_, 10);

    // Volatile QoS prevents executing stale latched paths on startup.
    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      path_topic_, 10,
      std::bind(&PathFollowerNode::pathCallback, this, std::placeholders::_1));

    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_, 10,
      std::bind(&PathFollowerNode::costmapCallback, this, std::placeholders::_1));

    profile_sub_ = this->create_subscription<std_msgs::msg::String>(
      profile_topic_, rclcpp::QoS(10).reliable(),
      std::bind(&PathFollowerNode::profileCallback, this, std::placeholders::_1));

    const auto clock_type = this->get_clock()->get_clock_type();
    last_replan_time_ = rclcpp::Time(0, 0, clock_type);
    blocked_enter_time_ = rclcpp::Time(0, 0, clock_type);
    track_start_time_ = rclcpp::Time(0, 0, clock_type);
    last_tick_time_ = rclcpp::Time(0, 0, clock_type);

    const double safe_rate = std::max(1.0, control_rate_);
    timer_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration::from_seconds(1.0 / safe_rate),
      std::bind(&PathFollowerNode::controlLoop, this));

    RCLCPP_INFO(
      this->get_logger(),
      "PathFollowerNode started | rate=%.1f Hz | frames=%s->%s | path=%s | costmap=%s | "
      "cmd_vel=%s | max_vx=%.2f (restricted=%.2f) | max_wz=%.2f | stanley_k=%.2f | "
      "lookahead=%.2f | safety=%.2f | holonomic=%s | goal_yaw_align=%s",
      safe_rate, global_frame_.c_str(), base_frame_.c_str(), path_topic_.c_str(),
      costmap_topic_.c_str(), cmd_vel_topic_.c_str(), max_vx_, restricted_max_vx_, max_wz_,
      stanley_k_, lookahead_dist_, safety_check_dist_, holonomic_ ? "true" : "false",
      enable_goal_yaw_align_ ? "true" : "false");
  }

  ~PathFollowerNode() override
  {
    if (rclcpp::ok()) {
      stopRobot();
    }
  }

  void stopRobot()
  {
    curr_vx_ = 0.0;
    curr_vy_ = 0.0;
    curr_wz_ = 0.0;
    wz_filtered_ = 0.0;
    if (cmd_vel_pub_) {
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist{});
    }
  }

private:
  void publishEvent(const std::string & evt)
  {
    if (event_pub_) {
      std_msgs::msg::String msg;
      msg.data = evt;
      event_pub_->publish(msg);
    }
  }

  void publishCmdVel(double vx, double vy, double wz)
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = vx;
    cmd.linear.y = vy;
    cmd.angular.z = wz;
    cmd_vel_pub_->publish(cmd);
  }

  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    cte_max_abs_ = 0.0;
    cte_sum_sq_ = 0.0;
    cte_samples_ = 0;

    if (!msg || msg->poses.empty()) {
      path_.poses.clear();
      closest_idx_ = 0;
      has_goal_ = false;
      replan_attempts_ = 0;
      has_replanned_ = false;
      state_ = FollowerState::IDLE;
      stopRobot();
      RCLCPP_INFO(this->get_logger(), "Received empty path, stopping robot (IDLE).");
      return;
    }

    const auto & new_goal = msg->poses.back();
    const bool same_goal = has_goal_ &&
      std::hypot(
        new_goal.pose.position.x - goal_pose_.pose.position.x,
        new_goal.pose.position.y - goal_pose_.pose.position.y) <= 0.15;

    if (state_ != FollowerState::BLOCKED || !same_goal) {
      replan_attempts_ = 0;
      has_replanned_ = false;
      track_start_time_ = this->now();
    }

    path_ = *msg;
    goal_pose_ = new_goal;
    has_goal_ = true;
    closest_idx_ = 0;

    double path_len = 0.0;
    for (size_t i = 1; i < path_.poses.size(); ++i) {
      const auto & a = path_.poses[i - 1].pose.position;
      const auto & b = path_.poses[i].pose.position;
      path_len += std::hypot(b.x - a.x, b.y - a.y);
    }

    // Pre-check heading error using robot->lookahead (~0.25-0.35 m ahead from closest pose)
    // so grid-center snapping behind the robot cannot invert atan2 by 180 degrees.
    FollowerState initial_state = FollowerState::TRACKING;
    double init_robot_yaw = 0.0;
    double init_path_yaw = 0.0;
    double init_heading_err = 0.0;
    bool have_init_heading = false;
    size_t init_la_idx = 0;
    try {
      const auto tf_stamped =
        tf_buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
      const double rx = tf_stamped.transform.translation.x;
      const double ry = tf_stamped.transform.translation.y;
      init_robot_yaw = yawFromQuaternion(tf_stamped.transform.rotation);
      const double dist_to_goal =
        std::hypot(goal_pose_.pose.position.x - rx, goal_pose_.pose.position.y - ry);

      const size_t n = path_.poses.size();
      const double dist_to_start = std::hypot(
        path_.poses[0].pose.position.x - rx, path_.poses[0].pose.position.y - ry);
      // Near path start: restrict search to [0, 25] to avoid jumping to end on near-closed loops;
      // mid-path retry: search full path [0, n-1] to seamlessly resume from current pose.
      const size_t search_end = (dist_to_start <= 0.45)
        ? std::min(n - 1, static_cast<size_t>(25))
        : (n - 1);
      double best_d2 = std::numeric_limits<double>::max();
      size_t init_closest = 0;
      for (size_t i = 0; i <= search_end; ++i) {
        const double dx = path_.poses[i].pose.position.x - rx;
        const double dy = path_.poses[i].pose.position.y - ry;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
          best_d2 = d2;
          init_closest = i;
        }
      }
      closest_idx_ = init_closest;

      const double init_la_dist = std::clamp(lookahead_dist_, 0.25, 0.35);
      size_t la_idx = init_closest;
      double accum_dist = 0.0;
      while (la_idx + 1 < n && accum_dist < init_la_dist) {
        const auto & p0 = path_.poses[la_idx].pose.position;
        const auto & p1 = path_.poses[la_idx + 1].pose.position;
        accum_dist += std::hypot(p1.x - p0.x, p1.y - p0.y);
        ++la_idx;
      }
      init_la_idx = la_idx;

      const double lx = path_.poses[la_idx].pose.position.x;
      const double ly = path_.poses[la_idx].pose.position.y;
      if (std::hypot(lx - rx, ly - ry) >= 0.15) {
        init_path_yaw = std::atan2(ly - ry, lx - rx);
      } else {
        init_path_yaw = computePathYaw(la_idx);
      }
      init_heading_err = normalizeAngle(init_path_yaw - init_robot_yaw);
      have_init_heading = true;

      if (dist_to_goal >= xy_goal_tolerance_ &&
        std::abs(init_heading_err) > rotate_in_place_angle_)
      {
        initial_state = FollowerState::ALIGN_START;
      }
    } catch (const tf2::TransformException &) {
      initial_state = FollowerState::TRACKING;
    }

    state_ = initial_state;
    publishEvent("STARTED");

    RCLCPP_INFO(
      this->get_logger(),
      "Received new path: %zu poses | path_len=%.2fm | goal=(%.2f, %.2f) | init_state=%s | "
      "robot_yaw=%.2f path_yaw=%.2f heading_err=%.2f rad (valid=%d, c=%zu, la=%zu) | replans=%d",
      path_.poses.size(), path_len, goal_pose_.pose.position.x, goal_pose_.pose.position.y,
      state_ == FollowerState::ALIGN_START ? "ALIGN_START" : "TRACKING",
      init_robot_yaw, init_path_yaw, init_heading_err, have_init_heading ? 1 : 0,
      closest_idx_, init_la_idx, replan_attempts_);
  }

  void profileCallback(const std_msgs::msg::String::SharedPtr msg)
  {
    // Reset to node defaults first so omitted fields revert cleanly.
    max_vx_ = default_max_vx_;
    restricted_max_vx_ = default_restricted_max_vx_;
    max_wz_ = default_max_wz_;
    lookahead_dist_ = default_lookahead_dist_;
    stanley_k_ = default_stanley_k_;
    xy_goal_tolerance_ = default_xy_goal_tolerance_;
    yaw_goal_tolerance_ = default_yaw_goal_tolerance_;
    enable_goal_yaw_align_ = default_enable_goal_yaw_align_;
    ignore_guard_ = default_ignore_guard_;
    allow_replan_ = default_allow_replan_;

    if (msg && !msg->data.empty()) {
      std::istringstream iss(msg->data);
      std::string token;
      while (std::getline(iss, token, ';')) {
        const size_t eq = token.find('=');
        if (eq == std::string::npos) {
          continue;
        }
        std::string key = token.substr(0, eq);
        std::string val = token.substr(eq + 1);
        auto trim = [](std::string & s) {
            while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) {
              s.erase(s.begin());
            }
            while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) {
              s.pop_back();
            }
          };
        trim(key);
        trim(val);
        if (key.empty() || val.empty()) {
          continue;
        }
        try {
          if (key == "max_vx") {
            max_vx_ = std::max(0.05, std::stod(val));
          } else if (key == "restricted_vx") {
            restricted_max_vx_ = std::max(0.05, std::stod(val));
          } else if (key == "max_wz") {
            max_wz_ = std::max(0.20, std::stod(val));
          } else if (key == "lookahead_dist") {
            lookahead_dist_ = std::max(0.05, std::stod(val));
          } else if (key == "stanley_k") {
            stanley_k_ = std::max(0.0, std::stod(val));
          } else if (key == "xy_tol") {
            xy_goal_tolerance_ = std::max(0.01, std::stod(val));
          } else if (key == "yaw_tol") {
            yaw_goal_tolerance_ = std::max(0.01, std::stod(val));
          } else if (key == "goal_yaw_align") {
            enable_goal_yaw_align_ = (std::stoi(val) != 0);
          } else if (key == "ignore_guard") {
            ignore_guard_ = (std::stoi(val) != 0);
          } else if (key == "allow_replan") {
            allow_replan_ = (std::stoi(val) != 0);
          }
        } catch (const std::exception & ex) {
          RCLCPP_WARN(
            this->get_logger(), "Failed to parse profile entry %s=%s: %s",
            key.c_str(), val.c_str(), ex.what());
        }
      }
    }

    RCLCPP_INFO(
      this->get_logger(),
      "Applied profile | max_vx=%.2f restricted_vx=%.2f max_wz=%.2f lookahead=%.2f "
      "stanley_k=%.2f xy_tol=%.2f yaw_tol=%.2f goal_yaw_align=%d ignore_guard=%d allow_replan=%d",
      max_vx_, restricted_max_vx_, max_wz_, lookahead_dist_, stanley_k_,
      xy_goal_tolerance_, yaw_goal_tolerance_,
      enable_goal_yaw_align_ ? 1 : 0, ignore_guard_ ? 1 : 0, allow_replan_ ? 1 : 0);
  }

  void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    costmap_ = msg;
  }

  bool queryCostmapOcc(double wx, double wy, int8_t & occ) const
  {
    if (!costmap_ || costmap_->info.resolution <= 0.0f) {
      return false;
    }
    const auto & info = costmap_->info;
    const int gx = static_cast<int>(
      std::floor((wx - info.origin.position.x) / static_cast<double>(info.resolution)));
    const int gy = static_cast<int>(
      std::floor((wy - info.origin.position.y) / static_cast<double>(info.resolution)));
    if (gx < 0 || gx >= static_cast<int>(info.width) ||
      gy < 0 || gy >= static_cast<int>(info.height))
    {
      return false;
    }
    const size_t idx = static_cast<size_t>(gy) * static_cast<size_t>(info.width) +
      static_cast<size_t>(gx);
    if (idx >= costmap_->data.size()) {
      return false;
    }
    occ = costmap_->data[idx];
    return true;
  }

  bool checkSafetyBlocked(
    double robot_x, double robot_y, double robot_yaw,
    bool check_heading_ray, double eff_ray_dist, double eff_path_check_dist) const
  {
    if (!costmap_) {
      return false;
    }

    int8_t occ = 0;
    // Always check robot center cell.
    if (queryCostmapOcc(robot_x, robot_y, occ) && occ >= 99) {
      return true;
    }

    // Check straight ahead along current heading up to truncated eff_ray_dist.
    if (check_heading_ray && eff_ray_dist > 0.0) {
      constexpr double kStep = 0.05;
      for (double d = kStep; d <= eff_ray_dist + 1e-6; d += kStep) {
        const double px = robot_x + d * std::cos(robot_yaw);
        const double py = robot_y + d * std::sin(robot_yaw);
        if (queryCostmapOcc(px, py, occ) && occ >= 99) {
          return true;
        }
      }
    }

    // Check upcoming path segment within truncated eff_path_check_dist.
    double accum = 0.0;
    for (size_t i = closest_idx_; i < path_.poses.size(); ++i) {
      if (i > closest_idx_) {
        const auto & prev = path_.poses[i - 1].pose.position;
        const auto & curr = path_.poses[i].pose.position;
        accum += std::hypot(curr.x - prev.x, curr.y - prev.y);
      }
      const auto & pt = path_.poses[i].pose.position;
      if (queryCostmapOcc(pt.x, pt.y, occ) && occ >= 99) {
        return true;
      }
      if (accum >= eff_path_check_dist) {
        break;
      }
    }

    return false;
  }

  int8_t queryMaxUpcomingCost(double robot_x, double robot_y) const
  {
    if (!costmap_) {
      return 0;
    }
    int8_t max_occ = 0;
    int8_t occ = 0;
    if (queryCostmapOcc(robot_x, robot_y, occ) && occ > max_occ) {
      max_occ = occ;
    }

    double accum = 0.0;
    for (size_t i = closest_idx_; i < path_.poses.size(); ++i) {
      if (i > closest_idx_) {
        const auto & prev = path_.poses[i - 1].pose.position;
        const auto & curr = path_.poses[i].pose.position;
        accum += std::hypot(curr.x - prev.x, curr.y - prev.y);
      }
      const auto & pt = path_.poses[i].pose.position;
      if (queryCostmapOcc(pt.x, pt.y, occ) && occ > max_occ) {
        max_occ = occ;
      }
      if (accum >= restricted_check_dist_) {
        break;
      }
    }
    return max_occ;
  }

  double computePathYaw(size_t idx) const
  {
    const size_t n = path_.poses.size();
    if (n < 2) {
      return yawFromQuaternion(path_.poses[idx].pose.orientation);
    }

    // Prefer a forward/backward chord >= 0.08 m so sub-grid endpoint jitter cannot flip tangent 180 deg.
    constexpr double kMinYawChord = 0.08;
    for (const double min_chord : {kMinYawChord, 1e-4}) {
      for (size_t j = idx + 1; j < n; ++j) {
        const double dx = path_.poses[j].pose.position.x - path_.poses[idx].pose.position.x;
        const double dy = path_.poses[j].pose.position.y - path_.poses[idx].pose.position.y;
        if (std::hypot(dx, dy) >= min_chord) {
          return std::atan2(dy, dx);
        }
      }
      for (size_t j = idx; j > 0; --j) {
        const double dx = path_.poses[idx].pose.position.x - path_.poses[j - 1].pose.position.x;
        const double dy = path_.poses[idx].pose.position.y - path_.poses[j - 1].pose.position.y;
        if (std::hypot(dx, dy) >= min_chord) {
          return std::atan2(dy, dx);
        }
      }
    }
    return yawFromQuaternion(path_.poses[idx].pose.orientation);
  }

  void finishGoal(double dist_err, double yaw_err)
  {
    const double elapsed_s = (track_start_time_.nanoseconds() > 0)
      ? (this->now() - track_start_time_).seconds()
      : 0.0;
    const double max_cte = cte_max_abs_;
    const double rms_cte = (cte_samples_ > 0)
      ? std::sqrt(cte_sum_sq_ / static_cast<double>(cte_samples_))
      : 0.0;
    const size_t cte_n = cte_samples_;
    cte_max_abs_ = 0.0;
    cte_sum_sq_ = 0.0;
    cte_samples_ = 0;

    stopRobot();
    path_.poses.clear();
    closest_idx_ = 0;
    has_goal_ = false;
    replan_attempts_ = 0;
    has_replanned_ = false;
    state_ = FollowerState::IDLE;
    publishEvent("REACHED");

    RCLCPP_INFO(
      this->get_logger(),
      "Goal reached in %.2f s | pos_err=%.3f m | yaw_err=%.3f rad | "
      "max_cte=%.3f m | rms_cte=%.3f m (n=%zu)",
      elapsed_s, dist_err, yaw_err, max_cte, rms_cte, cte_n);
  }

  void controlLoop()
  {
    const rclcpp::Time now = this->now();
    const double nominal_dt = 1.0 / std::max(1.0, control_rate_);
    double dt = nominal_dt;
    if (has_last_tick_ && last_tick_time_.nanoseconds() > 0 && now >= last_tick_time_) {
      dt = std::clamp((now - last_tick_time_).seconds(), 1e-3, 0.2);
    }
    last_tick_time_ = now;
    has_last_tick_ = true;

    if (state_ == FollowerState::IDLE || path_.poses.empty()) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_stamped;
    try {
      tf_stamped = tf_buffer_->lookupTransform(global_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      stopRobot();
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "TF lookup %s -> %s failed, stopping robot: %s",
        global_frame_.c_str(), base_frame_.c_str(), ex.what());
      return;
    }

    const double robot_x = tf_stamped.transform.translation.x;
    const double robot_y = tf_stamped.transform.translation.y;
    const double robot_yaw = yawFromQuaternion(tf_stamped.transform.rotation);

    const double goal_x = goal_pose_.pose.position.x;
    const double goal_y = goal_pose_.pose.position.y;
    const double goal_yaw = yawFromQuaternion(goal_pose_.pose.orientation);
    const double dist_to_goal = std::hypot(goal_x - robot_x, goal_y - robot_y);
    const double goal_yaw_err = normalizeAngle(goal_yaw - robot_yaw);

    // 1. Handle final goal yaw alignment when enabled (no forward ray guard in ALIGN_GOAL).
    if (state_ == FollowerState::ALIGN_GOAL) {
      if (std::abs(goal_yaw_err) <= yaw_goal_tolerance_) {
        finishGoal(dist_to_goal, goal_yaw_err);
        return;
      }
      double target_wz = std::clamp(kp_yaw_ * goal_yaw_err, -max_wz_, max_wz_);
      if (std::abs(target_wz) < min_align_wz_) {
        target_wz = std::copysign(std::min(min_align_wz_, max_wz_), goal_yaw_err);
      }
      curr_vx_ = applyAccelLimit(curr_vx_, 0.0, max_acc_x_ * dt);
      curr_vy_ = applyAccelLimit(curr_vy_, 0.0, max_acc_x_ * dt);
      curr_wz_ = applyAccelLimit(curr_wz_, target_wz, max_acc_w_ * dt);
      publishCmdVel(curr_vx_, curr_vy_, curr_wz_);
      return;
    }

    // 2. Goal position arrival check.
    if (state_ != FollowerState::BLOCKED && dist_to_goal < xy_goal_tolerance_) {
      if (!enable_goal_yaw_align_) {
        finishGoal(dist_to_goal, goal_yaw_err);
        return;
      }
      state_ = FollowerState::ALIGN_GOAL;
      RCLCPP_INFO(
        this->get_logger(),
        "Entered ALIGN_GOAL | pos_err=%.3f m | yaw_err=%.3f rad",
        dist_to_goal, goal_yaw_err);
      double target_wz = std::clamp(kp_yaw_ * goal_yaw_err, -max_wz_, max_wz_);
      if (std::abs(target_wz) < min_align_wz_) {
        target_wz = std::copysign(std::min(min_align_wz_, max_wz_), goal_yaw_err);
      }
      curr_vx_ = applyAccelLimit(curr_vx_, 0.0, max_acc_x_ * dt);
      curr_vy_ = applyAccelLimit(curr_vy_, 0.0, max_acc_x_ * dt);
      curr_wz_ = applyAccelLimit(curr_wz_, target_wz, max_acc_w_ * dt);
      publishCmdVel(curr_vx_, curr_vy_, curr_wz_);
      return;
    }

    // 3. Monotonic closest-point search within [closest_idx_, min(N-1, closest_idx_ + 25)].
    const size_t n = path_.poses.size();
    const size_t search_end = std::min(n - 1, closest_idx_ + 25);
    double best_d2 = std::numeric_limits<double>::max();
    size_t best_idx = closest_idx_;
    for (size_t i = closest_idx_; i <= search_end; ++i) {
      const double dx = path_.poses[i].pose.position.x - robot_x;
      const double dy = path_.poses[i].pose.position.y - robot_y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_idx = i;
      }
    }
    closest_idx_ = best_idx;

    // 4. Lookahead point accumulation, remaining arc length, and nearest-point Stanley error.
    size_t half_la_idx = closest_idx_;
    size_t la_idx = closest_idx_;
    double accum_dist = 0.0;
    bool half_found = false;
    const double half_la_dist = 0.5 * lookahead_dist_;
    while (la_idx + 1 < n && accum_dist < lookahead_dist_) {
      const auto & p0 = path_.poses[la_idx].pose.position;
      const auto & p1 = path_.poses[la_idx + 1].pose.position;
      accum_dist += std::hypot(p1.x - p0.x, p1.y - p0.y);
      ++la_idx;
      if (!half_found && accum_dist >= half_la_dist) {
        half_la_idx = la_idx;
        half_found = true;
      }
    }
    if (!half_found) {
      half_la_idx = la_idx;
    }

    double rem_path_len = 0.0;
    for (size_t i = closest_idx_ + 1; i < n; ++i) {
      const auto & p0 = path_.poses[i - 1].pose.position;
      const auto & p1 = path_.poses[i].pose.position;
      rem_path_len += std::hypot(p1.x - p0.x, p1.y - p0.y);
    }

    const double lx = path_.poses[la_idx].pose.position.x;
    const double ly = path_.poses[la_idx].pose.position.y;

    geometry_msgs::msg::PointStamped la_msg;
    la_msg.header.stamp = this->now();
    la_msg.header.frame_id = global_frame_;
    la_msg.point.x = lx;
    la_msg.point.y = ly;
    la_msg.point.z = 0.0;
    lookahead_pub_->publish(la_msg);

    // Standard Stanley lateral error anchored at closest_idx_ (avoids S-curve inflection pull-back).
    const double near_x = path_.poses[closest_idx_].pose.position.x;
    const double near_y = path_.poses[closest_idx_].pose.position.y;
    const double theta_near = computePathYaw(closest_idx_);
    const double e_y =
      -std::sin(theta_near) * (near_x - robot_x) + std::cos(theta_near) * (near_y - robot_y);

    // Smooth reference heading: circular mean of tangents at 0.5*lookahead_dist and lookahead_dist.
    const double theta_half = computePathYaw(half_la_idx);
    const double theta_la = computePathYaw(la_idx);
    const double theta_ref = normalizeAngle(theta_half + 0.5 * normalizeAngle(theta_la - theta_half));
    const double heading_err = normalizeAngle(theta_ref - robot_yaw);

    // 5. Hysteresis in-place rotation for large heading errors (higher threshold mid-track to avoid S-curve stalls).
    if (state_ == FollowerState::ALIGN_START) {
      if (std::abs(heading_err) < rotate_in_place_exit_angle_) {
        state_ = FollowerState::TRACKING;
      }
    } else if (state_ == FollowerState::TRACKING) {
      if (std::abs(heading_err) > tracking_align_angle_) {
        state_ = FollowerState::ALIGN_START;
      }
    }

    // 6. Safety guardrail with dynamic ray & path truncation so rays never penetrate past the goal.
    const bool check_heading_ray =
      (state_ != FollowerState::ALIGN_START) &&
      (std::abs(heading_err) <= rotate_in_place_exit_angle_);
    const double eff_ray_dist =
      std::min(safety_check_dist_, std::max(0.12, dist_to_goal - 0.04));
    const double eff_path_check_dist = std::min(path_safety_check_dist_, rem_path_len);
    if (!ignore_guard_ &&
      checkSafetyBlocked(
        robot_x, robot_y, robot_yaw, check_heading_ray, eff_ray_dist, eff_path_check_dist))
    {
      stopRobot();  // Bypass accel limit for immediate stop.
      const bool newly_blocked = (state_ != FollowerState::BLOCKED);
      if (newly_blocked) {
        blocked_enter_time_ = now;
        RCLCPP_WARN(
          this->get_logger(),
          "Obstacle detected (occ >= 99)! Emergency stop -> BLOCKED "
          "(allow_replan=%d, heading_ray=%d, eff_ray=%.2fm, eff_path=%.2fm)",
          allow_replan_ ? 1 : 0, check_heading_ray ? 1 : 0, eff_ray_dist, eff_path_check_dist);
        state_ = FollowerState::BLOCKED;
      }

      if (!allow_replan_) {
        if (newly_blocked) {
          publishEvent("BLOCKED");
        }
        const double blocked_dur = (blocked_enter_time_.nanoseconds() > 0)
          ? (now - blocked_enter_time_).seconds()
          : 0.0;
        if (blocked_dur >= replan_cooldown_) {
          RCLCPP_ERROR(
            this->get_logger(),
            "Blocked for %.2f s with allow_replan=0. Aborting to IDLE.", blocked_dur);
          path_.poses.clear();
          closest_idx_ = 0;
          has_goal_ = false;
          replan_attempts_ = 0;
          has_replanned_ = false;
          state_ = FollowerState::IDLE;
          publishEvent("FAILED");
        }
        return;
      }

      const double since_replan = has_replanned_
        ? (now - last_replan_time_).seconds()
        : std::numeric_limits<double>::infinity();

      if (since_replan >= replan_cooldown_) {
        if (replan_attempts_ >= max_replan_attempts_) {
          RCLCPP_ERROR(
            this->get_logger(),
            "Exceeded max_replan_attempts (%d) while BLOCKED. Aborting to IDLE.",
            max_replan_attempts_);
          path_.poses.clear();
          closest_idx_ = 0;
          has_goal_ = false;
          replan_attempts_ = 0;
          has_replanned_ = false;
          state_ = FollowerState::IDLE;
          publishEvent("FAILED");
          return;
        }

        ++replan_attempts_;
        last_replan_time_ = now;
        has_replanned_ = true;

        geometry_msgs::msg::PoseStamped replan_goal = goal_pose_;
        replan_goal.header.stamp = now;
        if (replan_goal.header.frame_id.empty()) {
          replan_goal.header.frame_id = global_frame_;
        }
        replan_goal_pub_->publish(replan_goal);
        publishEvent("BLOCKED");
        RCLCPP_WARN(
          this->get_logger(),
          "Requesting replan (%d/%d) to (%.2f, %.2f) on %s",
          replan_attempts_, max_replan_attempts_,
          replan_goal.pose.position.x, replan_goal.pose.position.y,
          replan_goal_topic_.c_str());
      }
      return;
    }

    if (state_ == FollowerState::BLOCKED) {
      if (std::abs(heading_err) > rotate_in_place_angle_) {
        RCLCPP_INFO(this->get_logger(), "Path cleared, entering ALIGN_START.");
        state_ = FollowerState::ALIGN_START;
      } else {
        RCLCPP_INFO(this->get_logger(), "Path cleared, resuming TRACKING.");
        state_ = FollowerState::TRACKING;
      }
    }

    double target_vx = 0.0;
    double target_vy = 0.0;
    double target_wz = 0.0;

    if (state_ == FollowerState::ALIGN_START) {
      target_vx = 0.0;
      target_vy = 0.0;
      target_wz = std::clamp(kp_yaw_ * heading_err, -max_wz_, max_wz_);
      wz_filtered_ = target_wz;
    } else {
      // Accumulate cross-track error (CTE) telemetry during TRACKING.
      const double abs_ey = std::abs(e_y);
      if (abs_ey > cte_max_abs_) {
        cte_max_abs_ = abs_ey;
      }
      cte_sum_sq_ += e_y * e_y;
      ++cte_samples_;

      // 7. Speed planning (restricted-layer cap, heading/bend scaling, goal deceleration).
      double speed_cap = max_vx_;
      const int8_t max_occ = queryMaxUpcomingCost(robot_x, robot_y);
      if (max_occ >= 50 && max_occ <= 98) {
        speed_cap = std::min(speed_cap, restricted_max_vx_);
      }

      // Scale down for heading error and upcoming path bend (~0.40 m ahead of lookahead).
      size_t bend_idx = la_idx;
      double bend_accum = 0.0;
      while (bend_idx + 1 < n && bend_accum < 0.40) {
        const auto & p0 = path_.poses[bend_idx].pose.position;
        const auto & p1 = path_.poses[bend_idx + 1].pose.position;
        bend_accum += std::hypot(p1.x - p0.x, p1.y - p0.y);
        ++bend_idx;
      }
      const double upcoming_bend = std::abs(normalizeAngle(computePathYaw(bend_idx) - theta_ref));
      const double heading_scale = std::clamp(
        1.0 - 0.6 * (std::abs(heading_err) / std::max(1e-3, tracking_align_angle_)), 0.35, 1.0);
      const double bend_scale = std::clamp(1.0 - 0.5 * (upcoming_bend / (0.5 * kPi)), 0.45, 1.0);
      target_vx = speed_cap * std::min(heading_scale, bend_scale);

      double rem_dist = dist_to_goal;
      if (slowdown_dist_ > 1e-3 && rem_dist < slowdown_dist_) {
        const double ratio = std::clamp(rem_dist / slowdown_dist_, 0.0, 1.0);
        const double decel_vx = min_vx_ + ratio * std::max(0.0, speed_cap - min_vx_);
        target_vx = std::min(target_vx, decel_vx);
      }
      target_vx = std::clamp(target_vx, min_vx_, speed_cap);

      // Local path curvature feedforward over ~ +/-0.20 m arc around closest_idx_.
      size_t bwd_idx = closest_idx_;
      double ds_bwd = 0.0;
      while (bwd_idx > 0 && ds_bwd < 0.20) {
        const auto & p0 = path_.poses[bwd_idx - 1].pose.position;
        const auto & p1 = path_.poses[bwd_idx].pose.position;
        ds_bwd += std::hypot(p1.x - p0.x, p1.y - p0.y);
        --bwd_idx;
      }
      size_t fwd_idx = closest_idx_;
      double ds_fwd = 0.0;
      while (fwd_idx + 1 < n && ds_fwd < 0.20) {
        const auto & p0 = path_.poses[fwd_idx].pose.position;
        const auto & p1 = path_.poses[fwd_idx + 1].pose.position;
        ds_fwd += std::hypot(p1.x - p0.x, p1.y - p0.y);
        ++fwd_idx;
      }
      const double ds_curv = ds_bwd + ds_fwd;
      double kappa = 0.0;
      if (ds_curv >= 0.08) {
        const double dtheta = normalizeAngle(computePathYaw(fwd_idx) - computePathYaw(bwd_idx));
        kappa = std::clamp(dtheta / ds_curv, -3.5, 3.5);
      }
      const double omega_ff = target_vx * kappa;

      // Nearest-point Stanley feedback with low-speed softening (>= 0.40 m/s) + curvature feedforward + 1st-order LPF.
      const double v_soft = std::max(stanley_softening_, 0.40);
      const double denom = std::max(std::abs(curr_vx_), v_soft);
      const double steering = normalizeAngle(
        heading_err + std::atan2(stanley_k_ * e_y, denom));
      const double raw_wz = std::clamp(omega_ff + kp_yaw_ * steering, -max_wz_, max_wz_);
      constexpr double kWzAlpha = 0.55;
      wz_filtered_ = kWzAlpha * raw_wz + (1.0 - kWzAlpha) * wz_filtered_;
      target_wz = std::clamp(wz_filtered_, -max_wz_, max_wz_);

      if (holonomic_) {
        const double ey_body =
          -std::sin(robot_yaw) * (near_x - robot_x) + std::cos(robot_yaw) * (near_y - robot_y);
        target_vy = std::clamp(stanley_k_ * ey_body, -max_vy_, max_vy_);
      } else {
        target_vy = 0.0;
      }
    }

    // 8. Per-cycle acceleration limiting (scale angular accel limit with high max_wz to avoid phase lag).
    const double eff_max_acc_w = std::max(max_acc_w_, 2.5 * max_wz_);
    curr_vx_ = applyAccelLimit(curr_vx_, target_vx, max_acc_x_ * dt);
    curr_vy_ = applyAccelLimit(curr_vy_, target_vy, max_acc_x_ * dt);
    curr_wz_ = applyAccelLimit(curr_wz_, target_wz, eff_max_acc_w * dt);

    publishCmdVel(curr_vx_, curr_vy_, curr_wz_);
  }

  // Parameters
  double control_rate_{20.0};
  std::string global_frame_;
  std::string base_frame_;
  std::string path_topic_;
  std::string costmap_topic_;
  std::string cmd_vel_topic_;
  std::string lookahead_topic_;
  std::string replan_goal_topic_;
  std::string event_topic_;
  std::string profile_topic_;

  double max_vx_{0.45};
  double min_vx_{0.12};
  double restricted_max_vx_{0.22};
  double max_vy_{0.25};
  double max_wz_{1.0};
  double min_align_wz_{0.18};
  double max_acc_x_{0.8};
  double max_acc_w_{2.0};

  double stanley_k_{1.6};
  double stanley_softening_{0.40};
  double kp_yaw_{1.8};
  double lookahead_dist_{0.30};
  double slowdown_dist_{0.60};

  double rotate_in_place_angle_{0.80};
  double tracking_align_angle_{1.15};
  double rotate_in_place_exit_angle_{0.35};

  double xy_goal_tolerance_{0.12};
  double yaw_goal_tolerance_{0.15};
  bool enable_goal_yaw_align_{false};
  bool ignore_guard_{false};
  bool allow_replan_{true};

  // Saved defaults for dynamic profile reset
  double default_max_vx_{0.45};
  double default_restricted_max_vx_{0.22};
  double default_max_wz_{1.0};
  double default_lookahead_dist_{0.30};
  double default_stanley_k_{1.6};
  double default_xy_goal_tolerance_{0.12};
  double default_yaw_goal_tolerance_{0.15};
  bool default_enable_goal_yaw_align_{false};
  bool default_ignore_guard_{false};
  bool default_allow_replan_{true};

  double safety_check_dist_{0.40};
  double path_safety_check_dist_{0.60};
  double restricted_check_dist_{0.35};

  double replan_cooldown_{1.0};
  int max_replan_attempts_{5};
  bool holonomic_{false};

  // State
  FollowerState state_{FollowerState::IDLE};
  nav_msgs::msg::Path path_;
  nav_msgs::msg::OccupancyGrid::SharedPtr costmap_;
  geometry_msgs::msg::PoseStamped goal_pose_;
  bool has_goal_{false};
  size_t closest_idx_{0};

  double curr_vx_{0.0};
  double curr_vy_{0.0};
  double curr_wz_{0.0};
  double wz_filtered_{0.0};

  double cte_max_abs_{0.0};
  double cte_sum_sq_{0.0};
  size_t cte_samples_{0};

  int replan_attempts_{0};
  bool has_replanned_{false};
  bool has_last_tick_{false};
  rclcpp::Time last_replan_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time blocked_enter_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time track_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_tick_time_{0, 0, RCL_ROS_TIME};

  // ROS interfaces
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr profile_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr lookahead_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr replan_goal_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr event_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robocon_planner

int main(int argc, char ** argv)
{
  rclcpp::InitOptions init_options;
  init_options.shutdown_on_signal = false;
  rclcpp::init(argc, argv, init_options);

  std::signal(SIGINT, robocon_planner::signalHandler);
  std::signal(SIGTERM, robocon_planner::signalHandler);

  auto node = std::make_shared<robocon_planner::PathFollowerNode>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  while (rclcpp::ok() && !robocon_planner::g_stop_requested.load()) {
    executor.spin_some(std::chrono::milliseconds(10));
  }

  node->stopRobot();
  executor.remove_node(node);
  rclcpp::shutdown();
  return 0;
}
