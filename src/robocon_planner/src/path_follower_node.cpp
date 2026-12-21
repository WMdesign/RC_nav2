#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <limits>
#include <memory>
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

    max_vx_ = this->declare_parameter<double>("max_vx", 0.45);
    min_vx_ = this->declare_parameter<double>("min_vx", 0.12);
    restricted_max_vx_ = this->declare_parameter<double>("restricted_max_vx", 0.22);
    max_vy_ = this->declare_parameter<double>("max_vy", 0.25);
    max_wz_ = this->declare_parameter<double>("max_wz", 1.0);
    max_acc_x_ = this->declare_parameter<double>("max_acc_x", 0.8);
    max_acc_w_ = this->declare_parameter<double>("max_acc_w", 2.0);

    stanley_k_ = this->declare_parameter<double>("stanley_k", 1.6);
    stanley_softening_ = this->declare_parameter<double>("stanley_softening", 0.20);
    kp_yaw_ = this->declare_parameter<double>("kp_yaw", 1.8);
    lookahead_dist_ = this->declare_parameter<double>("lookahead_dist", 0.30);
    slowdown_dist_ = this->declare_parameter<double>("slowdown_dist", 0.60);

    rotate_in_place_angle_ = this->declare_parameter<double>("rotate_in_place_angle", 0.80);
    rotate_in_place_exit_angle_ =
      this->declare_parameter<double>("rotate_in_place_exit_angle", 0.35);

    xy_goal_tolerance_ = this->declare_parameter<double>("xy_goal_tolerance", 0.12);
    yaw_goal_tolerance_ = this->declare_parameter<double>("yaw_goal_tolerance", 0.15);
    enable_goal_yaw_align_ = this->declare_parameter<bool>("enable_goal_yaw_align", false);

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

    const auto clock_type = this->get_clock()->get_clock_type();
    last_replan_time_ = rclcpp::Time(0, 0, clock_type);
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
    state_ = FollowerState::TRACKING;
    publishEvent("STARTED");

    RCLCPP_INFO(
      this->get_logger(),
      "Received new path: %zu poses | goal=(%.2f, %.2f) | replan_attempts=%d",
      path_.poses.size(), goal_pose_.pose.position.x, goal_pose_.pose.position.y,
      replan_attempts_);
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
    double robot_x, double robot_y, double robot_yaw, bool check_heading_ray) const
  {
    if (!costmap_) {
      return false;
    }

    int8_t occ = 0;
    // Always check robot center cell.
    if (queryCostmapOcc(robot_x, robot_y, occ) && occ >= 99) {
      return true;
    }

    // Check straight ahead along current heading when moving forward.
    if (check_heading_ray) {
      constexpr double kStep = 0.05;
      for (double d = kStep; d <= safety_check_dist_ + 1e-6; d += kStep) {
        const double px = robot_x + d * std::cos(robot_yaw);
        const double py = robot_y + d * std::sin(robot_yaw);
        if (queryCostmapOcc(px, py, occ) && occ >= 99) {
          return true;
        }
      }
    }

    // Check upcoming path segment within path_safety_check_dist_.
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
      if (accum >= path_safety_check_dist_) {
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

    // Prefer forward segment with non-trivial length; fall back to backward segment.
    for (size_t j = idx + 1; j < n; ++j) {
      const double dx = path_.poses[j].pose.position.x - path_.poses[idx].pose.position.x;
      const double dy = path_.poses[j].pose.position.y - path_.poses[idx].pose.position.y;
      if (std::hypot(dx, dy) > 1e-4) {
        return std::atan2(dy, dx);
      }
    }
    for (size_t j = idx; j > 0; --j) {
      const double dx = path_.poses[idx].pose.position.x - path_.poses[j - 1].pose.position.x;
      const double dy = path_.poses[idx].pose.position.y - path_.poses[j - 1].pose.position.y;
      if (std::hypot(dx, dy) > 1e-4) {
        return std::atan2(dy, dx);
      }
    }
    return yawFromQuaternion(path_.poses[idx].pose.orientation);
  }

  void finishGoal(double dist_err, double yaw_err)
  {
    const double elapsed_s = (track_start_time_.nanoseconds() > 0)
      ? (this->now() - track_start_time_).seconds()
      : 0.0;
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
      "Goal reached in %.2f s | pos_err=%.3f m | yaw_err=%.3f rad",
      elapsed_s, dist_err, yaw_err);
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

    // 1. Handle final goal yaw alignment when enabled.
    if (state_ == FollowerState::ALIGN_GOAL) {
      if (std::abs(goal_yaw_err) <= yaw_goal_tolerance_) {
        finishGoal(dist_to_goal, goal_yaw_err);
        return;
      }
      const double target_wz = std::clamp(kp_yaw_ * goal_yaw_err, -max_wz_, max_wz_);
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
      const double target_wz = std::clamp(kp_yaw_ * goal_yaw_err, -max_wz_, max_wz_);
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

    // 4. Forward safety guardrail (instant E-stop ignoring accel limits on occ >= 99).
    const bool check_heading_ray = (state_ != FollowerState::ALIGN_START);
    if (checkSafetyBlocked(robot_x, robot_y, robot_yaw, check_heading_ray)) {
      stopRobot();  // Bypass accel limit for immediate stop.
      if (state_ != FollowerState::BLOCKED) {
        RCLCPP_WARN(
          this->get_logger(),
          "Obstacle detected (occ >= 99)! Emergency stop -> BLOCKED");
        state_ = FollowerState::BLOCKED;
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
      RCLCPP_INFO(this->get_logger(), "Path cleared, resuming TRACKING.");
      state_ = FollowerState::TRACKING;
    }

    // 5. Lookahead point accumulation and tangent/lateral-error calculation.
    size_t la_idx = closest_idx_;
    double accum_dist = 0.0;
    while (la_idx + 1 < n && accum_dist < lookahead_dist_) {
      const auto & p0 = path_.poses[la_idx].pose.position;
      const auto & p1 = path_.poses[la_idx + 1].pose.position;
      accum_dist += std::hypot(p1.x - p0.x, p1.y - p0.y);
      ++la_idx;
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

    const double path_yaw = computePathYaw(la_idx);
    const double heading_err = normalizeAngle(path_yaw - robot_yaw);

    // Right-handed left-normal projection:
    // Positive e_y means the lookahead path point is to the LEFT of the robot,
    // which yields positive Stanley steering and positive wz (CCW turn left onto path).
    const double e_y = -std::sin(path_yaw) * (lx - robot_x) + std::cos(path_yaw) * (ly - robot_y);

    // 6. Hysteresis in-place rotation for large heading errors.
    if (state_ == FollowerState::ALIGN_START) {
      if (std::abs(heading_err) < rotate_in_place_exit_angle_) {
        state_ = FollowerState::TRACKING;
      }
    } else if (std::abs(heading_err) > rotate_in_place_angle_) {
      state_ = FollowerState::ALIGN_START;
    }

    double target_vx = 0.0;
    double target_vy = 0.0;
    double target_wz = 0.0;

    if (state_ == FollowerState::ALIGN_START) {
      target_vx = 0.0;
      target_vy = 0.0;
      target_wz = std::clamp(kp_yaw_ * heading_err, -max_wz_, max_wz_);
    } else {
      // 7. Stanley steering control + restricted-layer slowdown + curvature/goal scaling.
      const double denom = std::max(std::abs(curr_vx_), stanley_softening_);
      const double steering = normalizeAngle(
        heading_err + std::atan2(stanley_k_ * e_y, denom));
      target_wz = std::clamp(kp_yaw_ * steering, -max_wz_, max_wz_);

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
      const double upcoming_bend = std::abs(normalizeAngle(computePathYaw(bend_idx) - path_yaw));
      const double heading_scale = std::clamp(
        1.0 - 0.6 * (std::abs(heading_err) / std::max(1e-3, rotate_in_place_angle_)), 0.35, 1.0);
      const double bend_scale = std::clamp(1.0 - 0.5 * (upcoming_bend / (0.5 * kPi)), 0.45, 1.0);
      target_vx = speed_cap * std::min(heading_scale, bend_scale);

      // Compute remaining arc length (or Euclidean dist) for smooth goal deceleration.
      double rem_dist = dist_to_goal;
      if (slowdown_dist_ > 1e-3 && rem_dist < slowdown_dist_) {
        const double ratio = std::clamp(rem_dist / slowdown_dist_, 0.0, 1.0);
        const double decel_vx = min_vx_ + ratio * std::max(0.0, speed_cap - min_vx_);
        target_vx = std::min(target_vx, decel_vx);
      }
      target_vx = std::clamp(target_vx, min_vx_, speed_cap);

      if (holonomic_) {
        const double ey_body =
          -std::sin(robot_yaw) * (lx - robot_x) + std::cos(robot_yaw) * (ly - robot_y);
        target_vy = std::clamp(stanley_k_ * ey_body, -max_vy_, max_vy_);
      } else {
        target_vy = 0.0;
      }
    }

    // 8. Per-cycle acceleration limiting.
    curr_vx_ = applyAccelLimit(curr_vx_, target_vx, max_acc_x_ * dt);
    curr_vy_ = applyAccelLimit(curr_vy_, target_vy, max_acc_x_ * dt);
    curr_wz_ = applyAccelLimit(curr_wz_, target_wz, max_acc_w_ * dt);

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

  double max_vx_{0.45};
  double min_vx_{0.12};
  double restricted_max_vx_{0.22};
  double max_vy_{0.25};
  double max_wz_{1.0};
  double max_acc_x_{0.8};
  double max_acc_w_{2.0};

  double stanley_k_{1.6};
  double stanley_softening_{0.20};
  double kp_yaw_{1.8};
  double lookahead_dist_{0.30};
  double slowdown_dist_{0.60};

  double rotate_in_place_angle_{0.80};
  double rotate_in_place_exit_angle_{0.35};

  double xy_goal_tolerance_{0.12};
  double yaw_goal_tolerance_{0.15};
  bool enable_goal_yaw_align_{false};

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

  int replan_attempts_{0};
  bool has_replanned_{false};
  bool has_last_tick_{false};
  rclcpp::Time last_replan_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time track_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_tick_time_{0, 0, RCL_ROS_TIME};

  // ROS interfaces
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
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
