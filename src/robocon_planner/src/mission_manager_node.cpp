#include <chrono>
#include <cmath>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace robocon_planner
{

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

struct Waypoint
{
  std::string name;
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  std::string action_mode{"NORMAL"};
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
    retry_limit_ = this->declare_parameter<int>("retry_limit", 2);
    skip_on_failure_ = this->declare_parameter<bool>("skip_on_failure", false);

    global_frame_ = this->declare_parameter<std::string>("global_frame", "map");
    goal_topic_ = this->declare_parameter<std::string>("goal_topic", "/yastar_goal");
    path_topic_ = this->declare_parameter<std::string>("path_topic", "/global_path");
    follower_event_topic_ =
      this->declare_parameter<std::string>("follower_event_topic", "/follower_event");
    mode_cmd_topic_ = this->declare_parameter<std::string>("mode_cmd_topic", "/locomotion/mode_cmd");
    status_topic_ = this->declare_parameter<std::string>("status_topic", "/mission_status");
    markers_topic_ = this->declare_parameter<std::string>("markers_topic", "/mission_waypoints");
    reached_debounce_sec_ = this->declare_parameter<double>("reached_debounce_sec", 0.25);

    loadWaypoints(mission_yaml_);

    const auto clock_type = this->get_clock()->get_clock_type();
    boot_time_ = rclcpp::Time(0, 0, clock_type);
    mission_start_time_ = rclcpp::Time(0, 0, clock_type);
    dispatch_time_ = rclcpp::Time(0, 0, clock_type);
    dwell_start_time_ = rclcpp::Time(0, 0, clock_type);

    goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic_, 10);
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(
      path_topic_, rclcpp::QoS(1).transient_local().reliable());
    mode_pub_ = this->create_publisher<std_msgs::msg::String>(
      mode_cmd_topic_, rclcpp::QoS(1).transient_local().reliable());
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

    timer_ = rclcpp::create_timer(
      this, this->get_clock(), rclcpp::Duration::from_seconds(0.2),
      std::bind(&MissionManagerNode::tick, this));

    publishMarkers();
    publishStatus();

    RCLCPP_INFO(
      this->get_logger(),
      "MissionManagerNode started | yaml=\"%s\" (%zu waypoints) | auto_start=%s | "
      "retry_limit=%d | skip_on_failure=%s",
      mission_yaml_.c_str(), waypoints_.size(), auto_start_ ? "true" : "false",
      retry_limit_, skip_on_failure_ ? "true" : "false");
  }

private:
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
        RCLCPP_ERROR(this->get_logger(), "Invalid mission YAML (missing 'waypoints' list): %s", path.c_str());
        return;
      }

      for (size_t i = 0; i < list.size(); ++i) {
        const auto & item = list[i];
        Waypoint wp;
        wp.name = item["name"] ? item["name"].as<std::string>() : ("wp_" + std::to_string(i + 1));
        wp.x = item["x"].as<double>();
        wp.y = item["y"].as<double>();
        wp.yaw = item["yaw"] ? item["yaw"].as<double>() : 0.0;
        wp.action_mode = item["action_mode"] ? item["action_mode"].as<std::string>() : "NORMAL";
        wp.dwell_sec = item["dwell_sec"] ? item["dwell_sec"].as<double>() : 0.5;
        wp.timeout_sec = item["timeout_sec"] ? item["timeout_sec"].as<double>() : 35.0;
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

  void dispatchCurrentWaypoint()
  {
    if (current_idx_ >= waypoints_.size()) {
      finishMission();
      return;
    }

    auto & wp = waypoints_[current_idx_];
    wp.status = WaypointStatus::ACTIVE;

    std_msgs::msg::String mode_msg;
    mode_msg.data = wp.action_mode;
    mode_pub_->publish(mode_msg);

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, wp.yaw);

    geometry_msgs::msg::PoseStamped goal;
    goal.header.stamp = this->now();
    goal.header.frame_id = global_frame_;
    goal.pose.position.x = wp.x;
    goal.pose.position.y = wp.y;
    goal.pose.position.z = 0.0;
    goal.pose.orientation.x = q.x();
    goal.pose.orientation.y = q.y();
    goal.pose.orientation.z = q.z();
    goal.pose.orientation.w = q.w();
    goal_pub_->publish(goal);

    dispatch_time_ = this->now();
    state_ = MissionState::EXECUTING;

    RCLCPP_INFO(
      this->get_logger(),
      "Dispatched [%zu/%zu] %s (%.2f, %.2f, yaw=%.2f) | mode=%s | retry=%d/%d",
      current_idx_ + 1, waypoints_.size(), wp.name.c_str(), wp.x, wp.y, wp.yaw,
      wp.action_mode.c_str(), retries_, retry_limit_);
  }

  void finishMission()
  {
    const double total_s = (mission_start_time_.nanoseconds() > 0)
      ? (this->now() - mission_start_time_).seconds()
      : 0.0;
    state_ = MissionState::COMPLETED;
    RCLCPP_INFO(
      this->get_logger(),
      "Mission COMPLETED (%zu waypoints) in %.2f s.", waypoints_.size(), total_s);
  }

  void handleFailure(const std::string & reason)
  {
    if (current_idx_ >= waypoints_.size()) {
      return;
    }
    auto & wp = waypoints_[current_idx_];

    if (retries_ < retry_limit_) {
      ++retries_;
      RCLCPP_WARN(
        this->get_logger(),
        "Waypoint [%zu/%zu] %s failed (%s). Retrying %d/%d.",
        current_idx_ + 1, waypoints_.size(), wp.name.c_str(), reason.c_str(),
        retries_, retry_limit_);
      state_ = MissionState::DISPATCHING;
      return;
    }

    wp.status = WaypointStatus::FAILED;
    if (skip_on_failure_) {
      RCLCPP_WARN(
        this->get_logger(),
        "Waypoint [%zu/%zu] %s exceeded retry_limit (%d). Skipping to next.",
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
        "Waypoint [%zu/%zu] %s exceeded retry_limit (%d) (%s). Aborting mission.",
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
    auto_started_ = true;  // Prevent immediate re-auto-start after manual reset.
    for (auto & wp : waypoints_) {
      wp.status = WaypointStatus::PENDING;
    }
    state_ = MissionState::IDLE;
    res->success = true;
    res->message = "Mission reset to waypoint 0 (IDLE).";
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
        state_ = MissionState::DISPATCHING;
        RCLCPP_INFO(this->get_logger(), "Auto-starting mission after startup grace period.");
      }
    }

    switch (state_) {
      case MissionState::DISPATCHING:
        dispatchCurrentWaypoint();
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

    publishStatus();
    publishMarkers();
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
          << wp.name << " (mode=" << wp.action_mode << ")";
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
      label.scale.z = 0.20;
      label.color.r = 1.0f;
      label.color.g = 1.0f;
      label.color.b = 1.0f;
      label.color.a = 1.0f;
      label.text = std::to_string(i + 1) + ":" + wp.name;
      arr.markers.push_back(std::move(label));
    }

    markers_pub_->publish(arr);
  }

  // Parameters
  std::string mission_yaml_;
  bool auto_start_{false};
  int retry_limit_{2};
  bool skip_on_failure_{false};

  std::string global_frame_;
  std::string goal_topic_;
  std::string path_topic_;
  std::string follower_event_topic_;
  std::string mode_cmd_topic_;
  std::string status_topic_;
  std::string markers_topic_;
  double reached_debounce_sec_{0.25};

  // State
  std::vector<Waypoint> waypoints_;
  size_t current_idx_{0};
  int retries_{0};
  bool auto_started_{false};
  MissionState state_{MissionState::IDLE};

  bool boot_time_init_{false};
  rclcpp::Time boot_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time mission_start_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time dispatch_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time dwell_start_time_{0, 0, RCL_ROS_TIME};

  // ROS interfaces
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mode_pub_;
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
