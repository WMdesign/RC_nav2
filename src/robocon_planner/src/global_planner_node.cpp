#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "robocon_planner/yastar.hpp"

namespace robocon_planner
{

class GlobalPlannerNode : public rclcpp::Node
{
public:
  GlobalPlannerNode()
  : Node("global_planner_node")
  {
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");
    costmap_topic_ = this->declare_parameter<std::string>("costmap_topic", "/elevation_costmap");
    goal_topic_ = this->declare_parameter<std::string>("goal_topic", "/yastar_goal");
    path_topic_ = this->declare_parameter<std::string>("path_topic", "/global_path");
    raw_path_topic_ = this->declare_parameter<std::string>("raw_path_topic", "/global_path_raw");

    allow_unknown_ = this->declare_parameter<bool>("allow_unknown", true);
    unknown_cost_ = this->declare_parameter<double>("unknown_cost", 18.0);
    squeeze_penalty_max_ = this->declare_parameter<double>("squeeze_penalty_max", 4.0);
    restricted_penalty_max_ = this->declare_parameter<double>("restricted_penalty_max", 25.0);
    enable_simplify_ = this->declare_parameter<bool>("enable_simplify", true);
    simplify_max_cost_ = this->declare_parameter<double>("simplify_max_cost", 5.0);
    densify_step_ = this->declare_parameter<double>("densify_step", 0.10);
    rescue_start_goal_ = this->declare_parameter<bool>("rescue_start_goal", true);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    auto path_qos = rclcpp::QoS(1).transient_local().reliable();
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>(path_topic_, path_qos);
    raw_path_pub_ = this->create_publisher<nav_msgs::msg::Path>(raw_path_topic_, path_qos);

    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_, 10,
      std::bind(&GlobalPlannerNode::costmapCallback, this, std::placeholders::_1));

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      goal_topic_, 10,
      std::bind(&GlobalPlannerNode::goalCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "GlobalPlannerNode started | costmap=%s | goal=%s | path=%s | raw_path=%s | "
      "unknown_cost=%.2f | simplify=%s (max_cost=%.2f, step=%.2fm)",
      costmap_topic_.c_str(), goal_topic_.c_str(), path_topic_.c_str(), raw_path_topic_.c_str(),
      unknown_cost_, enable_simplify_ ? "on" : "off", simplify_max_cost_, densify_step_);
  }

private:
  void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    const int width = static_cast<int>(msg->info.width);
    const int height = static_cast<int>(msg->info.height);
    const float resolution = msg->info.resolution;
    if (width <= 0 || height <= 0 || resolution <= 0.0f) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Received invalid costmap metadata: %dx%d @ %.4f", width, height, resolution);
      return;
    }

    const size_t expected_size = static_cast<size_t>(width) * static_cast<size_t>(height);
    if (msg->data.size() != expected_size) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "Costmap size mismatch: got %zu, expected %zu", msg->data.size(), expected_size);
      return;
    }

    cost_buffer_.resize(expected_size);
    for (size_t i = 0; i < expected_size; ++i) {
      const int8_t v = msg->data[i];
      if (v >= 100) {
        cost_buffer_[i] = 254;
      } else if (v == 99) {
        cost_buffer_[i] = 253;
      } else if (v == 0) {
        cost_buffer_[i] = 0;
      } else if (v < 0) {
        cost_buffer_[i] = allow_unknown_ ? 255 : 254;
      } else {
        const long mapped = std::lround(1.0 + (static_cast<double>(v) - 1.0) * 251.0 / 97.0);
        cost_buffer_[i] = static_cast<uint8_t>(std::clamp(mapped, 1L, 252L));
      }
    }

    const float origin_x = static_cast<float>(msg->info.origin.position.x);
    const float origin_y = static_cast<float>(msg->info.origin.position.y);

    map_width_ = width;
    map_height_ = height;
    map_resolution_ = resolution;
    map_origin_x_ = origin_x;
    map_origin_y_ = origin_y;

    yastar_.setCostMap(
      width, height, resolution, origin_x, origin_y,
      cost_buffer_.data(),
      static_cast<float>(squeeze_penalty_max_),
      static_cast<float>(restricted_penalty_max_),
      static_cast<float>(unknown_cost_));

    has_costmap_ = true;
  }

  void goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    if (!has_costmap_) {
      RCLCPP_WARN(this->get_logger(), "Cannot plan path: no costmap received yet on %s", costmap_topic_.c_str());
      return;
    }

    Eigen::Vector2f goal(
      static_cast<float>(msg->pose.position.x),
      static_cast<float>(msg->pose.position.y));
    tf2::Quaternion q_goal(
      msg->pose.orientation.x,
      msg->pose.orientation.y,
      msg->pose.orientation.z,
      msg->pose.orientation.w);
    if (q_goal.length2() < 1e-8) {
      q_goal.setRPY(0.0, 0.0, 0.0);
    } else {
      q_goal.normalize();
    }

    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
      try {
        const auto tf_goal = tf_buffer_->lookupTransform(
          map_frame_, msg->header.frame_id, tf2::TimePointZero);
        const auto & q = tf_goal.transform.rotation;
        const auto & t = tf_goal.transform.translation;
        const tf2::Quaternion q_tf(q.x, q.y, q.z, q.w);
        const tf2::Matrix3x3 rot(q_tf);
        const tf2::Vector3 trans(t.x, t.y, t.z);
        const tf2::Vector3 p_map =
          rot * tf2::Vector3(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z) + trans;
        goal.x() = static_cast<float>(p_map.x());
        goal.y() = static_cast<float>(p_map.y());
        q_goal = (q_tf * q_goal).normalized();
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN(
          this->get_logger(), "Failed to transform goal from %s to %s: %s",
          msg->header.frame_id.c_str(), map_frame_.c_str(), ex.what());
        return;
      }
    }

    Eigen::Vector2f start(0.0f, 0.0f);
    try {
      const auto tf_base = tf_buffer_->lookupTransform(
        map_frame_, base_frame_, tf2::TimePointZero);
      start.x() = static_cast<float>(tf_base.transform.translation.x);
      start.y() = static_cast<float>(tf_base.transform.translation.y);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(
        this->get_logger(), "TF lookup %s -> %s failed: %s",
        map_frame_.c_str(), base_frame_.c_str(), ex.what());
      return;
    }

    const auto t_start = std::chrono::steady_clock::now();

    bool start_rescued = false;
    bool goal_rescued = false;
    if (rescue_start_goal_) {
      if (yastar_.pointInObsticle(start.x(), start.y())) {
        const Eigen::Vector2f rescued = yastar_.findSavePoint(start.x(), start.y());
        if (!yastar_.pointInObsticle(rescued.x(), rescued.y())) {
          RCLCPP_INFO(
            this->get_logger(),
            "Rescued start from lethal cell (%.3f, %.3f) -> (%.3f, %.3f)",
            start.x(), start.y(), rescued.x(), rescued.y());
          start = rescued;
          start_rescued = true;
        }
      }
      if (yastar_.pointInObsticle(goal.x(), goal.y())) {
        const Eigen::Vector2f rescued = yastar_.findSavePoint(goal.x(), goal.y());
        if (!yastar_.pointInObsticle(rescued.x(), rescued.y())) {
          RCLCPP_INFO(
            this->get_logger(),
            "Rescued goal from lethal cell (%.3f, %.3f) -> (%.3f, %.3f)",
            goal.x(), goal.y(), rescued.x(), rescued.y());
          goal = rescued;
          goal_rescued = true;
        }
      }
    }

    const std::vector<Eigen::Vector2f> raw_path = yastar_.search(start, goal);
    if (raw_path.size() < 2) {
      const double elapsed_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
      RCLCPP_WARN(
        this->get_logger(),
        "Planning failed (%.2f ms) | start=(%.2f, %.2f) goal=(%.2f, %.2f) | rescue=(start:%s, goal:%s)",
        elapsed_ms, start.x(), start.y(), goal.x(), goal.y(),
        start_rescued ? "yes" : "no", goal_rescued ? "yes" : "no");
      return;
    }

    const rclcpp::Time stamp = this->now();
    raw_path_pub_->publish(buildPathMsg(raw_path, stamp, &q_goal));

    std::vector<Eigen::Vector2f> work_path;
    if (enable_simplify_) {
      work_path =
        yastar_.simplifyPathCostAware(raw_path, static_cast<float>(simplify_max_cost_));
    } else {
      work_path = raw_path;
    }

    // Snap continuous start/goal onto endpoints in-place (instead of push_back)
    // to avoid 180-degree backward micro-hooks when goal lies behind the grid cell center.
    const float snap_tol = (map_resolution_ > 0.0f) ? (1.5f * map_resolution_) : 0.08f;
    if (!start_rescued && !work_path.empty() &&
      (work_path.front() - start).norm() <= snap_tol)
    {
      work_path.front() = start;
    }
    if (!goal_rescued && !work_path.empty()) {
      const float goal_delta = (work_path.back() - goal).norm();
      if (goal_delta <= snap_tol) {
        work_path.back() = goal;
      } else if (goal_delta > 1e-3f) {
        work_path.push_back(goal);
      }
    }

    const std::vector<Eigen::Vector2f> final_path =
      enable_simplify_ ? densifyPolyline(work_path, static_cast<float>(densify_step_)) : work_path;

    path_pub_->publish(buildPathMsg(final_path, stamp, &q_goal));

    const float direct_dist = (goal - start).norm();
    const float final_len = YAstar::getLength(final_path);
    if (direct_dist > 0.5f && final_len > 1.25f * direct_dist &&
      map_width_ > 0 && map_height_ > 0 && map_resolution_ > 0.0f &&
      cost_buffer_.size() == static_cast<size_t>(map_width_) * static_cast<size_t>(map_height_))
    {
      const int steps = std::max(1, static_cast<int>(std::ceil(direct_dist / (0.5f * map_resolution_))));
      uint8_t max_direct_cost = 0;
      bool found_nonfree = false;
      float first_wx = 0.0f;
      float first_wy = 0.0f;
      uint8_t first_cost = 0;
      for (int s = 0; s <= steps; ++s) {
        const float t = static_cast<float>(s) / static_cast<float>(steps);
        const Eigen::Vector2f pt = start + t * (goal - start);
        const int gx = static_cast<int>(std::floor((pt.x() - map_origin_x_) / map_resolution_));
        const int gy = static_cast<int>(std::floor((pt.y() - map_origin_y_) / map_resolution_));
        if (gx < 0 || gx >= map_width_ || gy < 0 || gy >= map_height_) {
          continue;
        }
        const uint8_t c = cost_buffer_[static_cast<size_t>(gy) * static_cast<size_t>(map_width_) + static_cast<size_t>(gx)];
        if (c > max_direct_cost) {
          max_direct_cost = c;
        }
        if (!found_nonfree && c > 0) {
          found_nonfree = true;
          first_wx = map_origin_x_ + (static_cast<float>(gx) + 0.5f) * map_resolution_;
          first_wy = map_origin_y_ + (static_cast<float>(gy) + 0.5f) * map_resolution_;
          first_cost = c;
        }
      }
      RCLCPP_WARN(
        this->get_logger(),
        "Detour detected: final_len=%.2fm vs direct_dist=%.2fm (ratio=%.2f) | "
        "max_direct_cost=%u | first_nonfree=%s (%.2f, %.2f) cost=%u",
        final_len, direct_dist, final_len / direct_dist,
        static_cast<unsigned int>(max_direct_cost),
        found_nonfree ? "yes" : "none", first_wx, first_wy,
        static_cast<unsigned int>(first_cost));
    }

    const double elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();

    const size_t fn = final_path.size();
    const auto & p0 = final_path[0];
    const auto & p1 = final_path[fn / 3];
    const auto & p2 = final_path[(2 * fn) / 3];
    const auto & p3 = final_path[fn - 1];

    RCLCPP_INFO(
      this->get_logger(),
      "Planned in %.2f ms | raw=%zu -> final=%zu pts | path_len=%.2fm (direct=%.2fm) | "
      "pts=[(%.2f,%.2f)->(%.2f,%.2f)->(%.2f,%.2f)->(%.2f,%.2f)] | rescue=(start:%s, goal:%s)",
      elapsed_ms, raw_path.size(), fn, final_len, direct_dist,
      p0.x(), p0.y(), p1.x(), p1.y(), p2.x(), p2.y(), p3.x(), p3.y(),
      start_rescued ? "yes" : "no", goal_rescued ? "yes" : "no");
  }

  static std::vector<Eigen::Vector2f> densifyPolyline(
    const std::vector<Eigen::Vector2f> & pts, float step)
  {
    if (pts.size() < 2 || step <= 1e-4f) {
      return pts;
    }

    std::vector<Eigen::Vector2f> dense;
    dense.reserve(pts.size() * 4);
    for (size_t i = 0; i + 1 < pts.size(); ++i) {
      const Eigen::Vector2f & p0 = pts[i];
      const Eigen::Vector2f & p1 = pts[i + 1];
      const float seg_len = (p1 - p0).norm();
      dense.push_back(p0);
      if (seg_len > step) {
        const int num_segs = std::max(1, static_cast<int>(std::ceil(seg_len / step)));
        for (int k = 1; k < num_segs; ++k) {
          const float t = static_cast<float>(k) / static_cast<float>(num_segs);
          dense.push_back(p0 + t * (p1 - p0));
        }
      }
    }
    dense.push_back(pts.back());
    return dense;
  }

  nav_msgs::msg::Path buildPathMsg(
    const std::vector<Eigen::Vector2f> & pts,
    const rclcpp::Time & stamp,
    const tf2::Quaternion * goal_orientation = nullptr) const
  {
    nav_msgs::msg::Path msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = map_frame_;
    msg.poses.reserve(pts.size());

    double last_yaw = 0.0;
    for (size_t i = 0; i < pts.size(); ++i) {
      if (i + 1 < pts.size()) {
        const float dx = pts[i + 1].x() - pts[i].x();
        const float dy = pts[i + 1].y() - pts[i].y();
        if (std::hypot(dx, dy) > 1e-6f) {
          last_yaw = std::atan2(static_cast<double>(dy), static_cast<double>(dx));
        }
      }

      tf2::Quaternion q;
      if (i + 1 == pts.size() && goal_orientation != nullptr) {
        q = *goal_orientation;
      } else {
        q.setRPY(0.0, 0.0, last_yaw);
      }

      geometry_msgs::msg::PoseStamped pose;
      pose.header = msg.header;
      pose.pose.position.x = static_cast<double>(pts[i].x());
      pose.pose.position.y = static_cast<double>(pts[i].y());
      pose.pose.position.z = 0.0;
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      msg.poses.push_back(std::move(pose));
    }
    return msg;
  }

  std::string map_frame_;
  std::string base_frame_;
  std::string costmap_topic_;
  std::string goal_topic_;
  std::string path_topic_;
  std::string raw_path_topic_;

  bool allow_unknown_{true};
  double unknown_cost_{18.0};
  double squeeze_penalty_max_{4.0};
  double restricted_penalty_max_{25.0};
  bool enable_simplify_{true};
  double simplify_max_cost_{5.0};
  double densify_step_{0.10};
  bool rescue_start_goal_{true};

  bool has_costmap_{false};
  int map_width_{0};
  int map_height_{0};
  float map_resolution_{0.0f};
  float map_origin_x_{0.0f};
  float map_origin_y_{0.0f};
  std::vector<uint8_t> cost_buffer_;
  YAstar yastar_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr raw_path_pub_;
};

}  // namespace robocon_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robocon_planner::GlobalPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
