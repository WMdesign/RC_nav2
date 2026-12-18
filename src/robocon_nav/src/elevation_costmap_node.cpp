#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace robocon_nav
{

constexpr double kPi = 3.14159265358979323846;

// 标准代价值区间 [0, 255]（与 Nav2 及后续自研 YAstar 对齐）
constexpr uint8_t FREE_SPACE = 0;
constexpr uint8_t RESTRICTED_MIN = 128;      // 限制层下界（地形高风险 / 姿态敏感区）
constexpr uint8_t RESTRICTED_MAX = 252;      // 限制层上界
constexpr uint8_t INSCRIBED_OBSTACLE = 253;  // 禁行层（内切圆膨胀）
constexpr uint8_t LETHAL_OBSTACLE = 254;     // 禁行层（致命障碍源）
constexpr uint8_t NO_INFORMATION = 255;

struct ElevationCell
{
  bool valid = false;
  float min_z = std::numeric_limits<float>::max();
  float max_z = std::numeric_limits<float>::lowest();
  float mean_z = 0.0f;
  float m2 = 0.0f;  // Welford 在线方差累计量
  uint32_t count = 0;
};

struct InflationNode
{
  int x;
  int y;
  int src_x;
  int src_y;
};

class ElevationCostmapNode : public rclcpp::Node
{
public:
  ElevationCostmapNode()
  : Node("elevation_costmap_node")
  {
    // 1. 话题与坐标系参数
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    cloud_topic_ = this->declare_parameter<std::string>("cloud_topic", "/livox/lidar");
    static_map_topic_ = this->declare_parameter<std::string>("static_map_topic", "/map");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/elevation_costmap");
    use_static_map_ = this->declare_parameter<bool>("use_static_map", true);

    // 2. 栅格尺寸参数（0.05m 分辨率，20m x 20m 覆盖赛场）
    resolution_ = this->declare_parameter<double>("resolution", 0.05);
    origin_x_ = this->declare_parameter<double>("origin_x", -10.0);
    origin_y_ = this->declare_parameter<double>("origin_y", -10.0);
    size_x_m_ = this->declare_parameter<double>("size_x", 20.0);
    size_y_m_ = this->declare_parameter<double>("size_y", 20.0);

    // 3. 点云滤波参数（滤掉车身自遮挡盲区与 0.27m 以上限高横梁）
    min_range_ = this->declare_parameter<double>("min_range", 0.36);
    max_range_ = this->declare_parameter<double>("max_range", 5.5);
    z_min_ = this->declare_parameter<double>("z_min", -0.20);
    z_max_ = this->declare_parameter<double>("z_max", 0.27);

    // 4. 2.5D 高程地形判据参数
    lethal_step_h_ = this->declare_parameter<double>("lethal_step_h", 0.14);
    restrict_step_h_ = this->declare_parameter<double>("restrict_step_h", 0.035);
    lethal_slope_deg_ = this->declare_parameter<double>("lethal_slope_deg", 35.0);
    restrict_slope_deg_ = this->declare_parameter<double>("restrict_slope_deg", 15.0);
    restrict_roughness_ = this->declare_parameter<double>("restrict_roughness", 0.025);

    // 5. 三层膨胀参数（0.60x0.34m 车身 + 0.03m padding，r_in=0.20m，R_inf=0.65m，k=3.5）
    inscribed_radius_ = this->declare_parameter<double>("inscribed_radius", 0.20);
    inflation_radius_ = this->declare_parameter<double>("inflation_radius", 0.65);
    cost_scaling_factor_ = this->declare_parameter<double>("cost_scaling_factor", 3.5);
    publish_rate_hz_ = this->declare_parameter<double>("publish_rate", 5.0);

    width_ = static_cast<int>(std::ceil(size_x_m_ / resolution_));
    height_ = static_cast<int>(std::ceil(size_y_m_ / resolution_));
    const size_t total_cells = static_cast<size_t>(width_ * height_);

    elev_grid_.resize(total_cells);
    static_lethal_.assign(total_cells, 0);
    master_cost_.assign(total_cells, FREE_SPACE);

    buildInflationLUT();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ElevationCostmapNode::cloudCallback, this, std::placeholders::_1));

    if (use_static_map_) {
      auto map_qos = rclcpp::QoS(1).transient_local().reliable();
      static_map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        static_map_topic_, map_qos,
        std::bind(&ElevationCostmapNode::staticMapCallback, this, std::placeholders::_1));
    }

    costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(output_topic_, 10);

    auto period = std::chrono::duration<double>(1.0 / std::max(0.5, publish_rate_hz_));
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&ElevationCostmapNode::updateAndPublish, this));

    RCLCPP_INFO(
      this->get_logger(),
      "ElevationCostmapNode started: %dx%d @ %.3fm | r_in=%.2f, R_inf=%.2f, k=%.2f",
      width_, height_, resolution_, inscribed_radius_, inflation_radius_, cost_scaling_factor_);
  }

private:
  void buildInflationLUT()
  {
    cell_inf_radius_ = static_cast<int>(std::ceil(inflation_radius_ / resolution_));
    max_dist_sq_ = cell_inf_radius_ * cell_inf_radius_;
    cached_cost_.assign(static_cast<size_t>(max_dist_sq_ + 1), FREE_SPACE);

    for (int d2 = 0; d2 <= max_dist_sq_; ++d2) {
      const double dist_m = std::sqrt(static_cast<double>(d2)) * resolution_;
      if (d2 == 0) {
        cached_cost_[d2] = LETHAL_OBSTACLE;
      } else if (dist_m <= inscribed_radius_) {
        cached_cost_[d2] = INSCRIBED_OBSTACLE;
      } else if (dist_m <= inflation_radius_) {
        const double factor = std::exp(-cost_scaling_factor_ * (dist_m - inscribed_radius_));
        const int c = static_cast<int>(std::floor(252.0 * factor));
        cached_cost_[d2] = static_cast<uint8_t>(std::clamp(c, 1, 252));
      } else {
        cached_cost_[d2] = FREE_SPACE;
      }
    }
  }

  inline bool worldToGrid(double wx, double wy, int & gx, int & gy) const
  {
    gx = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
    gy = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
    return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
  }

  void staticMapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    std::fill(static_lethal_.begin(), static_lethal_.end(), 0);
    const double s_res = msg->info.resolution;
    const double s_ox = msg->info.origin.position.x;
    const double s_oy = msg->info.origin.position.y;
    const uint32_t s_w = msg->info.width;
    const uint32_t s_h = msg->info.height;

    for (uint32_t sy = 0; sy < s_h; ++sy) {
      for (uint32_t sx = 0; sx < s_w; ++sx) {
        const int8_t val = msg->data[sy * s_w + sx];
        if (val >= 50) {
          const double wx = s_ox + (static_cast<double>(sx) + 0.5) * s_res;
          const double wy = s_oy + (static_cast<double>(sy) + 0.5) * s_res;
          int gx = 0, gy = 0;
          if (worldToGrid(wx, wy, gx, gy)) {
            static_lethal_[static_cast<size_t>(gy * width_ + gx)] = 1;
          }
        }
      }
    }
    RCLCPP_INFO_ONCE(this->get_logger(), "Static map fused into elevation costmap.");
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped tf_stamped;
    try {
      tf_stamped = tf_buffer_->lookupTransform(
        map_frame_, msg->header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000, "TF lookup failed: %s", ex.what());
      return;
    }

    const auto & q_msg = tf_stamped.transform.rotation;
    const auto & t_msg = tf_stamped.transform.translation;
    const tf2::Matrix3x3 rot(tf2::Quaternion(q_msg.x, q_msg.y, q_msg.z, q_msg.w));
    const tf2::Vector3 trans(t_msg.x, t_msg.y, t_msg.z);

    const double min_r2 = min_range_ * min_range_;
    const double max_r2 = max_range_ * max_range_;

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const float px = *iter_x;
      const float py = *iter_y;
      const float pz = *iter_z;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
        continue;
      }

      const double r2 = static_cast<double>(px) * px + static_cast<double>(py) * py;
      if (r2 < min_r2 || r2 > max_r2) {
        continue;
      }

      const tf2::Vector3 p_map = rot * tf2::Vector3(px, py, pz) + trans;
      const float mz = static_cast<float>(p_map.z());
      if (mz < z_min_ || mz > z_max_) {
        continue;
      }

      int gx = 0, gy = 0;
      if (!worldToGrid(p_map.x(), p_map.y(), gx, gy)) {
        continue;
      }

      auto & cell = elev_grid_[static_cast<size_t>(gy * width_ + gx)];
      cell.valid = true;
      cell.min_z = std::min(cell.min_z, mz);
      cell.max_z = std::max(cell.max_z, mz);

      if (cell.count < 100) {
        cell.count += 1;
        const float delta = mz - cell.mean_z;
        cell.mean_z += delta / static_cast<float>(cell.count);
        const float delta2 = mz - cell.mean_z;
        cell.m2 += delta * delta2;
      } else {
        constexpr float alpha = 0.05f;
        const float delta = mz - cell.mean_z;
        cell.mean_z += alpha * delta;
      }
    }
  }

  void classifyTerrainCells()
  {
    std::fill(master_cost_.begin(), master_cost_.end(), FREE_SPACE);

    const double lethal_tan = std::tan(lethal_slope_deg_ * kPi / 180.0);
    const double restrict_tan = std::tan(restrict_slope_deg_ * kPi / 180.0);

    static constexpr int kDx[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    static constexpr int kDy[8] = {-1, -1, -1, 0, 0, 1, 1, 1};
    const double diag_dist = resolution_ * std::sqrt(2.0);

    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        const size_t idx = static_cast<size_t>(y * width_ + x);

        if (static_lethal_[idx]) {
          master_cost_[idx] = LETHAL_OBSTACLE;
          continue;
        }

        const auto & cell = elev_grid_[idx];
        if (!cell.valid) {
          continue;
        }

        double max_step_h = static_cast<double>(cell.max_z - cell.min_z);
        double max_slope_tan = 0.0;

        for (int k = 0; k < 8; ++k) {
          const int nx = x + kDx[k];
          const int ny = y + kDy[k];
          if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {
            continue;
          }
          const auto & nb = elev_grid_[static_cast<size_t>(ny * width_ + nx)];
          if (!nb.valid) {
            continue;
          }
          const double dz = std::abs(static_cast<double>(cell.mean_z - nb.mean_z));
          const double dist = (kDx[k] != 0 && kDy[k] != 0) ? diag_dist : resolution_;
          max_step_h = std::max(max_step_h, dz);
          max_slope_tan = std::max(max_slope_tan, dz / dist);
        }

        const double variance = (cell.count > 1)
          ? static_cast<double>(cell.m2) / static_cast<double>(cell.count - 1)
          : 0.0;
        const double roughness = std::sqrt(std::max(0.0, variance));

        if (max_step_h >= lethal_step_h_ || max_slope_tan >= lethal_tan) {
          master_cost_[idx] = LETHAL_OBSTACLE;
          continue;
        }

        double s_step = 0.0;
        if (max_step_h > restrict_step_h_) {
          s_step = (max_step_h - restrict_step_h_) /
            std::max(1e-3, lethal_step_h_ - restrict_step_h_);
        }
        double s_slope = 0.0;
        if (max_slope_tan > restrict_tan) {
          s_slope = (max_slope_tan - restrict_tan) /
            std::max(1e-3, lethal_tan - restrict_tan);
        }
        double s_rough = 0.0;
        if (roughness > restrict_roughness_) {
          s_rough = (roughness - restrict_roughness_) / std::max(1e-3, restrict_roughness_ * 3.0);
        }

        const double risk = std::clamp(0.5 * s_step + 0.35 * s_slope + 0.15 * s_rough, 0.0, 1.0);
        if (risk > 0.0) {
          const int c = RESTRICTED_MIN +
            static_cast<int>(std::round(risk * (RESTRICTED_MAX - RESTRICTED_MIN)));
          master_cost_[idx] = static_cast<uint8_t>(std::clamp(c, int(RESTRICTED_MIN), int(RESTRICTED_MAX)));
        }
      }
    }
  }

  void inflateThreeLayers()
  {
    const size_t total = static_cast<size_t>(width_ * height_);
    std::vector<int> best_dist_sq(total, max_dist_sq_ + 1);
    std::vector<std::vector<InflationNode>> buckets(static_cast<size_t>(max_dist_sq_ + 1));

    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        const size_t idx = static_cast<size_t>(y * width_ + x);
        if (master_cost_[idx] == LETHAL_OBSTACLE) {
          best_dist_sq[idx] = 0;
          buckets[0].push_back({x, y, x, y});
        }
      }
    }

    static constexpr int kDx4[4] = {-1, 1, 0, 0};
    static constexpr int kDy4[4] = {0, 0, -1, 1};

    for (int d2 = 0; d2 <= max_dist_sq_; ++d2) {
      const uint8_t inf_cost = cached_cost_[static_cast<size_t>(d2)];
      for (const auto & node : buckets[static_cast<size_t>(d2)]) {
        const size_t idx = static_cast<size_t>(node.y * width_ + node.x);
        if (d2 > best_dist_sq[idx]) {
          continue;
        }

        master_cost_[idx] = std::max(master_cost_[idx], inf_cost);

        for (int k = 0; k < 4; ++k) {
          const int nx = node.x + kDx4[k];
          const int ny = node.y + kDy4[k];
          if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {
            continue;
          }
          const int dx = nx - node.src_x;
          const int dy = ny - node.src_y;
          const int nd2 = dx * dx + dy * dy;
          const size_t nidx = static_cast<size_t>(ny * width_ + nx);
          if (nd2 < best_dist_sq[nidx]) {
            best_dist_sq[nidx] = nd2;
            buckets[static_cast<size_t>(nd2)].push_back({nx, ny, node.src_x, node.src_y});
          }
        }
      }
    }
  }

  static inline int8_t costToOccupancy(uint8_t cost)
  {
    if (cost == NO_INFORMATION) {
      return -1;
    }
    if (cost == LETHAL_OBSTACLE) {
      return 100;
    }
    if (cost == INSCRIBED_OBSTACLE) {
      return 99;
    }
    if (cost == FREE_SPACE) {
      return 0;
    }
    return static_cast<int8_t>(1 + (97 * (static_cast<int>(cost) - 1)) / 251);
  }

  void updateAndPublish()
  {
    classifyTerrainCells();
    inflateThreeLayers();

    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = this->now();
    grid.header.frame_id = map_frame_;
    grid.info.resolution = static_cast<float>(resolution_);
    grid.info.width = static_cast<uint32_t>(width_);
    grid.info.height = static_cast<uint32_t>(height_);
    grid.info.origin.position.x = origin_x_;
    grid.info.origin.position.y = origin_y_;
    grid.info.origin.position.z = 0.0;
    grid.info.origin.orientation.w = 1.0;

    grid.data.resize(master_cost_.size());
    for (size_t i = 0; i < master_cost_.size(); ++i) {
      grid.data[i] = costToOccupancy(master_cost_[i]);
    }

    costmap_pub_->publish(grid);
  }

  std::string map_frame_, cloud_topic_, static_map_topic_, output_topic_;
  bool use_static_map_;
  double resolution_, origin_x_, origin_y_, size_x_m_, size_y_m_;
  double min_range_, max_range_, z_min_, z_max_;
  double lethal_step_h_, restrict_step_h_, lethal_slope_deg_, restrict_slope_deg_, restrict_roughness_;
  double inscribed_radius_, inflation_radius_, cost_scaling_factor_, publish_rate_hz_;

  int width_{0}, height_{0};
  int cell_inf_radius_{0}, max_dist_sq_{0};
  std::vector<ElevationCell> elev_grid_;
  std::vector<uint8_t> static_lethal_;
  std::vector<uint8_t> master_cost_;
  std::vector<uint8_t> cached_cost_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr static_map_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robocon_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robocon_nav::ElevationCostmapNode>());
  rclcpp::shutdown();
  return 0;
}
