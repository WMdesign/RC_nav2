#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <sstream>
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

struct RestrictedOffset
{
  int dx;
  int dy;
  double weight;
};

struct RestrictedSource
{
  int x;
  int y;
  uint8_t cost;
};

class ElevationCostmapNode : public rclcpp::Node
{
public:
  ElevationCostmapNode()
  : Node("elevation_costmap_node")
  {
    // 1. 话题与坐标系参数
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    cloud_topic_ = this->declare_parameter<std::string>("cloud_topic", "/livox/lidar");
    static_map_topic_ = this->declare_parameter<std::string>("static_map_topic", "/map");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/elevation_costmap");
    use_static_map_ = this->declare_parameter<bool>("use_static_map", true);
    lethal_prior_yaml_ = this->declare_parameter<std::string>("lethal_prior_yaml", "");
    mark_unknown_cells_ = this->declare_parameter<bool>("mark_unknown_cells", true);
    footprint_clear_radius_ = this->declare_parameter<double>("footprint_clear_radius", 0.38);

    // 2. 栅格尺寸参数（0.05m 分辨率，20m x 20m 覆盖赛场）
    resolution_ = this->declare_parameter<double>("resolution", 0.05);
    origin_x_ = this->declare_parameter<double>("origin_x", -10.0);
    origin_y_ = this->declare_parameter<double>("origin_y", -10.0);
    size_x_m_ = this->declare_parameter<double>("size_x", 20.0);
    size_y_m_ = this->declare_parameter<double>("size_y", 20.0);

    // 3. 点云滤波参数（V1.5：放宽高度范围以完整覆盖最高台阶顶面 0.36m 及沟壑底部，同时避开高处干扰）
    min_range_ = this->declare_parameter<double>("min_range", 0.36);
    max_range_ = this->declare_parameter<double>("max_range", 5.5);
    cloud_min_z_ = this->declare_parameter<double>("cloud_min_z", -0.50);
    cloud_max_z_ = this->declare_parameter<double>("cloud_max_z", 0.60);

    // 4. 2.5D 高程地形判据参数（V1.5：单向高差 + 5x5 平面拟合解耦台阶与斜坡）
    step_free_max_ = this->declare_parameter<double>("step_free_max", 0.04);
    step_lethal_min_ = this->declare_parameter<double>("step_lethal_min", 0.26);
    slope_free_max_deg_ = this->declare_parameter<double>("slope_free_max_deg", 15.0);
    slope_lethal_deg_ = this->declare_parameter<double>("slope_lethal_deg", 35.0);
    slope_max_rmse_ = this->declare_parameter<double>("slope_max_rmse", 0.015);
    min_plane_points_ = this->declare_parameter<int>("min_plane_points", 10);
    plane_fit_max_nb_jump_ = this->declare_parameter<double>("plane_fit_max_nb_jump", 0.06);
    restrict_roughness_ = this->declare_parameter<double>("restrict_roughness", 0.025);

    // 5. 三层膨胀参数（0.60x0.34m 车身 + 0.03m padding，r_in=0.20m，R_inf=0.65m，k=3.5）
    inscribed_radius_ = this->declare_parameter<double>("inscribed_radius", 0.20);
    inflation_radius_ = this->declare_parameter<double>("inflation_radius", 0.65);
    cost_scaling_factor_ = this->declare_parameter<double>("cost_scaling_factor", 3.5);
    publish_rate_hz_ = this->declare_parameter<double>("publish_rate", 5.0);

    // 6. V1.6 精修参数（孤立致命噪点剔除、限制层闭运算、限制层轻度膨胀、温和高度底色）
    min_lethal_cluster_cells_ = this->declare_parameter<int>("min_lethal_cluster_cells", 3);
    enable_restricted_closing_ = this->declare_parameter<bool>("enable_restricted_closing", true);
    restricted_inflation_radius_ = this->declare_parameter<double>("restricted_inflation_radius", 0.15);
    enable_elevation_base_cost_ = this->declare_parameter<bool>("enable_elevation_base_cost", true);
    base_elev_min_ = this->declare_parameter<double>("base_elev_min", 0.06);
    base_elev_max_ = this->declare_parameter<double>("base_elev_max", 0.36);
    base_elev_cost_min_ = this->declare_parameter<int>("base_elev_cost_min", 25);
    base_elev_cost_max_ = this->declare_parameter<int>("base_elev_cost_max", 85);

    width_ = static_cast<int>(std::ceil(size_x_m_ / resolution_));
    height_ = static_cast<int>(std::ceil(size_y_m_ / resolution_));
    const size_t total_cells = static_cast<size_t>(width_ * height_);

    elev_grid_.resize(total_cells);
    prior_lethal_.assign(total_cells, 0);
    static_lethal_.assign(total_cells, 0);
    footprint_known_.assign(total_cells, 0);
    master_cost_.assign(total_cells, FREE_SPACE);

    if (!lethal_prior_yaml_.empty()) {
      loadLethalPriorYaml(lethal_prior_yaml_);
    }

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
      "ElevationCostmapNode V1.6 started: %dx%d @ %.3fm | use_static_map=%s | "
      "mark_unknown_cells=%s | footprint_clear_radius=%.2f | lethal_prior_yaml=\"%s\" (%zu cells) | "
      "cloud_z=[%.2f, %.2f] | step=[%.2f, %.2f] | slope=[%.1f, %.1f] deg "
      "(rmse<=%.3f, min_pts=%d, nb_jump<%.2f) | r_in=%.2f, R_inf=%.2f, k=%.2f | "
      "min_lethal_cluster=%d | restricted_closing=%s | restricted_inf_r=%.2f | "
      "elev_base_cost=%s (base_elev=[%.2f, %.2f], base_cost=[%d, %d])",
      width_, height_, resolution_, use_static_map_ ? "true" : "false",
      mark_unknown_cells_ ? "true" : "false", footprint_clear_radius_,
      lethal_prior_yaml_.c_str(), prior_lethal_count_,
      cloud_min_z_, cloud_max_z_, step_free_max_, step_lethal_min_,
      slope_free_max_deg_, slope_lethal_deg_, slope_max_rmse_, min_plane_points_,
      plane_fit_max_nb_jump_, inscribed_radius_, inflation_radius_, cost_scaling_factor_,
      min_lethal_cluster_cells_, enable_restricted_closing_ ? "true" : "false",
      restricted_inflation_radius_, enable_elevation_base_cost_ ? "true" : "false",
      base_elev_min_, base_elev_max_, base_elev_cost_min_, base_elev_cost_max_);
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

    restricted_kernel_.clear();
    if (restricted_inflation_radius_ > 0.0) {
      const int r_cells = static_cast<int>(std::ceil(restricted_inflation_radius_ / resolution_));
      for (int dy = -r_cells; dy <= r_cells; ++dy) {
        for (int dx = -r_cells; dx <= r_cells; ++dx) {
          const double dist =
            std::hypot(static_cast<double>(dx), static_cast<double>(dy)) * resolution_;
          if (dist > 0.0 && dist < restricted_inflation_radius_) {
            restricted_kernel_.push_back({dx, dy, 1.0 - dist / restricted_inflation_radius_});
          }
        }
      }
    }
  }

  inline bool worldToGrid(double wx, double wy, int & gx, int & gy) const
  {
    gx = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
    gy = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
    return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
  }

  static std::string trimStr(const std::string & s)
  {
    size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start]))) {
      ++start;
    }
    size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1]))) {
      --end;
    }
    std::string out = s.substr(start, end - start);
    if (out.size() >= 2 &&
      ((out.front() == '"' && out.back() == '"') ||
      (out.front() == '\'' && out.back() == '\'')))
    {
      out = out.substr(1, out.size() - 2);
    }
    return out;
  }

  static bool nextPgmToken(std::istream & is, std::string & tok)
  {
    tok.clear();
    char ch = 0;
    while (is.get(ch)) {
      if (std::isspace(static_cast<unsigned char>(ch))) {
        continue;
      }
      if (ch == '#') {
        std::string dummy;
        std::getline(is, dummy);
        continue;
      }
      tok.push_back(ch);
      break;
    }
    if (tok.empty()) {
      return false;
    }
    while (is.get(ch)) {
      if (std::isspace(static_cast<unsigned char>(ch))) {
        break;
      }
      if (ch == '#') {
        std::string dummy;
        std::getline(is, dummy);
        break;
      }
      tok.push_back(ch);
    }
    return true;
  }

  void loadLethalPriorYaml(const std::string & yaml_path)
  {
    std::fill(prior_lethal_.begin(), prior_lethal_.end(), 0);
    prior_lethal_count_ = 0;

    std::ifstream yf(yaml_path);
    if (!yf.is_open()) {
      RCLCPP_WARN(this->get_logger(), "Failed to open lethal_prior_yaml: %s", yaml_path.c_str());
      return;
    }

    std::string image_name;
    double p_res = 0.0;
    double p_ox = 0.0;
    double p_oy = 0.0;
    int negate = 0;
    double occupied_thresh = 0.65;
    bool in_origin_list = false;
    int origin_idx = 0;

    std::string line;
    while (std::getline(yf, line)) {
      const size_t hash_pos = line.find('#');
      if (hash_pos != std::string::npos) {
        line = line.substr(0, hash_pos);
      }
      const std::string trimmed = trimStr(line);
      if (trimmed.empty()) {
        continue;
      }

      if (in_origin_list) {
        if (trimmed.front() == '-') {
          const std::string val_str = trimStr(trimmed.substr(1));
          try {
            const double val = std::stod(val_str);
            if (origin_idx == 0) {
              p_ox = val;
            } else if (origin_idx == 1) {
              p_oy = val;
            }
            ++origin_idx;
          } catch (...) {
          }
          continue;
        }
        in_origin_list = false;
      }

      const size_t colon_pos = trimmed.find(':');
      if (colon_pos == std::string::npos) {
        continue;
      }
      const std::string key = trimStr(trimmed.substr(0, colon_pos));
      const std::string val = trimStr(trimmed.substr(colon_pos + 1));

      if (key == "image") {
        image_name = val;
      } else if (key == "resolution") {
        try {
          p_res = std::stod(val);
        } catch (...) {
        }
      } else if (key == "negate") {
        try {
          negate = std::stoi(val);
        } catch (...) {
        }
      } else if (key == "occupied_thresh") {
        try {
          occupied_thresh = std::stod(val);
        } catch (...) {
        }
      } else if (key == "origin") {
        if (val.empty()) {
          in_origin_list = true;
          origin_idx = 0;
        } else {
          std::string cleaned = val;
          std::replace(cleaned.begin(), cleaned.end(), '[', ' ');
          std::replace(cleaned.begin(), cleaned.end(), ']', ' ');
          std::replace(cleaned.begin(), cleaned.end(), ',', ' ');
          std::istringstream iss(cleaned);
          iss >> p_ox >> p_oy;
        }
      }
    }

    if (image_name.empty() || p_res <= 0.0) {
      RCLCPP_WARN(
        this->get_logger(),
        "Invalid lethal_prior_yaml metadata (image=\"%s\", resolution=%.4f): %s",
        image_name.c_str(), p_res, yaml_path.c_str());
      return;
    }

    std::filesystem::path img_path(image_name);
    if (img_path.is_relative()) {
      img_path = std::filesystem::path(yaml_path).parent_path() / img_path;
    }

    std::ifstream pf(img_path, std::ios::binary);
    if (!pf.is_open()) {
      RCLCPP_WARN(
        this->get_logger(), "Failed to open lethal prior PGM: %s", img_path.string().c_str());
      return;
    }

    std::string magic;
    std::string w_tok;
    std::string h_tok;
    std::string mv_tok;
    if (!nextPgmToken(pf, magic) || !nextPgmToken(pf, w_tok) ||
      !nextPgmToken(pf, h_tok) || !nextPgmToken(pf, mv_tok))
    {
      RCLCPP_WARN(
        this->get_logger(), "Invalid PGM header in lethal prior map: %s",
        img_path.string().c_str());
      return;
    }

    const int pgm_w = std::stoi(w_tok);
    const int pgm_h = std::stoi(h_tok);
    const int maxval = std::stoi(mv_tok);
    if (pgm_w <= 0 || pgm_h <= 0 || maxval <= 0 || (magic != "P5" && magic != "P2")) {
      RCLCPP_WARN(
        this->get_logger(), "Unsupported PGM format (%s %dx%d maxval=%d): %s",
        magic.c_str(), pgm_w, pgm_h, maxval, img_path.string().c_str());
      return;
    }

    const size_t pixel_count = static_cast<size_t>(pgm_w) * static_cast<size_t>(pgm_h);
    std::vector<int> pixels(pixel_count, maxval);

    if (magic == "P5") {
      if (maxval <= 255) {
        std::vector<uint8_t> raw(pixel_count, static_cast<uint8_t>(maxval));
        pf.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(pixel_count));
        if (static_cast<size_t>(pf.gcount()) != pixel_count) {
          RCLCPP_WARN(
            this->get_logger(), "Truncated P5 PGM data in %s", img_path.string().c_str());
          return;
        }
        for (size_t i = 0; i < pixel_count; ++i) {
          pixels[i] = static_cast<int>(raw[i]);
        }
      } else {
        std::vector<uint8_t> raw(pixel_count * 2, 0);
        pf.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size()));
        if (static_cast<size_t>(pf.gcount()) != raw.size()) {
          RCLCPP_WARN(
            this->get_logger(), "Truncated 16-bit P5 PGM data in %s", img_path.string().c_str());
          return;
        }
        for (size_t i = 0; i < pixel_count; ++i) {
          pixels[i] = (static_cast<int>(raw[2 * i]) << 8) | static_cast<int>(raw[2 * i + 1]);
        }
      }
    } else {
      for (size_t i = 0; i < pixel_count; ++i) {
        std::string v_tok;
        if (!nextPgmToken(pf, v_tok)) {
          RCLCPP_WARN(
            this->get_logger(), "Truncated P2 PGM data in %s", img_path.string().c_str());
          return;
        }
        pixels[i] = std::stoi(v_tok);
      }
    }

    const double inv_max = 1.0 / static_cast<double>(maxval);
    for (int py = 0; py < pgm_h; ++py) {
      const int iy = pgm_h - 1 - py;
      const double wy = p_oy + (static_cast<double>(iy) + 0.5) * p_res;
      for (int px = 0; px < pgm_w; ++px) {
        const int val = pixels[static_cast<size_t>(py) * static_cast<size_t>(pgm_w) +
            static_cast<size_t>(px)];
        const double occ = negate
          ? (static_cast<double>(val) * inv_max)
          : (static_cast<double>(maxval - val) * inv_max);
        if (occ >= occupied_thresh) {
          const double wx = p_ox + (static_cast<double>(px) + 0.5) * p_res;
          int gx = 0;
          int gy = 0;
          if (worldToGrid(wx, wy, gx, gy)) {
            const size_t idx = static_cast<size_t>(gy * width_ + gx);
            if (!prior_lethal_[idx]) {
              prior_lethal_[idx] = 1;
              ++prior_lethal_count_;
            }
          }
        }
      }
    }
  }

  void clearRobotFootprint()
  {
    if (footprint_clear_radius_ <= 0.0) {
      return;
    }
    geometry_msgs::msg::TransformStamped tf_base;
    try {
      tf_base = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }

    const double cx = tf_base.transform.translation.x;
    const double cy = tf_base.transform.translation.y;
    const double r2 = footprint_clear_radius_ * footprint_clear_radius_;

    const int gx_min = std::max(
      0, static_cast<int>(std::floor((cx - footprint_clear_radius_ - origin_x_) / resolution_)));
    const int gx_max = std::min(
      width_ - 1,
      static_cast<int>(std::floor((cx + footprint_clear_radius_ - origin_x_) / resolution_)));
    const int gy_min = std::max(
      0, static_cast<int>(std::floor((cy - footprint_clear_radius_ - origin_y_) / resolution_)));
    const int gy_max = std::min(
      height_ - 1,
      static_cast<int>(std::floor((cy + footprint_clear_radius_ - origin_y_) / resolution_)));

    for (int gy = gy_min; gy <= gy_max; ++gy) {
      const double wy = origin_y_ + (static_cast<double>(gy) + 0.5) * resolution_;
      const double dy = wy - cy;
      for (int gx = gx_min; gx <= gx_max; ++gx) {
        const double wx = origin_x_ + (static_cast<double>(gx) + 0.5) * resolution_;
        const double dx = wx - cx;
        if (dx * dx + dy * dy <= r2) {
          footprint_known_[static_cast<size_t>(gy * width_ + gx)] = 1;
        }
      }
    }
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
      if (mz < cloud_min_z_ || mz > cloud_max_z_) {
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

    clearRobotFootprint();
  }

  void classifyTerrainCells()
  {
    std::fill(master_cost_.begin(), master_cost_.end(), FREE_SPACE);

    const double slope_free_max_rad = slope_free_max_deg_ * kPi / 180.0;
    const double slope_lethal_rad = slope_lethal_deg_ * kPi / 180.0;

    static constexpr int kDx8[8] = {-1, 0, 1, -1, 1, -1, 0, 1};
    static constexpr int kDy8[8] = {-1, -1, -1, 0, 0, 1, 1, 1};

    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        const size_t idx = static_cast<size_t>(y * width_ + x);

        if (prior_lethal_[idx] || static_lethal_[idx]) {
          master_cost_[idx] = LETHAL_OBSTACLE;
          continue;
        }

        const auto & cell = elev_grid_[idx];
        if (!cell.valid) {
          if (footprint_known_[idx]) {
            master_cost_[idx] = FREE_SPACE;
          } else if (mark_unknown_cells_) {
            master_cost_[idx] = NO_INFORMATION;
          }
          continue;
        }

        const double cell_z = static_cast<double>(cell.mean_z);

        // 1. 单向高差归属（仅较高格承担向上台阶，仅低洼格承担向下落差，防止吞噬狭窄平地）
        double nb_z[8];
        int nb_cnt = 0;
        for (int k = 0; k < 8; ++k) {
          const int nx = x + kDx8[k];
          const int ny = y + kDy8[k];
          if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {
            continue;
          }
          const auto & nb = elev_grid_[static_cast<size_t>(ny * width_ + nx)];
          if (!nb.valid) {
            continue;
          }
          nb_z[nb_cnt++] = static_cast<double>(nb.mean_z);
        }

        double up_step = 0.0;
        double down_drop = 0.0;
        double min_nb_z = cell_z;
        if (nb_cnt > 0) {
          std::sort(nb_z, nb_z + nb_cnt);
          min_nb_z = nb_z[0];
          const double max_nb_z = nb_z[nb_cnt - 1];
          const double median_nb_z = (nb_cnt % 2 == 1)
            ? nb_z[nb_cnt / 2]
            : 0.5 * (nb_z[nb_cnt / 2 - 1] + nb_z[nb_cnt / 2]);

          up_step = std::max(0.0, cell_z - min_nb_z);
          if (cell_z < -step_free_max_) {
            down_drop = std::max(0.0, max_nb_z - cell_z);
          } else {
            down_drop = std::max(0.0, median_nb_z - cell_z);
          }
        }

        const double variance = (cell.count > 1)
          ? static_cast<double>(cell.m2) / static_cast<double>(cell.count - 1)
          : 0.0;
        const double roughness = std::sqrt(std::max(0.0, variance));
        const double cell_span = std::max(0.0, static_cast<double>(cell.max_z - cell.min_z));

        // 仅在非低平地面且样本充足时引入噪声补偿后的垂向跨度，防止 0.24m 台阶边缘因极值漂移误判 254
        double step_h = std::max(up_step, down_drop);
        if (cell.count >= 3 &&
          (up_step >= 0.5 * step_free_max_ ||
          down_drop >= 0.5 * step_free_max_ ||
          roughness >= restrict_roughness_))
        {
          const double effective_span = (nb_cnt > 0)
            ? std::max(0.0, static_cast<double>(cell.max_z) - min_nb_z - 0.015)
            : std::max(0.0, cell_span - 0.03);
          step_h = std::max(step_h, effective_span);
        }

        const double s_rough = (roughness > restrict_roughness_)
          ? std::clamp(
          (roughness - restrict_roughness_) / std::max(1e-3, restrict_roughness_ * 3.0), 0.0, 1.0)
          : 0.0;

        // 2. 分级判定：禁行台阶 -> 可通行限制层台阶（严禁被坡度抢跑覆盖为 254）
        if (step_h >= step_lethal_min_) {
          master_cost_[idx] = LETHAL_OBSTACLE;
          continue;
        }

        if (step_h >= step_free_max_) {
          const double s_step = std::clamp(
            (step_h - step_free_max_) / std::max(1e-3, step_lethal_min_ - step_free_max_),
            0.0, 1.0);
          const double risk = std::clamp(s_step + 0.10 * s_rough, 0.0, 1.0);
          const int c = RESTRICTED_MIN +
            static_cast<int>(std::round(risk * (RESTRICTED_MAX - RESTRICTED_MIN)));
          master_cost_[idx] = static_cast<uint8_t>(
            std::clamp(c, static_cast<int>(RESTRICTED_MIN), static_cast<int>(RESTRICTED_MAX)));
          continue;
        }

        // 3. 连续地面/斜坡区域：5x5 最小二乘平面拟合 + 残差与台阶断层/双峰守卫
        double px[25];
        double py[25];
        double pz[25];
        bool valid_5x5[5][5] = {};
        double z_5x5[5][5] = {};
        double min_z_5x5 = std::numeric_limits<double>::max();
        double max_z_5x5 = std::numeric_limits<double>::lowest();
        int n = 0;
        double sum_x = 0.0;
        double sum_y = 0.0;
        double sum_z = 0.0;

        for (int dy = -2; dy <= 2; ++dy) {
          const int ny = y + dy;
          if (ny < 0 || ny >= height_) {
            continue;
          }
          for (int dx = -2; dx <= 2; ++dx) {
            const int nx = x + dx;
            if (nx < 0 || nx >= width_) {
              continue;
            }
            const auto & nb = elev_grid_[static_cast<size_t>(ny * width_ + nx)];
            if (!nb.valid) {
              continue;
            }
            const double lx = static_cast<double>(dx) * resolution_;
            const double ly = static_cast<double>(dy) * resolution_;
            const double lz = static_cast<double>(nb.mean_z);
            valid_5x5[dy + 2][dx + 2] = true;
            z_5x5[dy + 2][dx + 2] = lz;
            min_z_5x5 = std::min(min_z_5x5, lz);
            max_z_5x5 = std::max(max_z_5x5, lz);
            px[n] = lx;
            py[n] = ly;
            pz[n] = lz;
            sum_x += lx;
            sum_y += ly;
            sum_z += lz;
            ++n;
          }
        }

        double s_slope = 0.0;
        if (n >= min_plane_points_) {
          // 台阶断层/双峰守卫：防止跨越台阶的 5x5 窗口拟合出伪陡坡并误判 254
          bool is_step_vicinity = false;
          const double span_5x5 = max_z_5x5 - min_z_5x5;
          if (span_5x5 >= step_free_max_) {
            // (a) 双峰分布判别：中间高度带 [0.30, 0.70] 内无有效栅格
            const double mid_low = min_z_5x5 + 0.30 * span_5x5;
            const double mid_high = min_z_5x5 + 0.70 * span_5x5;
            int mid_count = 0;
            for (int i = 0; i < n; ++i) {
              if (pz[i] >= mid_low && pz[i] <= mid_high) {
                ++mid_count;
              }
            }
            if (mid_count == 0) {
              is_step_vicinity = true;
            }

            // (b) 局部 8 邻域阶跃判别：任意相邻有效格高差 >= plane_fit_max_nb_jump_
            if (!is_step_vicinity) {
              static constexpr int kFwdDx[4] = {1, 0, 1, -1};
              static constexpr int kFwdDy[4] = {0, 1, 1, 1};
              for (int r = 0; r < 5 && !is_step_vicinity; ++r) {
                for (int c = 0; c < 5 && !is_step_vicinity; ++c) {
                  if (!valid_5x5[r][c]) {
                    continue;
                  }
                  for (int k = 0; k < 4; ++k) {
                    const int nr = r + kFwdDy[k];
                    const int nc = c + kFwdDx[k];
                    if (nr < 0 || nr >= 5 || nc < 0 || nc >= 5 || !valid_5x5[nr][nc]) {
                      continue;
                    }
                    if (std::abs(z_5x5[r][c] - z_5x5[nr][nc]) >= plane_fit_max_nb_jump_) {
                      is_step_vicinity = true;
                      break;
                    }
                  }
                }
              }
            }
          }

          if (!is_step_vicinity) {
            const double inv_n = 1.0 / static_cast<double>(n);
            const double mean_x = sum_x * inv_n;
            const double mean_y = sum_y * inv_n;
            const double mean_z = sum_z * inv_n;

            double sxx = 0.0;
            double sxy = 0.0;
            double syy = 0.0;
            double sxz = 0.0;
            double syz = 0.0;
            for (int i = 0; i < n; ++i) {
              const double ux = px[i] - mean_x;
              const double uy = py[i] - mean_y;
              const double uz = pz[i] - mean_z;
              sxx += ux * ux;
              sxy += ux * uy;
              syy += uy * uy;
              sxz += ux * uz;
              syz += uy * uz;
            }

            const double det = sxx * syy - sxy * sxy;
            if (det > 1e-10) {
              const double a = (syy * sxz - sxy * syz) / det;
              const double b = (-sxy * sxz + sxx * syz) / det;

              double sse = 0.0;
              for (int i = 0; i < n; ++i) {
                const double err = (pz[i] - mean_z) - (a * (px[i] - mean_x) + b * (py[i] - mean_y));
                sse += err * err;
              }
              const double plane_rmse = std::sqrt(sse * inv_n);
              const double slope_rad = std::atan(std::hypot(a, b));

              if (plane_rmse <= slope_max_rmse_) {
                if (slope_rad >= slope_lethal_rad) {
                  master_cost_[idx] = LETHAL_OBSTACLE;
                  continue;
                }
                if (slope_rad > slope_free_max_rad) {
                  s_slope = std::clamp(
                    (slope_rad - slope_free_max_rad) /
                    std::max(1e-3, slope_lethal_rad - slope_free_max_rad),
                    0.0, 1.0);
                }
              }
            }
          }
        }

        const double risk = std::clamp(s_slope + 0.5 * s_rough, 0.0, 1.0);
        if (risk > 0.0) {
          const int c = RESTRICTED_MIN +
            static_cast<int>(std::round(risk * (RESTRICTED_MAX - RESTRICTED_MIN)));
          master_cost_[idx] = static_cast<uint8_t>(
            std::clamp(c, static_cast<int>(RESTRICTED_MIN), static_cast<int>(RESTRICTED_MAX)));
        }

        // 4. 温和高度底色（仅对已扫描非禁行栅格，严格 < 128，不掩盖边缘层次与墙体斥力谷底）
        if (enable_elevation_base_cost_ &&
          master_cost_[idx] < INSCRIBED_OBSTACLE &&
          cell_z > base_elev_min_)
        {
          const double t = std::clamp(
            (cell_z - base_elev_min_) / std::max(1e-3, base_elev_max_ - base_elev_min_),
            0.0, 1.0);
          const int c_min = std::clamp(base_elev_cost_min_, 0, 127);
          const int c_max = std::clamp(base_elev_cost_max_, c_min, 127);
          const int base_cost = std::clamp<int>(
            static_cast<int>(std::lround(c_min + t * (c_max - c_min))), 0, 127);
          master_cost_[idx] = std::max(master_cost_[idx], static_cast<uint8_t>(base_cost));
        }
      }
    }
  }

  void filterAndCloseTerrain()
  {
    const size_t total = static_cast<size_t>(width_ * height_);

    // 1. 在线孤立 254 噪点剔除（严格豁免先验/静态致命格）
    if (min_lethal_cluster_cells_ > 1) {
      const std::vector<uint8_t> snap = master_cost_;
      for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
          const size_t idx = static_cast<size_t>(y * width_ + x);
          if (snap[idx] != LETHAL_OBSTACLE) {
            continue;
          }
          if (prior_lethal_[idx] || static_lethal_[idx]) {
            continue;
          }
          int lethal_cnt = 0;
          for (int dy = -1; dy <= 1; ++dy) {
            const int ny = y + dy;
            if (ny < 0 || ny >= height_) {
              continue;
            }
            for (int dx = -1; dx <= 1; ++dx) {
              const int nx = x + dx;
              if (nx < 0 || nx >= width_) {
                continue;
              }
              if (snap[static_cast<size_t>(ny * width_ + nx)] == LETHAL_OBSTACLE) {
                ++lethal_cnt;
              }
            }
          }
          if (lethal_cnt < min_lethal_cluster_cells_) {
            master_cost_[idx] = 200;
          }
        }
      }
    }

    // 2. 限制层 3x3 8邻域形态学闭运算（先膨胀 1 格再腐蚀 1 格，修补 1 格断点）
    if (enable_restricted_closing_) {
      const std::vector<uint8_t> orig_cost = master_cost_;
      std::vector<uint8_t> dilated(total, 0);

      for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
          bool any = false;
          for (int dy = -1; dy <= 1 && !any; ++dy) {
            const int ny = y + dy;
            if (ny < 0 || ny >= height_) {
              continue;
            }
            for (int dx = -1; dx <= 1; ++dx) {
              const int nx = x + dx;
              if (nx < 0 || nx >= width_) {
                continue;
              }
              const uint8_t c = orig_cost[static_cast<size_t>(ny * width_ + nx)];
              if (c >= RESTRICTED_MIN && c <= RESTRICTED_MAX) {
                any = true;
                break;
              }
            }
          }
          if (any) {
            dilated[static_cast<size_t>(y * width_ + x)] = 1;
          }
        }
      }

      for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
          const size_t idx = static_cast<size_t>(y * width_ + x);
          if (orig_cost[idx] >= RESTRICTED_MIN) {
            continue;
          }
          bool all_set = true;
          for (int dy = -1; dy <= 1 && all_set; ++dy) {
            const int ny = y + dy;
            if (ny < 0 || ny >= height_) {
              all_set = false;
              break;
            }
            for (int dx = -1; dx <= 1; ++dx) {
              const int nx = x + dx;
              if (nx < 0 || nx >= width_ ||
                !dilated[static_cast<size_t>(ny * width_ + nx)])
              {
                all_set = false;
                break;
              }
            }
          }
          if (all_set) {
            int sum = 0;
            int cnt = 0;
            for (int dy = -1; dy <= 1; ++dy) {
              const int ny = y + dy;
              for (int dx = -1; dx <= 1; ++dx) {
                const int nx = x + dx;
                const uint8_t c = orig_cost[static_cast<size_t>(ny * width_ + nx)];
                if (c >= RESTRICTED_MIN && c <= RESTRICTED_MAX) {
                  sum += static_cast<int>(c);
                  ++cnt;
                }
              }
            }
            if (cnt > 0) {
              const int avg = static_cast<int>(
                std::lround(static_cast<double>(sum) / static_cast<double>(cnt)));
              master_cost_[idx] = static_cast<uint8_t>(
                std::clamp(avg, static_cast<int>(RESTRICTED_MIN), static_cast<int>(RESTRICTED_MAX)));
            }
          }
        }
      }
    }
  }

  void inflateThreeLayers()
  {
    const size_t total = static_cast<size_t>(width_ * height_);

    // 在 254 膨胀修改 master_cost_ 之前记录闭运算后的限制层源格，避免对墙体挤压光晕二次膨胀
    std::vector<RestrictedSource> restricted_sources;
    if (!restricted_kernel_.empty()) {
      for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
          const uint8_t c = master_cost_[static_cast<size_t>(y * width_ + x)];
          if (c >= RESTRICTED_MIN && c <= RESTRICTED_MAX) {
            restricted_sources.push_back({x, y, c});
          }
        }
      }
    }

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

        const uint8_t terrain = master_cost_[idx];
        if (terrain == LETHAL_OBSTACLE) {
          master_cost_[idx] = LETHAL_OBSTACLE;
        } else if (terrain == NO_INFORMATION) {
          if (inf_cost > FREE_SPACE) {
            master_cost_[idx] = inf_cost;
          }
        } else {
          master_cost_[idx] = std::max(terrain, inf_cost);
        }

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

    // 限制层轻度线性衰减安全膨胀（严禁生成 253 / 254，正确处理 255 未知格）
    if (!restricted_kernel_.empty()) {
      for (const auto & src : restricted_sources) {
        for (const auto & off : restricted_kernel_) {
          const int nx = src.x + off.dx;
          const int ny = src.y + off.dy;
          if (nx < 0 || nx >= width_ || ny < 0 || ny >= height_) {
            continue;
          }
          const int sc = std::clamp<int>(
            static_cast<int>(std::lround(static_cast<double>(src.cost) * off.weight)),
            0, static_cast<int>(RESTRICTED_MAX));
          if (sc <= 0) {
            continue;
          }
          const size_t nidx = static_cast<size_t>(ny * width_ + nx);
          const uint8_t cur = master_cost_[nidx];
          if (cur == LETHAL_OBSTACLE || cur == INSCRIBED_OBSTACLE) {
            continue;
          }
          if (cur == NO_INFORMATION) {
            master_cost_[nidx] = static_cast<uint8_t>(sc);
          } else {
            master_cost_[nidx] = std::max(cur, static_cast<uint8_t>(sc));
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
    clearRobotFootprint();
    classifyTerrainCells();
    filterAndCloseTerrain();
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

  std::string map_frame_, base_frame_, cloud_topic_, static_map_topic_, output_topic_;
  std::string lethal_prior_yaml_;
  bool use_static_map_;
  bool mark_unknown_cells_;
  double footprint_clear_radius_;
  size_t prior_lethal_count_{0};
  double resolution_, origin_x_, origin_y_, size_x_m_, size_y_m_;
  double min_range_, max_range_, cloud_min_z_, cloud_max_z_;
  double step_free_max_, step_lethal_min_;
  double slope_free_max_deg_, slope_lethal_deg_, slope_max_rmse_, plane_fit_max_nb_jump_;
  int min_plane_points_;
  double restrict_roughness_;
  double inscribed_radius_, inflation_radius_, cost_scaling_factor_, publish_rate_hz_;
  int min_lethal_cluster_cells_;
  bool enable_restricted_closing_;
  double restricted_inflation_radius_;
  bool enable_elevation_base_cost_;
  double base_elev_min_, base_elev_max_;
  int base_elev_cost_min_, base_elev_cost_max_;

  int width_{0}, height_{0};
  int cell_inf_radius_{0}, max_dist_sq_{0};
  std::vector<ElevationCell> elev_grid_;
  std::vector<uint8_t> prior_lethal_;
  std::vector<uint8_t> static_lethal_;
  std::vector<uint8_t> footprint_known_;
  std::vector<uint8_t> master_cost_;
  std::vector<uint8_t> cached_cost_;
  std::vector<RestrictedOffset> restricted_kernel_;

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
