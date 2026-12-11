#ifndef TERRAIN_DISPLAY_HPP
#define TERRAIN_DISPLAY_HPP
#include "terrain_ffi.h"
#include <array>
#include <cmath>
#include <iomanip>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sstream>
#include <stdexcept>
#include <visualization_msgs/msg/marker_array.hpp>

static_assert(sizeof(TmapConfig) == 264 && sizeof(TmapVoxel) == 32 &&
                  sizeof(TmapCell) == 96 && sizeof(TmapHeader) == 128,
              "Terrain C ABI layout mismatch");

// ROS messages and drawing only. Fusion, geometry and classification remain
// Rust.
class TerrainDisplay {
public:
  TerrainDisplay(rclcpp::Node &node, const std::string &frame)
      : node_(node), frame_(frame), service_(nullptr, tmap_destroy) {
    auto number = [&](const std::string &key, double value) {
      return node_.declare_parameter("terrain." + key, value);
    };
    auto count = [&](const std::string &key, int64_t value) {
      const auto n = node_.declare_parameter("terrain." + key, value);
      if (n < 1)
        throw std::runtime_error("terrain." + key + " must be positive");
      return static_cast<uint64_t>(n);
    };
    config_.resolution = number("resolution", 0.15);
    const auto extent = node_.declare_parameter(
        "terrain.half_extent", std::vector<double>{8., 8., 4.});
    if (extent.size() != 3)
      throw std::runtime_error("terrain.half_extent requires 3 values");
    std::copy(extent.begin(), extent.end(), config_.half_extent);
    config_.max_age = number("max_age", 5.);
    config_.max_range = number("max_range", 20.);
    config_.cell_size = number("cell_size", 0.25);
    config_.layer_gap = number("layer_gap", 0.12);
    config_.ground_band = number("ground_band", 0.08);
    config_.max_support_slope = number("max_support_slope_deg", 60.) * radians_;
    config_.min_planar_spread = number("min_planar_spread", 0.01);
    config_.robot_length = number("robot.length", 0.6);
    config_.robot_width = number("robot.width", 0.6);
    config_.robot_height = number("robot.height", 1.0);
    config_.imu_height = number("robot.imu_height", 0.8);
    config_.safety_margin = number("robot.safety_margin", 0.05);
    config_.max_step = number("robot.max_step", 0.08);
    config_.max_slope = number("robot.max_slope_deg", 20.) * radians_;
    config_.max_roughness = number("robot.max_roughness", 0.03);
    config_.layer_tolerance = number("robot.layer_tolerance", 0.35);
    config_.display_radius = number("display_radius", 5.);
    config_.analysis_period = number("analysis_period", 1.);
    config_.max_input_age = number("max_input_age", 2.);
    config_.cpu_threads = count("cpu_threads", 2);
    config_.input_capacity = count("input_capacity", 4);
    config_.max_surface_voxels = count("max_surface_voxels", 50000);
    config_.max_surface_samples = count("max_surface_samples_per_voxel", 64);
    config_.max_analysis_samples = count("max_analysis_samples", 1000000);
    config_.max_samples_per_column = count("max_samples_per_column", 4096);
    config_.min_points = count("min_points", 6);
    config_.max_display_voxels = count("max_display_voxels", 40000);
    config_.max_display_cells = count("max_display_cells", 2500);
    config_.integrate_rays =
        node_.declare_parameter("terrain.integrate_rays", true) ? 1 : 0;
    examples_ =
        node_.declare_parameter("terrain.robot_parameters_are_examples", true);
    if (tmap_abi_version() != 1)
      throw std::runtime_error("Terrain ABI mismatch");
    service_.reset(tmap_create(&config_));
    if (!service_)
      throw std::runtime_error(
          "Invalid terrain configuration or runtime initialization failed");
    last_header_.status = 1;
    voxels_.resize(config_.max_display_voxels);
    cells_.resize(config_.max_display_cells);
    cloud_ = node_.create_publisher<sensor_msgs::msg::PointCloud2>(
        "terrain_map/voxels", 1);
    markers_ = node_.create_publisher<visualization_msgs::msg::MarkerArray>(
        "terrain_map/markers", 1);
    timer_ = node_.create_wall_timer(std::chrono::milliseconds(500),
                                     [this] { poll(); });
    RCLCPP_INFO(node_.get_logger(),
                "Terrain RViz enabled: robot %.2fx%.2fx%.2fm, IMU %.2fm%s",
                config_.robot_length, config_.robot_width, config_.robot_height,
                config_.imu_height,
                examples_ ? " (EXAMPLE parameters; edit terrain_map.yaml)"
                          : "");
  }
  int submit(const void *observations, int64_t stamp) {
    return tmap_submit(service_.get(), observations, stamp);
  }
  void reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    tmap_reset(service_.get());
    last_center_ = {0., 0., 0.};
    clear("Terrain reset; waiting for valid odometry");
  }
  TmapHeader stats() {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_header_;
  }

private:
  static constexpr double radians_ = 0.017453292519943295;
  visualization_msgs::msg::Marker marker(const std::string &name, int type,
                                         const rclcpp::Time &stamp) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = frame_;
    m.header.stamp = stamp;
    m.ns = name;
    m.id = 0;
    m.type = type;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.;
    m.lifetime = rclcpp::Duration::from_seconds(
        std::max(2., config_.analysis_period * 3.));
    return m;
  }
  std::string parameters() const {
    std::ostringstream out;
    out << std::fixed << std::setprecision(2) << (examples_ ? "EXAMPLE " : "")
        << "robot=" << config_.robot_length << "x" << config_.robot_width << "x"
        << config_.robot_height << "m\nIMU=" << config_.imu_height
        << "m step=" << config_.max_step
        << "m slope=" << config_.max_slope / radians_ << "deg\n"
        << "RED blocked | YELLOW unknown | GREEN pass\n"
        << "Voxel colors: observations, NOT costs";
    return out.str();
  }
  visualization_msgs::msg::Marker text(const std::string &value,
                                       const rclcpp::Time &stamp) {
    auto m = marker("terrain_status",
                    visualization_msgs::msg::Marker::TEXT_VIEW_FACING, stamp);
    m.pose.position.x = last_center_[0];
    m.pose.position.y = last_center_[1];
    m.pose.position.z = last_center_[2] + 1.4;
    m.scale.z = 0.10;
    m.color.r = 1.;
    m.color.g = 1.;
    m.color.b = 1.;
    m.color.a = 1.;
    m.text = value + "\n" + parameters();
    return m;
  }
  sensor_msgs::msg::PointCloud2 cloud(const rclcpp::Time &stamp, size_t count) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = frame_;
    msg.header.stamp = stamp;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(2, "xyz", "rgb");
    modifier.resize(count);
    msg.is_dense = true;
    if (count == 0)
      return msg;
    sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"),
        z(msg, "z");
    sensor_msgs::PointCloud2Iterator<uint8_t> r(msg, "r"), g(msg, "g"),
        b(msg, "b");
    for (size_t i = 0; i < count; ++i, ++x, ++y, ++z, ++r, ++g, ++b) {
      *x = static_cast<float>(voxels_[i].position[0]);
      *y = static_cast<float>(voxels_[i].position[1]);
      *z = static_cast<float>(voxels_[i].position[2]);
      *r = (voxels_[i].rgb >> 16) & 255;
      *g = (voxels_[i].rgb >> 8) & 255;
      *b = voxels_[i].rgb & 255;
    }
    return msg;
  }
  void clear(const std::string &reason) {
    const auto stamp = node_.now();
    cloud_->publish(cloud(stamp, 0));
    visualization_msgs::msg::MarkerArray out;
    auto deletion = marker("", 0, stamp);
    deletion.action = visualization_msgs::msg::Marker::DELETEALL;
    out.markers.push_back(deletion);
    out.markers.push_back(text(reason, stamp));
    markers_->publish(out);
  }
  void poll() {
    std::lock_guard<std::mutex> lock(mutex_);
    TmapHeader h{};
    const auto result = tmap_read(service_.get(), &h, voxels_.data(),
                                  voxels_.size(), cells_.data(), cells_.size());
    last_header_ = h;
    if (result != 0 || h.status != 0) {
      const char *reason =
          result != 0     ? "Terrain ABI read error"
          : h.status == 1 ? "Waiting for terrain / valid odometry"
          : h.status == 2
              ? "Terrain resynchronizing after dropped/rejected observations"
          : h.status == 3
              ? "Terrain input stale; previous display withdrawn"
              : "Terrain analysis error; check configuration/capacity";
      clear(reason);
      return;
    }
    const auto stamp = rclcpp::Time(h.stamp_ns);
    std::copy(std::begin(h.center), std::end(h.center), last_center_.begin());
    cloud_->publish(cloud(stamp, h.voxel_count));
    visualization_msgs::msg::MarkerArray out;
    auto tiles = marker("terrain_cells",
                        visualization_msgs::msg::Marker::CUBE_LIST, stamp);
    tiles.scale.x = config_.cell_size * 0.9;
    tiles.scale.y = config_.cell_size * 0.9;
    tiles.scale.z = 0.035;
    auto normals = marker("terrain_normals",
                          visualization_msgs::msg::Marker::LINE_LIST, stamp);
    normals.scale.x = 0.012;
    normals.color.r = 0.3;
    normals.color.g = 0.7;
    normals.color.b = 1.;
    normals.color.a = 0.8;
    std::array<size_t, 3> counts{};
    std::array<size_t, 6> reasons{};
    for (size_t i = 0; i < h.cell_count; ++i) {
      const auto &cell = cells_[i];
      geometry_msgs::msg::Point p;
      p.x = cell.position[0];
      p.y = cell.position[1];
      p.z = cell.position[2] + 0.025;
      tiles.points.push_back(p);
      std_msgs::msg::ColorRGBA color;
      color.a = 0.75;
      if (cell.state == 1) {
        color.r = 0.95;
        color.g = 0.18;
        color.b = 0.12;
      } else if (cell.state == 2) {
        color.r = 0.15;
        color.g = 0.85;
        color.b = 0.35;
      } else {
        color.r = 0.9;
        color.g = 0.7;
        color.b = 0.15;
      }
      tiles.colors.push_back(color);
      if (cell.state < counts.size())
        ++counts[cell.state];
      for (size_t bit = 0; bit < reasons.size(); ++bit)
        if (cell.reasons & (1U << bit))
          ++reasons[bit];
      if (i < 500 && cell.normal[2] > 0.) {
        normals.points.push_back(p);
        p.x += cell.normal[0] * 0.2;
        p.y += cell.normal[1] * 0.2;
        p.z += cell.normal[2] * 0.2;
        normals.points.push_back(p);
      }
    }
    out.markers.push_back(tiles);
    out.markers.push_back(normals);
    auto footprint = marker("terrain_footprint",
                            visualization_msgs::msg::Marker::LINE_STRIP, stamp);
    footprint.scale.x = 0.025;
    footprint.color.r = 0.4;
    footprint.color.g = 0.7;
    footprint.color.b = 1.;
    footprint.color.a = 1.;
    const double radius =
        std::hypot(config_.robot_length, config_.robot_width) * 0.5 +
        config_.safety_margin;
    for (int i = 0; i <= 64; ++i) {
      const double angle = i * 6.283185307179586 / 64.;
      geometry_msgs::msg::Point p;
      p.x = h.center[0] + radius * std::cos(angle);
      p.y = h.center[1] + radius * std::sin(angle);
      p.z = h.center[2] + 0.06;
      footprint.points.push_back(p);
    }
    out.markers.push_back(footprint);
    std::ostringstream summary;
    summary << "Terrain rev=" << h.revision << " epoch=" << h.epoch
            << "\nvoxels=" << h.voxel_count << " cells=" << h.cell_count << "\n"
            << "red=" << counts[1] << " yellow=" << counts[0]
            << " green=" << counts[2] << "\nstep=" << reasons[2]
            << " low=" << reasons[3] << " body=" << reasons[4] << "\n"
            << "compute=" << std::fixed << std::setprecision(1) << h.compute_ms
            << "ms dropped=" << h.dropped_updates
            << " clipped=" << h.clipped_voxels << "/" << h.clipped_cells;
    out.markers.push_back(text(summary.str(), stamp));
    markers_->publish(out);
  }
  rclcpp::Node &node_;
  std::string frame_;
  TmapConfig config_{};
  bool examples_ = true;
  std::unique_ptr<void, decltype(&tmap_destroy)> service_;
  std::vector<TmapVoxel> voxels_;
  std::vector<TmapCell> cells_;
  std::array<double, 3> last_center_{};
  std::mutex mutex_;
  TmapHeader last_header_{};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_;
  rclcpp::TimerBase::SharedPtr timer_;
};
#endif
