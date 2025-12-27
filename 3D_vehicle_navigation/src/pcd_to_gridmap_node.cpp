#include <algorithm>
#include <cmath>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl/common/common.h>
#include <pcl/filters/passthrough.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vector>

class PCDToGridMapNode : public rclcpp::Node {
public:
  PCDToGridMapNode() : Node("pcd_to_gridmap_node") {
    this->declare_parameter("pcd_filename", "");
    this->declare_parameter("resolution", 0.1);
    this->declare_parameter("map_frame_id", "map");
    this->declare_parameter("max_slope_deg", 20.0);
    this->declare_parameter("roughness_threshold",
                            0.05); // Standard deviation of height

    std::string pcd_filename = this->get_parameter("pcd_filename").as_string();
    resolution_ = this->get_parameter("resolution").as_double();
    map_frame_id_ = this->get_parameter("map_frame_id").as_string();
    max_slope_ = std::tan(this->get_parameter("max_slope_deg").as_double() *
                          M_PI / 180.0);
    roughness_threshold_ =
        this->get_parameter("roughness_threshold").as_double();

    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());
    trav_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/traversability_grid",
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local());

    if (!pcd_filename.empty()) {
      loadAndPublish(pcd_filename);
    }
  }

private:
  void loadAndPublish(const std::string &filename) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(filename, *cloud) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Couldn't read file %s",
                   filename.c_str());
      return;
    }
    RCLCPP_INFO(this->get_logger(), "Loaded %zu points from %s", cloud->size(),
                filename.c_str());

    // 1. Clean data: Remove NaNs and extreme outliers
    double sum_x = 0, sum_y = 0;
    int count = 0;
    int invalid = 0;
    for (const auto &pt : cloud->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) ||
          !std::isfinite(pt.z)) {
        invalid++;
        continue;
      }
      // Hard clamp to avoid astronomical averages from corrupted data
      if (std::abs(pt.x) > 1e6 || std::abs(pt.y) > 1e6 ||
          std::abs(pt.z) > 1e6) {
        invalid++;
        continue;
      }
      sum_x += pt.x;
      sum_y += pt.y;
      count++;
    }

    if (count == 0) {
      RCLCPP_ERROR(this->get_logger(), "No valid points found after cleaning.");
      return;
    }

    double avg_x = sum_x / count;
    double avg_y = sum_y / count;
    RCLCPP_INFO(
        this->get_logger(),
        "PCD Center found at: x=%.2f, y=%.2f. Auto-centering map to (0,0).",
        avg_x, avg_y);

    // 2. Zero-center the cloud and compute stats
    double sq_diff_x = 0, sq_diff_y = 0;
    for (auto &pt : cloud->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
        continue;
      if (std::abs(pt.x) > 1e6 || std::abs(pt.y) > 1e6 || std::abs(pt.z) > 1e6)
        continue;

      pt.x -= avg_x;
      pt.y -= avg_y;

      sq_diff_x += std::pow(pt.x, 2);
      sq_diff_y += std::pow(pt.y, 2);
    }
    double std_x = std::sqrt(sq_diff_x / count);
    double std_y = std::sqrt(sq_diff_y / count);
    RCLCPP_INFO(this->get_logger(),
                "PCD StdDev (post-centering): x=%.2f, y=%.2f", std_x, std_y);

    // 3. Define Grid Size (focused on the area around the origin)
    // We want (0,0) to be in the center of the grid.
    int max_dim = 1000; // 1000x1000 cells @ 0.1m = 100mx100m
    int width = max_dim;
    int height = max_dim;

    double min_x = -(width * resolution_) / 2.0;
    double max_x = (width * resolution_) / 2.0;
    double min_y = -(height * resolution_) / 2.0;
    double max_y = (height * resolution_) / 2.0;

    RCLCPP_INFO(this->get_logger(), "Grid bounds: [%.2f, %.2f] x [%.2f, %.2f]",
                min_x, max_x, min_y, max_y);

    // 4. Populate Grid
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.frame_id = map_frame_id_;
    grid.header.stamp = this->now();
    grid.info.resolution = resolution_;
    grid.info.width = width;
    grid.info.height = height;
    grid.info.origin.position.x = min_x;
    grid.info.origin.position.y = min_y;
    grid.info.origin.orientation.w = 1.0;
    grid.data.assign(width * height, -1);

    // Temp storage for height stats per cell
    struct CellStats {
      std::vector<float> heights;
    };
    std::vector<CellStats> cell_data(width * height);

    for (const auto &pt : cloud->points) {
      if (pt.x < min_x || pt.x >= max_x || pt.y < min_y || pt.y >= max_y)
        continue;
      int ix = (pt.x - min_x) / resolution_;
      int iy = (pt.y - min_y) / resolution_;
      cell_data[iy * width + ix].heights.push_back(pt.z);
    }

    // 5. Analyze Traversability
    for (int i = 0; i < width * height; ++i) {
      auto &heights = cell_data[i].heights;
      if (heights.empty())
        continue;

      float min_z, max_z;
      auto result = std::minmax_element(heights.begin(), heights.end());
      min_z = *result.first;
      max_z = *result.second;

      float slope = (max_z - min_z) / resolution_;

      // Compute roughness (std dev of height)
      float sum_z = 0;
      for (float h : heights)
        sum_z += h;
      float mean_z = sum_z / heights.size();
      float sq_sum_z = 0;
      for (float h : heights)
        sq_sum_z += std::pow(h - mean_z, 2);
      float roughness = std::sqrt(sq_sum_z / heights.size());

      if (slope > max_slope_ || roughness > roughness_threshold_) {
        grid.data[i] = 100; // Obstacle
      } else {
        grid.data[i] = 0; // Free
      }
    }

    map_pub_->publish(grid);
    trav_pub_->publish(grid);
    RCLCPP_INFO(this->get_logger(), "Published map of size %dx%d", width,
                height);
  }

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr trav_pub_;
  double resolution_;
  std::string map_frame_id_;
  double max_slope_;
  double roughness_threshold_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PCDToGridMapNode>());
  rclcpp::shutdown();
  return 0;
}
