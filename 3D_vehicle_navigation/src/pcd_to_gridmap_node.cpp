#include <algorithm>
#include <grid_map_cv/grid_map_cv.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_pcl/grid_map_pcl.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <opencv2/imgproc.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class PCDToGridMapNode : public rclcpp::Node {
public:
  PCDToGridMapNode() : Node("pcd_to_gridmap_node") {
    this->declare_parameter("pcd_filename", "");
    this->declare_parameter("resolution", 0.1);
    this->declare_parameter("map_frame_id", "map");
    this->declare_parameter("max_slope_deg", 25.0); // degrees
    this->declare_parameter("min_height", -10.0);
    this->declare_parameter("max_height", 10.0);
    this->declare_parameter("smoothing_kernel_size", 3);

    pcd_filename_ = this->get_parameter("pcd_filename").as_string();
    resolution_ = this->get_parameter("resolution").as_double();
    map_frame_id_ = this->get_parameter("map_frame_id").as_string();

    grid_map_pub_ = this->create_publisher<grid_map_msgs::msg::GridMap>(
        "grid_map", rclcpp::QoS(1).transient_local());
    occupancy_grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
        "/map", rclcpp::QoS(1).transient_local());

    if (!pcd_filename_.empty()) {
      processPCD();
    } else {
      RCLCPP_WARN(this->get_logger(), "No PCD filename provided.");
    }
  }

private:
  void processPCD() {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_filename_, *cloud) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Couldn't read file %s",
                   pcd_filename_.c_str());
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Loaded %zu points from %s", cloud->size(),
                pcd_filename_.c_str());

    // Find cloud bounds
    double min_x = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double min_y = std::numeric_limits<double>::max();
    double max_y = std::numeric_limits<double>::lowest();

    for (const auto &pt : cloud->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
        continue;
      min_x = std::min(min_x, (double)pt.x);
      max_x = std::max(max_x, (double)pt.x);
      min_y = std::min(min_y, (double)pt.y);
      max_y = std::max(max_y, (double)pt.y);
    }

    double length_x = max_x - min_x + 2.0;
    double length_y = max_y - min_y + 2.0;
    grid_map::Position center((min_x + max_x) / 2.0, (min_y + max_y) / 2.0);

    grid_map::GridMap map({"elevation", "slope", "traversability"});
    map.setFrameId(map_frame_id_);
    map.setGeometry(grid_map::Length(length_x, length_y), resolution_, center);
    map.setBasicLayers({"elevation"});

    // Step 1: Accumulate points in each cell to filter outliers
    std::vector<std::vector<float>> cell_points(map.getSize().prod());
    for (const auto &pt : cloud->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
        continue;
      grid_map::Position pos(pt.x, pt.y);
      grid_map::Index index;
      if (map.getIndex(pos, index)) {
        cell_points[index(0) * map.getSize()(1) + index(1)].push_back(pt.z);
      }
    }

    // Step 2: Robust Elevation Selection (Outlier rejection)
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index index(*it);
      auto &points = cell_points[index(0) * map.getSize()(1) + index(1)];
      if (!points.empty()) {
        std::sort(points.begin(), points.end());
        // Use 90th percentile to avoid floating noise points but keeping high
        // ground
        size_t p90_idx = static_cast<size_t>(points.size() * 0.9);
        map.at("elevation", index) = points[p90_idx];
      }
    }

    // Step 3: Hole Filling (Interpolate small gaps)
    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index index(*it);
      if (!map.isValid(index, "elevation")) {
        float sum = 0;
        int count = 0;
        for (int i = -1; i <= 1; ++i) {
          for (int j = -1; j <= 1; ++j) {
            grid_map::Index n_idx = index + grid_map::Index(i, j);
            if (map.isValid(n_idx, "elevation")) {
              sum += map.at("elevation", n_idx);
              count++;
            }
          }
        }
        if (count > 0) {
          map.at("elevation", index) = sum / count;
        }
      }
    }

    // Step 4: Smoothing Filter
    int kernel_size = this->get_parameter("smoothing_kernel_size").as_int();
    if (kernel_size > 1) {
      cv::Mat elevation_mat;
      float min_val = map.get("elevation").minCoeffOfFinites();
      float max_val = map.get("elevation").maxCoeffOfFinites();
      grid_map::GridMapCvConverter::toImage<float, 1>(
          map, "elevation", CV_32FC1, min_val, max_val, elevation_mat);
      cv::GaussianBlur(elevation_mat, elevation_mat,
                       cv::Size(kernel_size, kernel_size), 0);
      grid_map::GridMapCvConverter::addLayerFromImage<float, 1>(
          elevation_mat, "elevation", map, min_val, max_val);
    }

    // Step 5: Slope and Traversability Calculation
    double max_slope_deg = this->get_parameter("max_slope_deg").as_double();
    double max_slope_tan = std::tan(max_slope_deg * M_PI / 180.0);

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index index(*it);
      float elevation = map.at("elevation", index);
      if (std::isfinite(elevation)) {
        float max_s = 0;
        for (int i = -1; i <= 1; ++i) {
          for (int j = -1; j <= 1; ++j) {
            if (i == 0 && j == 0)
              continue;
            grid_map::Index n_idx = index + grid_map::Index(i, j);
            if (map.isValid(n_idx, "elevation")) {
              float s = std::abs(elevation - map.at("elevation", n_idx)) /
                        resolution_;
              max_s = std::max(max_s, s);
            }
          }
        }
        map.at("slope", index) = max_s;
        map.at("traversability", index) = (max_s > max_slope_tan) ? 0.0 : 1.0;
      }
    }

    // Step 6: Final Clean-up and Publication
    auto grid_map_msg = grid_map::GridMapRosConverter::toMessage(map);
    grid_map_pub_->publish(std::move(grid_map_msg));

    nav_msgs::msg::OccupancyGrid occupancy_grid;
    grid_map::GridMapRosConverter::toOccupancyGrid(map, "traversability", 0.0,
                                                   1.0, occupancy_grid);
    occupancy_grid_pub_->publish(occupancy_grid);
    RCLCPP_INFO(this->get_logger(), "Optimized Grid Map published.");
  }

  std::string pcd_filename_;
  double resolution_;
  std::string map_frame_id_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
      occupancy_grid_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PCDToGridMapNode>());
  rclcpp::shutdown();
  return 0;
}
