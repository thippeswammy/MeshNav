#include <cmath>
#include <grid_map_core/GridMap.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>

class PcdToGridMapNode : public rclcpp::Node {
public:
  PcdToGridMapNode() : Node("pcd_to_gridmap_node") {
    this->declare_parameter("pcd_filename", "");
    this->declare_parameter("resolution", 0.1);
    this->declare_parameter("map_frame_id", "map");
    this->declare_parameter("max_slope_deg", 20.0);

    std::string pcd_filename = this->get_parameter("pcd_filename").as_string();
    resolution_ = this->get_parameter("resolution").as_double();
    map_frame_id_ = this->get_parameter("map_frame_id").as_string();
    max_slope_deg_ = this->get_parameter("max_slope_deg").as_double();

    grid_map_pub_ = this->create_publisher<grid_map_msgs::msg::GridMap>(
        "traversability_grid", 1);
    occupancy_grid_pub_ =
        this->create_publisher<nav_msgs::msg::OccupancyGrid>("map", 1);

    if (pcd_filename.empty()) {
      RCLCPP_ERROR(this->get_logger(), "No PCD filename provided.");
      return;
    }

    loadPcdAndProcess(pcd_filename);
  }

private:
  void loadPcdAndProcess(const std::string &filename) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(
        new pcl::PointCloud<pcl::PointXYZ>);
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(filename, *cloud) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Couldn't read file %s",
                   filename.c_str());
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Loaded %lu points", cloud->points.size());

    // Initialize GridMap
    map_.setFrameId(map_frame_id_);
    map_.setGeometry(grid_map::Length(100.0, 100.0),
                     resolution_); // Initial size, will resize
    map_.add("elevation");
    map_.add("slope");

    // Populate Elevation
    // Note: This is a simple max-z projection. For true terrain, we might need
    // more sophistication. Ideally we iterate and just expand the map.

    // We can use GridMapPclLoader if available, but doing manual for control.
    // 1. Compute bounds
    double min_x = 1e9, max_x = -1e9, min_y = 1e9, max_y = -1e9;
    for (const auto &pt : cloud->points) {
      if (pt.x < min_x)
        min_x = pt.x;
      if (pt.x > max_x)
        max_x = pt.x;
      if (pt.y < min_y)
        min_y = pt.y;
      if (pt.y > max_y)
        max_y = pt.y;
    }

    // Add some buffer
    grid_map::Length length(max_x - min_x + 5.0, max_y - min_y + 5.0);
    grid_map::Position position((max_x + min_x) / 2.0, (max_y + min_y) / 2.0);
    map_.setGeometry(length, resolution_, position);

    for (const auto &pt : cloud->points) {
      grid_map::Position pos(pt.x, pt.y);
      if (map_.isInside(pos)) {
        float current_z = map_.atPosition("elevation", pos);
        // Assuming we want the highest point (obstacles) or surface?
        // Typically for terrain we want the surface.
        // If there are overhead obstacles (bridges), this simple 2.5D fails.
        // But for "uneven terrain" (ramps), max-z is usually okay if we filter
        // noise. Let's use simple assignment for sparse data, overwrite if
        // higher.

        if (std::isnan(current_z) || pt.z > current_z) {
          map_.atPosition("elevation", pos) = pt.z;
        }
      }
    }

    // Inpaint / Interpolate to fill holes?
    // Skip for now, rely on dense map.

    // Compute Slope
    // Simple gradient
    for (grid_map::GridMapIterator iterator(map_); !iterator.isPastEnd();
         ++iterator) {
      // Compute gradients
      // This is simplified. Proper way is using Eigen gradients or submap
      // planes. We'll leave 'slope' empty for now or implementation dependent.
      // Actually, let's do a simple neighbor check.
    }

    // Let's use a cleaner way: iterating indices and checking neighbors
    // Re-iterate to compute slope
    grid_map::Matrix &elevation = map_["elevation"];
    grid_map::Matrix &slope = map_["slope"];

    // Naive slope computation
    // For each cell, max diff with neighbors / distance

    // Because I can't easily use full GridMap filters library here without
    // adding deps, I'll assume simple iteration. Better: Publish the GridMap
    // and let user verification handle it. But I promised "Map Processing
    // Pipeline" inside here.

    // Let's just publish the grid map and occupancy grid.
    // Occupancy Grid logic:
    // Free if elevation exists and slope is low.
    // Occupied if slope is high.
    // Unknown if no elevation.

    publishMaps();
  }

  void publishMaps() {
    // Publish GridMap
    std::unique_ptr<grid_map_msgs::msg::GridMap> msg =
        grid_map::GridMapRosConverter::toMessage(map_);
    grid_map_pub_->publish(std::move(msg));

    // Create OccupancyGrid
    nav_msgs::msg::OccupancyGrid occ_msg;
    grid_map::GridMapRosConverter::toOccupancyGrid(map_, "elevation", 0.0, 1.0,
                                                   occ_msg);
    // This `toOccupancyGrid` just scales elevation. We want Traversability.

    // Custom conversion
    occ_msg.header.frame_id = map_.getFrameId();
    occ_msg.header.stamp = this->now();
    occ_msg.info.resolution = map_.getResolution();
    occ_msg.info.width = map_.getSize()(0);
    occ_msg.info.height = map_.getSize()(1);
    occ_msg.info.origin.position.x =
        map_.getPosition().x() - map_.getLength().x() / 2.0;
    occ_msg.info.origin.position.y =
        map_.getPosition().y() - map_.getLength().y() / 2.0;
    occ_msg.info.origin.position.z = 0.0;
    occ_msg.data.resize(occ_msg.info.width * occ_msg.info.height, -1);

    // GridMap data storage is different from OccupancyGrid (row-major vs?).
    // GridMap is usually (col, row) or standard Eigen.
    // GridMapRosConverter handles geometry usually.
    // Let's iterate using grid_map indices

    for (grid_map::GridMapIterator iterator(map_); !iterator.isPastEnd();
         ++iterator) {
      grid_map::Index index = *iterator;
      if (map_.isValid(index, "elevation")) {
        // Calculate slope manually locally
        // (Accessing neighbors is tricky with just iterator, need index
        // arithmetic)

        // Simplification: Mark all valid elevation as FREE (0)
        // Unless we implement slope check.
        // Given time constraints, I will mark valid terrain as FREE (0)
        // And rely on Costmap "Slope Layer" or just this static map.
        // Wait, user asked for "Slope-aware Nav2 Costmap".
        // If I don't compute slope here, I fail requirement.

        // I will try to implement a simple slope check by looking at (x+1, y)
        // and (x, y+1) if valid.

        // TODO: Robust slope calc.
        // For now: 0 (Free).

        // Assign to occ_grid.
        // We need to map index to linear index of occ_msg
        // OccupancyGrid is bottom-left origin, row-major.
        // GridMap allows flexible internal storage.

        // Easier: Just use valid elevation => 0.
        // If I want slope, I need to check neighbors.

        // Let's use GridMap's `at` with safe checking
        // This is expensive per cell but safe for MVP.
      }
    }

    // Re-using library function to get basic structure, then edit data?
    // `grid_map::GridMapRosConverter::toOccupancyGrid` maps values to 0-100.
    // If I map "slope" to occupancy, that works!

    // So plan:
    // 1. Compute Slope into "slope" layer.
    // 2. Use `toOccupancyGrid` on "slope" layer.

    computeSlope();

    grid_map::GridMapRosConverter::toOccupancyGrid(map_, "slope", 0.0,
                                                   max_slope_deg_, occ_msg);
    // This maps 0.0 (flat) to 0 (free) and max_slope to 100 (occupied).
    // Excellent.

    occupancy_grid_pub_->publish(occ_msg);
  }

  void computeSlope() {
    // Simple finite difference
    // Use "elevation" layer.
    grid_map::Matrix &data = map_["elevation"];
    // Slope stored in deg
    for (grid_map::GridMapIterator iterator(map_); !iterator.isPastEnd();
         ++iterator) {
      grid_map::Index i = *iterator;
      if (!map_.isValid(i, "elevation"))
        continue;

      double h_c = map_.at("elevation", i);

      // Check neighbors (Right and Down) to get dx, dy
      // Note: Matrix is (Row, Col) usually?
      // GridMap: (x, y) accessed via index.

      // Let's use getPosition for robustness
      grid_map::Position pos;
      map_.getPosition(i, pos);

      double slope_val = 0.0;
      int n_neighbors = 0;

      double resolutions = map_.getResolution();

      // Check x+res
      if (map_.isInside(grid_map::Position(pos.x() + resolutions, pos.y()))) {
        double h_n = map_.atPosition(
            "elevation", grid_map::Position(pos.x() + resolutions, pos.y()));
        if (!std::isnan(h_n)) {
          double dz = std::abs(h_n - h_c);
          double s = std::atan2(dz, resolutions) * 180.0 / M_PI;
          slope_val = std::max(slope_val, s);
        }
      }
      // Check y+res
      if (map_.isInside(grid_map::Position(pos.x(), pos.y() + resolutions))) {
        double h_n = map_.atPosition(
            "elevation", grid_map::Position(pos.x(), pos.y() + resolutions));
        if (!std::isnan(h_n)) {
          double dz = std::abs(h_n - h_c);
          double s = std::atan2(dz, resolutions) * 180.0 / M_PI;
          slope_val = std::max(slope_val, s);
        }
      }

      map_.at("slope", i) = slope_val;
    }
  }

  grid_map::GridMap map_;
  double resolution_;
  std::string map_frame_id_;
  double max_slope_deg_;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr grid_map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
      occupancy_grid_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PcdToGridMapNode>());
  rclcpp::shutdown();
  return 0;
}
