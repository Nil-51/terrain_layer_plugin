#ifndef TERRAIN_COSTMAP_LAYER__TERRAIN_LAYER_HPP_
#define TERRAIN_COSTMAP_LAYER__TERRAIN_LAYER_HPP_

#include <memory>
#include <string>
#include <vector>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"

namespace terrain_costmap_layer
{

class TerrainLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  TerrainLayer() = default;

  void onInitialize() override;

  void updateBounds(
    double robot_x,
    double robot_y,
    double robot_yaw,
    double * min_x,
    double * min_y,
    double * max_x,
    double * max_y) override;

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i,
    int min_j,
    int max_i,
    int max_j) override;

  void reset() override;

  bool isClearable() override
  {
    return true;
  }

private:
  void costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr subscription_;

  std::mutex mutex_;

  nav_msgs::msg::OccupancyGrid::SharedPtr terrain_map_;

  bool map_received_{false};
};

}  // namespace terrain_costmap_layer

#endif  // TERRAIN_COSTMAP_LAYER__TERRAIN_LAYER_HPP_