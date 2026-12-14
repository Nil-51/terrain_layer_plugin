#include "terrain_costmap_layer/terrain_layer.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <functional>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"

namespace terrain_costmap_layer
{

void TerrainLayer::onInitialize()
{
  auto node = node_.lock();

  if (!node) {
    throw std::runtime_error("Failed to lock lifecycle node");
  }
  //初始化图层自己的内部代价地图
  matchSize();

  //未接收到地形数据的区域保持未知
  setDefaultValue(nav2_costmap_2d::NO_INFORMATION);
  resetMaps();

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter(
    "topic",
    rclcpp::ParameterValue("/terrain_costmap"));

  node->get_parameter(name_ + ".enabled", enabled_);

  std::string topic;
  node->get_parameter(name_ + ".topic", topic);

  subscription_ =
    node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    topic,
    rclcpp::QoS(10),
    std::bind(
      &TerrainLayer::costmapCallback,
      this,
      std::placeholders::_1));

  current_ = false;

  RCLCPP_INFO(
    node->get_logger(),
    "TerrainLayer initialized, topic: %s",
    topic.c_str());
}


void TerrainLayer::costmapCallback(
  const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  //检查地形地图与Nav2主代价地图的坐标系是否一致
  const std::string global_frame =
    layered_costmap_->getGlobalFrameID();

  if (msg->header.frame_id != global_frame) {
    RCLCPP_WARN(
      node_.lock()->get_logger(),
      "Terrain map frame mismatch: received [%s], expected [%s].",
      msg->header.frame_id.c_str(),
      global_frame.c_str());
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);

  terrain_map_ = msg;
  map_received_ = true;

  current_ = true;
}


void TerrainLayer::updateBounds(
  double robot_x,
  double robot_y,
  double robot_yaw,
  double * min_x,
  double * min_y,
  double * max_x,
  double * max_y)
{
  (void)robot_x;
  (void)robot_y;
  (void)robot_yaw;

  if (!enabled_) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);

  //获取Nav2主代价地图
  auto * master = layered_costmap_->getCostmap();

  //同步内部地形地图的原点
  updateOrigin(master->getOriginX(), master->getOriginY());

  //使用内部地形地图的实际范围
  *min_x = std::min(*min_x, getOriginX());
  *min_y = std::min(*min_y, getOriginY());

  *max_x = std::max(*max_x, getOriginX() + getSizeInMetersX());

  *max_y = std::max(*max_y, getOriginY() + getSizeInMetersY());
}

void TerrainLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i,
  int min_j,
  int max_i,
  int max_j)
{
  if (!enabled_) {
    return;
  }

  nav_msgs::msg::OccupancyGrid::SharedPtr map;

  {
    std::lock_guard<std::mutex> lock(mutex_);

    if (!map_received_ || !terrain_map_) {
      return;
    }

    map = terrain_map_;
  }

  const auto & info = map->info;

  if (info.resolution <= 0.0 ||
      info.width == 0 ||
      info.height == 0 ||
      map->data.size() < static_cast<size_t>(info.width) * info.height)
  {
    return;
  }

  //清空地形层自己的内部地图，避免旧地形代价残留
  resetMaps();

  for (unsigned int j = 0; j < getSizeInCellsY(); ++j) {
    for (unsigned int i = 0; i < getSizeInCellsX(); ++i) {

      double world_x;
      double world_y;

      mapToWorld(i, j, world_x, world_y);

      const int terrain_i = static_cast<int>(
        std::floor(
          (world_x - info.origin.position.x) /
          info.resolution));

      const int terrain_j = static_cast<int>(
        std::floor(
          (world_y - info.origin.position.y) /
          info.resolution));

      if (terrain_i < 0 ||
          terrain_j < 0 ||
          terrain_i >= static_cast<int>(info.width) ||
          terrain_j >= static_cast<int>(info.height))
      {
        continue;
      }

      const size_t index =
        static_cast<size_t>(terrain_j) * info.width +
        static_cast<size_t>(terrain_i);

      const int8_t terrain_value = map->data[index];

      //未知地形不参与融合
      if (terrain_value < 0) {
        continue;
      }

      unsigned char terrain_cost;

      if (terrain_value == 0) {
        terrain_cost = nav2_costmap_2d::FREE_SPACE;
      } else if (terrain_value >= 100) {
        terrain_cost = nav2_costmap_2d::LETHAL_OBSTACLE;
      } else {
        terrain_cost = static_cast<unsigned char>(
          std::clamp(
            static_cast<int>(
              std::round(terrain_value * 252.0 / 99.0)),
            1,
            252));
      }

      //只写入地形层自己的内部地图
      setCost(i, j, terrain_cost);
    }
  }

  //使用 Nav2 标准最大值融合方式
  updateWithMax(
    master_grid,
    min_i,
    min_j,
    max_i,
    max_j);
}


void TerrainLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);

  //清空地形图层自己的内部代价地图
  resetMaps();

  terrain_map_.reset();

  map_received_ = false;

  current_ = false;
}

}  // namespace terrain_costmap_layer