// Copyright 2026 Husarion S.A.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_NODE_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_NODE_HPP_

#include <cstddef>
#include <memory>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "rclcpp/rclcpp.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"
#include "negative_obstacle_layer/core/gravity_aligner.hpp"
#include "negative_obstacle_layer/negative_obstacle_layer_parameters.hpp"
#include "negative_obstacle_layer/negative_obstacle_node_parameters.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Standalone node with the same core as the Nav2 layer, for development on recordings.
 *
 * Every point cloud goes through DropDetector into a DropGrid that moves with the robot. A timer
 * publishes the grid as ~/costmap (100 drop, 0 no drop, -1 unknown) and ~/drop_score. With
 * publish_debug it also publishes the ground and evidence of the latest point cloud.
 */
class NegativeObstacleNode : public rclcpp::Node
{
  /**
   * @brief Time spent on one point cloud in the callback, by stage [ms].
   */
  struct CloudTiming
  {
    std::size_t points;
    double transforms;  // TF lookups and GravityAligner
    double conversion;  // PointCloud2 to points
    double detection;   // DropDetector::Detect
    double grid;        // DropGrid::MoveTo and Fuse
    double debug;       // Debug point clouds
    double total;
  };

public:
  explicit NegativeObstacleNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void OnImu(const sensor_msgs::msg::Imu::ConstSharedPtr & imu);
  void OnPointCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud);
  void PublishMaps();

  /**
   * @brief Logs the mean, 95th percentile and maximum of the callback time every kTimingWindow
   * point clouds.
   */
  void ReportTiming(const CloudTiming & timing);

  /**
   * @brief Takes changed slider values; the grid keeps what it knows.
   */
  void RefreshParams();

  /**
   * @brief Looks up the TF needed for one point cloud and builds its GravityAligner.
   * @return Nothing when a transform is missing; the point cloud is then skipped.
   */
  std::optional<GravityAligner> AlignerFor(
    const sensor_msgs::msg::PointCloud2 & cloud, Eigen::Vector2d & base_position,
    Eigen::Vector3d & footprint_in_base);

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;
  std::shared_ptr<negative_obstacle_node::ParamListener> node_param_listener_;
  negative_obstacle_node::Params node_params_;

  std::unique_ptr<DropDetector> detector_;
  std::unique_ptr<DropGrid> grid_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  sensor_msgs::msg::Imu::ConstSharedPtr latest_imu_;
  std::optional<Eigen::Vector2d> last_base_position_;
  double distance_driven_ = 0.0;
  std::optional<rclcpp::Time> last_cloud_time_;
  std::vector<CloudTiming> timings_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_publisher_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr drop_score_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr evidence_publisher_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_NODE_HPP_
