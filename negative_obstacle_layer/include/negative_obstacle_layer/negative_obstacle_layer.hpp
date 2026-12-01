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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"

#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"
#include "negative_obstacle_layer/core/gravity_aligner.hpp"
#include "negative_obstacle_layer/negative_obstacle_layer_parameters.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Nav2 costmap layer that marks drops (holes, ditches, drop-offs) seen by a 3D lidar as
 * LETHAL, with a margin of drop_margin around them.
 *
 * The point cloud callback does the heavy work: gravity alignment, DropDetector and fusing into a
 * DropGrid of the size and position of the costmap. The costmap update only moves the grid with
 * the rolling window and copies the drop cells. Cells the layer knows nothing about are left as
 * they are, so other layers decide them.
 *
 * With clear_footprint, the cells under the robot footprint are passable: the robot stands on them.
 * The layer marks them so in its grid and never writes LETHAL there, also not from the margin of a
 * drop next to the robot. Close to an edge, drops start at the edge of the lidar dead zone, which
 * moves with the robot; without this the margin and the inflation reached under the robot and the
 * controller saw the robot itself in collision.
 */
class NegativeObstacleLayer : public nav2_costmap_2d::Layer
{
public:
  NegativeObstacleLayer() = default;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override { return false; }
  void matchSize() override;

  void updateBounds(
    double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y,
    double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j) override;

private:
  void OnPointCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud);
  void OnImu(const sensor_msgs::msg::Imu::ConstSharedPtr & imu);

  // Rotation to gravity for one point cloud and the base position at its time stamp
  std::optional<GravityAligner> AlignerFor(
    const sensor_msgs::msg::PointCloud2 & cloud, Eigen::Vector2d & base_position,
    Eigen::Vector3d & footprint_in_base);

  void RefreshParams();
  void MakeGrid();

  rclcpp::Logger logger_{rclcpp::get_logger("negative_obstacle_layer")};
  rclcpp::Clock::SharedPtr clock_;

  std::shared_ptr<ParamListener> param_listener_;
  Params params_;
  std::string global_frame_;
  std::string robot_base_frame_;
  double drop_margin_ = 0.0;
  bool clear_footprint_ = true;
  std::vector<Eigen::Vector2d> footprint_;  // Robot footprint in the costmap frame, this update

  std::mutex mutex_;  // Guards the grid, the detector and the IMU between callbacks and updates
  std::unique_ptr<DropDetector> detector_;
  std::unique_ptr<DropGrid> grid_;
  sensor_msgs::msg::Imu::ConstSharedPtr latest_imu_;
  std::optional<Eigen::Vector2d> last_base_position_;
  double distance_driven_ = 0.0;
  std::optional<rclcpp::Time> last_cloud_time_;
  std::vector<Eigen::Array2i> margin_offsets_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    evidence_publisher_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_HPP_
