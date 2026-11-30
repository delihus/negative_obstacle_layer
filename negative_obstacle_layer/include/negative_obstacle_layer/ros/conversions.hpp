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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_ROS_CONVERSIONS_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_ROS_CONVERSIONS_HPP_

#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/header.hpp"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"

namespace negative_obstacle_layer
{

// Values of the drop map, as in nav_msgs/OccupancyGrid
constexpr int8_t kDropCell = 100;
constexpr int8_t kNoDropCell = 0;
constexpr int8_t kUnknownCell = -1;

/**
 * @brief Reads x, y and z of every point with finite coordinates. Other fields, e.g. intensity or
 * ring from the Livox driver, are skipped, and so are points without a return (NaN).
 */
std::vector<Eigen::Vector3d> ToPoints(const sensor_msgs::msg::PointCloud2 & cloud);

/**
 * @brief Turns the IMU orientation into the orientation of the robot base.
 * @param imu_orientation Orientation of the IMU against gravity, from sensor_msgs/Imu.
 * @param imu_in_base Pose of the IMU in the robot base frame, from TF.
 */
Eigen::Quaterniond BaseInGravity(
  const geometry_msgs::msg::Quaternion & imu_orientation, const Eigen::Isometry3d & imu_in_base);

/**
 * @return Heading of the robot base in the costmap frame [rad], from its pose in TF.
 */
double Heading(const Eigen::Isometry3d & base_in_costmap);

/**
 * @brief The grid as a map: 100 drop, 0 seen and no drop, -1 unknown.
 */
nav_msgs::msg::OccupancyGrid ToDropMap(const DropGrid & grid, const std_msgs::msg::Header & header);

/**
 * @brief The drop score of every known cell scaled from the lowest to the highest score into
 * 0 to 100; unknown cells are -1.
 */
nav_msgs::msg::OccupancyGrid ToDropScoreMap(
  const DropGrid & grid, const std_msgs::msg::Header & header);

/**
 * @brief Positions on the ground of the costmap frame (z = 0) as a point cloud with x, y and z.
 */
sensor_msgs::msg::PointCloud2 ToPointCloud(
  const std::vector<Eigen::Vector2d> & positions, const std_msgs::msg::Header & header);

/**
 * @brief Points every spacing along each evidence segment, both ends included, to show the
 * evidence as a point cloud.
 */
std::vector<Eigen::Vector2d> PointsAlong(
  const std::vector<EvidenceSegment> & segments, double spacing);

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_ROS_CONVERSIONS_HPP_
