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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DEAD_ZONE_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DEAD_ZONE_HPP_

#include <optional>

#include <Eigen/Geometry>

#include "negative_obstacle_layer/core/column_point.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Strip of ground around the robot that the lidar cannot see, because no ray points that
 * steeply down.
 *
 * Its edge is the start lip of each column. The robot stands on the ground, so the ground is
 * assumed to go on along the robot plane up to the edge. A drop right behind the edge is then
 * tested like any other.
 *
 * All vectors are in the levelled frame of one cloud, with the lidar at the origin.
 */
class DeadZone
{
public:
  /**
   * @param robot_plane Plane the robot stands on, from GravityAligner::RobotPlane().
   * @param lidar_axis Up axis of the lidar, from GravityAligner::LidarAxis().
   * @param min_vertical_angle Lower edge of the vertical field of view of the lidar, measured in
   * its own frame from the plane across its up axis [rad], negative below it.
   * @param max_vertical_angle Upper edge of the vertical field of view, measured the same way
   * [rad]. On a lidar mounted upside down, as on the Panther, this edge looks down.
   */
  DeadZone(
    const Eigen::Hyperplane<double, 3> & robot_plane, const Eigen::Vector3d & lidar_axis,
    double min_vertical_angle, double max_vertical_angle);

  /**
   * @brief Finds the start lip of a column: where the steepest ray of the lidar in its azimuth
   * meets the robot plane, at the edge of the dead zone.
   * @param azimuth Direction of a column in the costmap axes [rad].
   * @return Start lip of the column, or nothing when no ray in this azimuth reaches the robot
   * plane, e.g. behind a lidar tilted forward.
   */
  std::optional<ColumnPoint> StartLip(double azimuth) const;

private:
  /**
   * @return Angle above the horizontal of the lowest ray of the field of view in this azimuth
   * [rad], or nothing when no ray of the field of view has this azimuth.
   */
  std::optional<double> LowestRayAngle(double azimuth) const;

  const Eigen::Hyperplane<double, 3> robot_plane_;
  const Eigen::Vector3d lidar_axis_;
  const double min_vertical_angle_sin_;
  const double max_vertical_angle_sin_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DEAD_ZONE_HPP_
