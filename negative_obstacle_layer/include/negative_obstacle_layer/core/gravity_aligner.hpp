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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_GRAVITY_ALIGNER_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_GRAVITY_ALIGNER_HPP_

#include <Eigen/Geometry>

namespace negative_obstacle_layer
{

/**
 * @brief Turns lidar points into the levelled frame of one cloud: z up against gravity, x and y
 * parallel to the costmap axes. Only rotates; the sensor stays at the origin.
 *
 * The rotation has three parts, applied to a point in this order:
 * 1. The mount of the lidar on the robot base, e.g. a wedge that tilts it down.
 * 2. The roll and pitch of the base against gravity, from the IMU. The heading of the IMU drifts,
 *    so it is dropped.
 * 3. The heading of the base in the costmap frame, from odometry. HONP localization is planar, so
 *    odometry gives only this heading and no roll or pitch.
 */
class GravityAligner
{
public:
  /**
   * @param sensor_in_base Orientation of the lidar in the robot base frame.
   * @param base_in_gravity Orientation of the robot base in any frame with z up against gravity,
   * e.g. the IMU orientation turned into the base frame. Its heading is ignored. It does not have
   * to be normalized, but it must not be zero.
   * @param base_heading Heading of the robot base in the costmap frame [rad].
   */
  GravityAligner(
    const Eigen::Quaterniond & sensor_in_base, const Eigen::Quaterniond & base_in_gravity,
    double base_heading);

  /**
   * @param point Point in the lidar frame, as the driver gives it [m].
   */
  Eigen::Vector3d Align(const Eigen::Vector3d & point) const;

private:
  Eigen::Matrix3d rotation_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_GRAVITY_ALIGNER_HPP_
