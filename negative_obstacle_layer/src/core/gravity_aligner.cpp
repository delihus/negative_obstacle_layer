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

#include "negative_obstacle_layer/core/gravity_aligner.hpp"

#include <cmath>

#include <Eigen/Geometry>

namespace negative_obstacle_layer
{

namespace
{

Eigen::Matrix3d FromHeading(const double heading)
{
  return Eigen::AngleAxisd(heading, Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

// A rotation is heading * pitch * roll (yaw-pitch-roll, as tf2::Matrix3x3::getRPY reads it).
// Turning it back by its heading leaves only the tilt against gravity.
Eigen::Matrix3d WithoutHeading(const Eigen::Matrix3d & rotation)
{
  const double heading = std::atan2(rotation(1, 0), rotation(0, 0));
  return FromHeading(-heading) * rotation;
}

// From the robot base frame to the levelled frame: the tilt from the IMU, then the heading
Eigen::Matrix3d Levelling(const Eigen::Quaterniond & base_in_gravity, const double base_heading)
{
  return FromHeading(base_heading) *
         WithoutHeading(base_in_gravity.normalized().toRotationMatrix());
}

}  // namespace

GravityAligner::GravityAligner(
  const Eigen::Isometry3d & sensor_in_base, const Eigen::Quaterniond & base_in_gravity,
  const double base_heading)
: GravityAligner(Levelling(base_in_gravity, base_heading), sensor_in_base)
{
}

GravityAligner::GravityAligner(
  const Eigen::Matrix3d & levelling, const Eigen::Isometry3d & sensor_in_base)
: levelling_(levelling),
  rotation_(levelling * sensor_in_base.linear()),
  sensor_position_(levelling * sensor_in_base.translation())
{
}

Eigen::Hyperplane<double, 3> GravityAligner::RobotPlane(
  const Eigen::Vector3d & footprint_in_base) const
{
  return Eigen::Hyperplane<double, 3>(
    levelling_.col(2), levelling_ * footprint_in_base - sensor_position_);
}

Eigen::Vector3d GravityAligner::Align(const Eigen::Vector3d & point) const
{
  return rotation_ * point;
}

}  // namespace negative_obstacle_layer
