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

#include "negative_obstacle_layer/core/dead_zone.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include <Eigen/Geometry>

#include "negative_obstacle_layer/core/column_point.hpp"

namespace negative_obstacle_layer
{

DeadZone::DeadZone(
  const Eigen::Hyperplane<double, 3> & robot_plane, const Eigen::Vector3d & lidar_axis,
  const double min_vertical_angle)
: robot_plane_(robot_plane),
  lidar_axis_(lidar_axis.normalized()),
  min_vertical_angle_sin_(std::sin(min_vertical_angle))
{
}

std::optional<ColumnPoint> DeadZone::StartLip(const double azimuth) const
{
  // A ray of this azimuth goes along (cos(e) * c, sin(e)), where c is the horizontal direction
  // and e the angle above the horizontal. It is in the field of view when
  //   cos(e) * across + sin(e) * along >= sin(min_vertical_angle),
  // which is reach * cos(e - axis_angle) >= sin(min_vertical_angle).
  const Eigen::Vector2d direction(std::cos(azimuth), std::sin(azimuth));
  const double across = lidar_axis_.head<2>().dot(direction);
  const double along = lidar_axis_.z();
  const double reach = std::hypot(across, along);
  const double ratio = min_vertical_angle_sin_ / reach;
  if (ratio > 1.0) {
    return std::nullopt;
  }

  const double axis_angle = std::atan2(along, across);
  const double lowest = ratio <= -1.0 ? -M_PI / 2.0 : axis_angle - std::acos(ratio);
  const double ray_angle = std::max(-M_PI / 2.0, lowest);

  const Eigen::Vector3d ray(
    std::cos(ray_angle) * direction.x(), std::cos(ray_angle) * direction.y(), std::sin(ray_angle));
  const Eigen::ParametrizedLine<double, 3> line(Eigen::Vector3d::Zero(), ray);
  const double distance = line.intersectionParameter(robot_plane_);
  if (!std::isfinite(distance) || distance <= 0.0) {
    return std::nullopt;
  }

  const Eigen::Vector3d edge = line.pointAt(distance);
  return ColumnPoint{edge.head<2>().norm(), edge.z()};
}

}  // namespace negative_obstacle_layer
