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
#include <utility>

#include <Eigen/Geometry>

#include "negative_obstacle_layer/core/column_point.hpp"

namespace negative_obstacle_layer
{

namespace
{

// Very small reach: the lidar axis is level and square to this azimuth
constexpr double kNoReach = 1e-12;

double AcosClamped(const double value) { return std::acos(std::clamp(value, -1.0, 1.0)); }

}  // namespace

DeadZone::DeadZone(
  const Eigen::Hyperplane<double, 3> & robot_plane, const Eigen::Vector3d & lidar_axis,
  const double min_vertical_angle, const double max_vertical_angle)
: robot_plane_(robot_plane),
  lidar_axis_(lidar_axis.normalized()),
  min_vertical_angle_sin_(std::sin(min_vertical_angle)),
  max_vertical_angle_sin_(std::sin(max_vertical_angle))
{
}

std::optional<ColumnPoint> DeadZone::StartLip(const double azimuth) const
{
  const std::optional<double> ray_angle = LowestRayAngle(azimuth);
  if (!ray_angle) {
    return std::nullopt;
  }

  const Eigen::Vector3d ray(
    std::cos(*ray_angle) * std::cos(azimuth), std::cos(*ray_angle) * std::sin(azimuth),
    std::sin(*ray_angle));
  const Eigen::ParametrizedLine<double, 3> line(Eigen::Vector3d::Zero(), ray);
  const double distance = line.intersectionParameter(robot_plane_);
  if (!std::isfinite(distance) || distance <= 0.0) {
    return std::nullopt;
  }

  const Eigen::Vector3d lip = line.pointAt(distance);
  return ColumnPoint{lip.head<2>().norm(), lip.z()};
}

std::optional<double> DeadZone::LowestRayAngle(const double azimuth) const
{
  // A ray of this azimuth goes along (cos(e) * c, sin(e)), where c is the horizontal direction
  // and e the angle above the horizontal, from -90 to 90 deg. The sine of its angle to the plane
  // across the lidar axis is cos(e) * across + sin(e) * along = reach * cos(e - axis_angle). The
  // ray is in the field of view when that sine lies between the sines of the two edges, so when
  // |e - axis_angle| lies between narrowest and widest.
  const Eigen::Vector2d direction(std::cos(azimuth), std::sin(azimuth));
  const double across = lidar_axis_.head<2>().dot(direction);
  const double along = lidar_axis_.z();
  const double reach = std::hypot(across, along);
  if (reach < kNoReach) {
    // Every ray of this azimuth lies in the plane across the axis, at angle 0
    const bool seen = min_vertical_angle_sin_ <= 0.0 && 0.0 <= max_vertical_angle_sin_;
    return seen ? std::optional<double>(-M_PI / 2.0) : std::nullopt;
  }

  const double widest = AcosClamped(min_vertical_angle_sin_ / reach);
  const double narrowest = AcosClamped(max_vertical_angle_sin_ / reach);
  if (narrowest > widest) {
    return std::nullopt;
  }

  // The field of view is a band on both sides of the axis angle; the angle repeats every turn
  const double axis_angle = std::atan2(along, across);
  std::optional<double> lowest;
  for (const double centre : {axis_angle - 2.0 * M_PI, axis_angle, axis_angle + 2.0 * M_PI}) {
    for (const auto & [from, to] :
         {std::pair(centre - widest, centre - narrowest),
          std::pair(centre + narrowest, centre + widest)}) {
      const double low = std::max(from, -M_PI / 2.0);
      const double high = std::min(to, M_PI / 2.0);
      if (low <= high && (!lowest || low < *lowest)) {
        lowest = low;
      }
    }
  }
  return lowest;
}

}  // namespace negative_obstacle_layer
