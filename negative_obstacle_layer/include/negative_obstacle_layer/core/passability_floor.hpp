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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_PASSABILITY_FLOOR_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_PASSABILITY_FLOOR_HPP_

#include <optional>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Passability floor beyond a lip: the lowest terrain the robot can still drive (hypothesis
 * H1 in the method description). It is a step down of max_step_down right after the lip, then a
 * slope of max_slope. Ground below the floor is a drop.
 */
class PassabilityFloor
{
public:
  PassabilityFloor(const ColumnPoint & lip, const TraversabilityLimits & limits);

  /**
   * @brief Height of the floor beyond the lip.
   * @param rho Horizontal distance from the sensor, larger than the lip distance [m].
   * @return Height relative to the sensor [m].
   */
  double HeightAt(double rho) const;

  /**
   * @brief Finds where a ray from the sensor goes below the floor.
   * @param ray_slope Tangent of the ray angle below the horizontal.
   * @return Horizontal distance of the descent point [m], or nothing when the ray never goes below
   * the floor because it is not steeper than the slope.
   */
  std::optional<double> DescentDistance(double ray_slope) const;

private:
  const ColumnPoint lip_;
  const double max_step_down_;
  const double slope_tan_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_PASSABILITY_FLOOR_HPP_
