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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_PASSABLE_GROUND_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_PASSABLE_GROUND_HPP_

#include <deque>
#include <optional>
#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Ground the robot can drive to in one column, from the start lip up to the latest point.
 *
 * Every ground point allows one step of max_step_down and then a slope of max_slope beyond it. The
 * passability floor of the column is the highest of these floors, so a steep wall sampled in small
 * steps does not walk the floor down: the step is used once, and after it the terrain has to stay
 * above the slope from the ground before the step.
 *
 * Only some points can give the highest floor beyond the lip: the ones less than
 * max_step_down / tan(max_slope) behind it, whose step still reaches past the lip, and the highest
 * slope among the older ones. They are the ground that sets the floor.
 */
class PassableGround
{
public:
  PassableGround(const ColumnPoint & start_lip, const TraversabilityLimits & limits);

  /**
   * @brief Adds a ground point further from the sensor than the lip; it becomes the new lip.
   */
  void Add(const ColumnPoint & ground);

  /**
   * @brief Starts over from a point that the robot cannot be shown to reach, e.g. one in the shadow
   * of a positive obstacle. The ground before it no longer sets the floor.
   */
  void RestartFrom(const ColumnPoint & lip);

  /**
   * @brief Last ground point, where the drop evidence starts.
   */
  const ColumnPoint & Lip() const;

  /**
   * @brief Points whose floors can be the highest beyond the lip.
   */
  std::vector<ColumnPoint> FloorSettingGround() const;

private:
  const double max_slope_tan_;
  const double step_reach_;  // How far behind the lip a step still matters [m]
  std::deque<ColumnPoint> recent_;
  std::optional<ColumnPoint> highest_older_slope_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_PASSABLE_GROUND_HPP_
