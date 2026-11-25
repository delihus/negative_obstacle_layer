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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_TRAVERSABILITY_LIMITS_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_TRAVERSABILITY_LIMITS_HPP_

namespace negative_obstacle_layer
{

/**
 * @brief What the robot can still drive down, taken from its design with payload.
 */
struct TraversabilityLimits
{
  double max_step_down;  // Highest step down the robot drives over [m]
  double max_slope;      // Steepest slope the robot drives down, from the horizontal [rad]
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_TRAVERSABILITY_LIMITS_HPP_
