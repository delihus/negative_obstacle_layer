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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_FOOTPRINT_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_FOOTPRINT_HPP_

#include <vector>

#include <Eigen/Core>

namespace negative_obstacle_layer
{

/**
 * @brief Whether a point lies inside the robot footprint, a polygon in the same frame.
 * @param footprint Corners of the polygon in order, without repeating the first one [m].
 * @param point Point to check [m]. A point exactly on an edge may come out either way.
 * @return False for a polygon with fewer than three corners.
 */
bool InsideFootprint(const std::vector<Eigen::Vector2d> & footprint, const Eigen::Vector2d & point);

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_FOOTPRINT_HPP_
