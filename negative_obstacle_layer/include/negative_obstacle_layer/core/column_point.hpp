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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_POINT_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_POINT_HPP_

namespace negative_obstacle_layer
{

/**
 * @brief Point in the vertical plane of one azimuth column. The frame is aligned with gravity and
 * has the sensor at its origin.
 */
struct ColumnPoint
{
  double rho;  // Horizontal distance from the sensor [m]
  double z;    // Height relative to the sensor, negative below it [m]
};

/**
 * @brief Moves a point along its ray from the sensor.
 * @param point Point to move.
 * @param distance Distance along the ray [m], positive away from the sensor. The point never
 * passes the sensor.
 * @return Moved point.
 */
ColumnPoint MoveAlongRay(const ColumnPoint & point, double distance);

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_POINT_HPP_
