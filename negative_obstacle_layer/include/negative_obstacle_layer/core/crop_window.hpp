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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_CROP_WINDOW_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_CROP_WINDOW_HPP_

#include "negative_obstacle_layer/core/cloud_point.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Area of the local costmap, given relative to the sensor in the costmap axes. Only points
 * above this area are processed, so the cost of a frame does not grow with the lidar range.
 *
 * The window must contain the sensor. Then it cuts every azimuth column only near its far end.
 * Missing points there do not create evidence, because the ray test checks each ray against the
 * terrain, not the gaps between points. A drop whose ray ends beyond the window edge is not seen,
 * which is fine as long as the window reaches past the distance at which drops have to be
 * confirmed.
 */
struct CropWindow
{
  double min_x;  // [m]
  double max_x;  // [m]
  double min_y;  // [m]
  double max_y;  // [m]

  /**
   * @brief Checks whether a point lies above the window, at any height. The edges belong to the
   * window. A point with a NaN coordinate is never inside.
   */
  bool Contains(const CloudPoint & point) const;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_CROP_WINDOW_HPP_
