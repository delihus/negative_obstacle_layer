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

#ifndef NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_CAST_RAYS_HPP_
#define NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_CAST_RAYS_HPP_

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"

// Casts the rays of one column at a terrain profile and returns the hits sorted by distance, in
// the lidar frame (rho ahead, z up from the lidar). The terrain is given as height above the
// ground under the robot over the distance from the lidar. Rays go down from steepest_deg to
// shallowest_deg every spacing_deg, and ranges are exact. A ray that never meets the terrain
// within max_reach gives no hit.
inline std::vector<negative_obstacle_layer::ColumnPoint> CastRays(
  const std::function<double(double)> & terrain_height, const double lidar_height,
  const double steepest_deg, const double shallowest_deg, const double spacing_deg,
  const double max_reach)
{
  constexpr double kMarchStep = 0.002;
  std::vector<negative_obstacle_layer::ColumnPoint> hits;
  for (double angle = steepest_deg; angle >= shallowest_deg - 1e-9; angle -= spacing_deg) {
    const double slope = std::tan(angle * M_PI / 180.0);
    for (double rho = kMarchStep; rho < max_reach; rho += kMarchStep) {
      const double z = lidar_height - rho * slope;
      if (z <= terrain_height(rho)) {
        hits.push_back(negative_obstacle_layer::ColumnPoint{rho, z - lidar_height});
        break;
      }
    }
  }
  std::sort(hits.begin(), hits.end(), [](const auto & a, const auto & b) { return a.rho < b.rho; });
  return hits;
}

#endif  // NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_CAST_RAYS_HPP_
