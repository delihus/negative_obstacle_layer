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

#include "negative_obstacle_layer/core/footprint.hpp"

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace negative_obstacle_layer
{

bool InsideFootprint(const std::vector<Eigen::Vector2d> & footprint, const Eigen::Vector2d & point)
{
  if (footprint.size() < 3) {
    return false;
  }
  // Even-odd rule: a ray from the point along +x crosses the edges an odd number of times
  bool inside = false;
  for (std::size_t i = 0, j = footprint.size() - 1; i < footprint.size(); j = i++) {
    const Eigen::Vector2d & a = footprint[i];
    const Eigen::Vector2d & b = footprint[j];
    if ((a.y() > point.y()) != (b.y() > point.y())) {
      const double crossing_x = a.x() + (point.y() - a.y()) * (b.x() - a.x()) / (b.y() - a.y());
      if (point.x() < crossing_x) {
        inside = !inside;
      }
    }
  }
  return inside;
}

}  // namespace negative_obstacle_layer
