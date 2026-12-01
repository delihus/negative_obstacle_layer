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

#include "negative_obstacle_layer/core/passability_floor.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"

namespace negative_obstacle_layer
{

PassabilityFloor::PassabilityFloor(const ColumnPoint & lip, const TraversabilityLimits & limits)
: lip_(lip), max_step_down_(limits.max_step_down), slope_tan_(std::tan(limits.max_slope))
{
}

double PassabilityFloor::HeightAt(double rho) const
{
  const double drop = std::max(max_step_down_, (rho - lip_.rho) * slope_tan_);
  return lip_.z - drop;
}

std::optional<double> PassabilityFloor::DescentDistance(double ray_slope) const
{
  const double step_height = lip_.z - max_step_down_;

  // The ray already passes the lip below the step, so it is below the floor right after the lip.
  if (-lip_.rho * ray_slope <= step_height) {
    return lip_.rho;
  }

  // The ray z = -rho * ray_slope crosses the step level before the slope begins.
  const double step_end_rho = lip_.rho + max_step_down_ / slope_tan_;
  if (ray_slope > 0.0) {
    const double step_crossing_rho = -step_height / ray_slope;
    if (step_crossing_rho <= step_end_rho) {
      return step_crossing_rho;
    }
  }

  // A ray not steeper than the slope never goes below it.
  if (ray_slope <= slope_tan_) {
    return std::nullopt;
  }

  // The ray crosses the slope z = lip.z - (rho - lip.rho) * slope_tan.
  return (-lip_.z - lip_.rho * slope_tan_) / (ray_slope - slope_tan_);
}

}  // namespace negative_obstacle_layer
