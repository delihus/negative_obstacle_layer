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

#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"

#include <cmath>
#include <optional>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/passability_floor.hpp"

namespace negative_obstacle_layer
{

DropEvidenceFinder::DropEvidenceFinder(const DropEvidenceFinderParams & params) : params_(params) {}

std::optional<DropEvidence> DropEvidenceFinder::Find(
  const ColumnPoint & lip, const ColumnPoint & hit) const
{
  if (hit.rho <= lip.rho) {
    return std::nullopt;
  }

  const PassabilityFloor passability_floor(lip, params_.limits);
  const double ray_slope = -hit.z / hit.rho;
  const std::optional<double> descent_rho = passability_floor.DescentDistance(ray_slope);
  if (!descent_rho || hit.rho <= *descent_rho) {
    return std::nullopt;
  }

  const double depth = passability_floor.HeightAt(hit.rho) - hit.z;
  if (depth <= NoiseMargin(lip, hit)) {
    return std::nullopt;
  }

  const double length = hit.rho - *descent_rho;
  if (length < params_.min_evidence_length && depth < params_.min_evidence_depth) {
    return std::nullopt;
  }

  return DropEvidence{lip.rho, *descent_rho, hit.rho, length, depth};
}

bool DropEvidenceFinder::IsBelowFloor(const ColumnPoint & lip, const ColumnPoint & hit) const
{
  return hit.rho > lip.rho && hit.z < PassabilityFloor(lip, params_.limits).HeightAt(hit.rho);
}

double DropEvidenceFinder::NoiseMargin(const ColumnPoint & lip, const ColumnPoint & hit) const
{
  const auto sin_below_horizontal = [](const ColumnPoint & p) {
    const double range = std::hypot(p.rho, p.z);
    return range > 0.0 ? -p.z / range : 0.0;
  };
  return params_.noise_margin * params_.range_noise *
         std::hypot(sin_below_horizontal(lip), sin_below_horizontal(hit));
}

}  // namespace negative_obstacle_layer
