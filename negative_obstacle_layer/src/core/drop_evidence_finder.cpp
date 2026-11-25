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

#include <optional>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/passability_floor.hpp"

namespace negative_obstacle_layer
{

DropEvidenceFinder::DropEvidenceFinder(const DropEvidenceFinderParams & params) : params_(params) {}

std::optional<DropEvidence> DropEvidenceFinder::Find(
  const ColumnPoint & lip, const ColumnPoint & hit) const
{
  if (hit.rho <= 0.0) {
    return std::nullopt;
  }

  const double noise = params_.noise_margin * params_.range_noise;
  const ColumnPoint moved_lip = MoveAlongRay(lip, noise);
  const ColumnPoint moved_end = MoveAlongRay(hit, -noise);
  if (moved_end.rho <= moved_lip.rho) {
    return std::nullopt;
  }

  const PassabilityFloor passability_floor(moved_lip, params_.limits);
  const double ray_slope = -hit.z / hit.rho;
  const std::optional<double> descent_rho = passability_floor.DescentDistance(ray_slope);
  if (!descent_rho || moved_end.rho <= *descent_rho) {
    return std::nullopt;
  }

  const double length = moved_end.rho - *descent_rho;
  const double depth = passability_floor.HeightAt(moved_end.rho) - moved_end.z;
  if (length < params_.min_evidence_length && depth < params_.min_evidence_depth) {
    return std::nullopt;
  }

  return DropEvidence{*descent_rho, moved_end.rho, length, depth};
}

}  // namespace negative_obstacle_layer
