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

#include "negative_obstacle_layer/core/column_classifier.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"

namespace negative_obstacle_layer
{

ColumnClassifier::ColumnClassifier(const DropEvidenceFinderParams & params)
: finder_(params),
  max_step_up_(params.limits.max_step_down),
  max_slope_tan_(std::tan(params.limits.max_slope))
{
}

ClassifiedColumn ColumnClassifier::Classify(
  const std::vector<ColumnPoint> & points, const ColumnPoint & start_lip) const
{
  ClassifiedColumn classified;
  ColumnPoint lip = start_lip;
  ColumnPoint last_ground = start_lip;
  bool lip_on_obstacle = false;
  for (const ColumnPoint & point : points) {
    if (lip_on_obstacle) {
      lip = point;
      lip_on_obstacle = RisesAboveClimbableTerrain(last_ground, point);
      continue;
    }

    const std::optional<DropEvidence> evidence = finder_.Find(lip, point);
    if (evidence) {
      classified.evidence.push_back(*evidence);
    } else if (RisesAboveClimbableTerrain(last_ground, point)) {
      lip = point;
      lip_on_obstacle = true;
    } else {
      classified.ground.push_back(point);
      last_ground = point;
      lip = point;
    }
  }
  return classified;
}

bool ColumnClassifier::RisesAboveClimbableTerrain(
  const ColumnPoint & last_ground, const ColumnPoint & point) const
{
  // Mirror of the passability floor: a step up, then a slope up, both at the robot's limits
  const double rise = std::max(max_step_up_, (point.rho - last_ground.rho) * max_slope_tan_);
  return point.z > last_ground.z + rise;
}

}  // namespace negative_obstacle_layer
