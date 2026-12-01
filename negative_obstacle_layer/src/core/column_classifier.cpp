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
#include "negative_obstacle_layer/core/passable_ground.hpp"

namespace negative_obstacle_layer
{

ColumnClassifier::ColumnClassifier(const DropEvidenceFinderParams & params)
: finder_(params),
  limits_(params.limits),
  max_step_up_(params.limits.max_step_down),
  max_slope_tan_(std::tan(params.limits.max_slope))
{
}

ClassifiedColumn ColumnClassifier::Classify(
  const std::vector<ColumnPoint> & points, const ColumnPoint & start_lip) const
{
  ClassifiedColumn classified;
  PassableGround passable_ground(start_lip, limits_);
  ColumnPoint last_ground = start_lip;
  bool lip_on_obstacle = false;
  for (const ColumnPoint & point : points) {
    if (lip_on_obstacle) {
      passable_ground.RestartFrom(point);
      lip_on_obstacle = RisesAboveClimbableTerrain(last_ground, point);
      continue;
    }

    const std::optional<DropEvidence> evidence = FindEvidence(passable_ground, point);
    if (evidence) {
      classified.evidence.push_back(*evidence);
    } else if (RisesAboveClimbableTerrain(last_ground, point)) {
      passable_ground.RestartFrom(point);
      lip_on_obstacle = true;
    } else if (!IsBelowFloor(passable_ground, point)) {
      classified.ground.push_back(point);
      passable_ground.Add(point);
      last_ground = point;
    }
  }
  return classified;
}

std::optional<DropEvidence> ColumnClassifier::FindEvidence(
  const PassableGround & passable_ground, const ColumnPoint & point) const
{
  // The floor that the ray goes below first is the one that proves the drop
  std::optional<DropEvidence> earliest;
  for (const ColumnPoint & ground : passable_ground.FloorSettingGround()) {
    const std::optional<DropEvidence> evidence = finder_.Find(ground, point);
    if (evidence && (!earliest || evidence->descent_rho < earliest->descent_rho)) {
      earliest = evidence;
    }
  }
  if (earliest) {
    earliest->lip_rho = passable_ground.Lip().rho;
  }
  return earliest;
}

bool ColumnClassifier::IsBelowFloor(
  const PassableGround & passable_ground, const ColumnPoint & point) const
{
  const std::vector<ColumnPoint> floor_setting = passable_ground.FloorSettingGround();
  return std::any_of(
    floor_setting.begin(), floor_setting.end(),
    [this, &point](const ColumnPoint & ground) { return finder_.IsBelowFloor(ground, point); });
}

bool ColumnClassifier::RisesAboveClimbableTerrain(
  const ColumnPoint & last_ground, const ColumnPoint & point) const
{
  // Mirror of the passability floor: a step up, then a slope up, both at the robot's limits
  const double rise = std::max(max_step_up_, (point.rho - last_ground.rho) * max_slope_tan_);
  return point.z > last_ground.z + rise;
}

}  // namespace negative_obstacle_layer
