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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_CLASSIFIER_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_CLASSIFIER_HPP_

#include <optional>
#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "negative_obstacle_layer/core/passable_ground.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Points of one column sorted into drop evidence and ground.
 */
struct ClassifiedColumn
{
  std::vector<DropEvidence> evidence;
  std::vector<ColumnPoint> ground;
};

/**
 * @brief Sorts the points of one azimuth column into ground and drop evidence, walking from the
 * sensor outwards and testing each point against the passable ground before it.
 *
 * The walk starts at a lip given by the caller, the edge of the lidar dead zone on the plane the
 * robot stands on, so a drop right in front of the robot is tested too. The passability floor
 * comes from all the ground so far (PassableGround): one step of max_step_down, then max_slope.
 *
 * A point below the floor by more than the noise margin is evidence. It starts at the lip, the
 * last ground point, because the terrain between the lip and the point lies below the ray and is
 * not seen. A point below the floor but within the noise margin is neither: it does not move the
 * lip and does not clear a drop. Any other point is ground and becomes the lip. Every point at the
 * bottom of a ditch is tested against the ground before the ditch.
 *
 * A point that rises above the steepest terrain the robot could climb from the last ground (a
 * step of max_step_down, then a slope of max_slope) is a positive obstacle, e.g. a post. It is
 * not ground. The next point lies in its shadow and is not tested: a ray that passed over the post
 * says nothing about a drop. That point is neither ground nor evidence, and it becomes the lip.
 */
class ColumnClassifier
{
public:
  explicit ColumnClassifier(const DropEvidenceFinderParams & params);

  /**
   * @param points Points of one column, sorted by growing distance from the sensor.
   * @param start_lip Lip before the first point.
   */
  ClassifiedColumn Classify(
    const std::vector<ColumnPoint> & points, const ColumnPoint & start_lip) const;

private:
  std::optional<DropEvidence> FindEvidence(
    const PassableGround & passable_ground, const ColumnPoint & point) const;
  bool IsBelowFloor(const PassableGround & passable_ground, const ColumnPoint & point) const;
  bool RisesAboveClimbableTerrain(const ColumnPoint & last_ground, const ColumnPoint & point) const;

  const DropEvidenceFinder finder_;
  const TraversabilityLimits limits_;
  const double max_step_up_;
  const double max_slope_tan_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_CLASSIFIER_HPP_
