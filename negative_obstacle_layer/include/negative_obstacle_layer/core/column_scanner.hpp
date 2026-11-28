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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_SCANNER_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_SCANNER_HPP_

#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Result of one column: drop evidence and the points that are ground.
 */
struct ColumnScan
{
  std::vector<DropEvidence> evidence;
  std::vector<ColumnPoint> ground;
};

/**
 * @brief Walks one azimuth column from the sensor outwards and tests each point against the lip.
 *
 * The lip starts at a point given by the caller, the edge of the lidar dead zone on the plane the
 * robot stands on, so a drop right in front of the robot is tested too. A point that gives no
 * evidence is ground and becomes the new lip. A point that gives evidence leaves the lip where it
 * is, so every point at the bottom of a ditch is tested against the last ground before it.
 *
 * A point that rises above the steepest terrain the robot could climb from the last ground (a
 * step of max_step_down, then a slope of max_slope) is a positive obstacle, e.g. a post. It is
 * not ground. The next point lies in its shadow and is not tested: a ray that passed over the post
 * says nothing about a drop. That point is neither ground nor evidence, and it becomes the lip.
 */
class ColumnScanner
{
public:
  explicit ColumnScanner(const DropEvidenceFinderParams & params);

  /**
   * @param points Points of one column, sorted by growing distance from the sensor.
   * @param start_lip Lip before the first point.
   */
  ColumnScan Scan(const std::vector<ColumnPoint> & points, const ColumnPoint & start_lip) const;

private:
  bool RisesAboveClimbableTerrain(const ColumnPoint & last_ground, const ColumnPoint & point) const;

  const DropEvidenceFinder finder_;
  const double max_step_up_;
  const double max_slope_tan_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_SCANNER_HPP_
