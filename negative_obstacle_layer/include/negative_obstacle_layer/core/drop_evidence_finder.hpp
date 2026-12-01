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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_EVIDENCE_FINDER_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_EVIDENCE_FINDER_HPP_

#include <optional>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"

namespace negative_obstacle_layer
{

struct DropEvidenceFinderParams
{
  TraversabilityLimits limits;
  double range_noise;          // Standard deviation of the lidar range [m]
  double noise_margin;         // How many standard deviations count as noise
  double min_evidence_length;  // Shortest horizontal length of evidence [m]
  double min_evidence_depth;   // Smallest depth of the ray end below the passability floor [m]
};

/**
 * @brief Part of one ray that went below the passability floor.
 */
struct DropEvidence
{
  double lip_rho;      // Last ground before the drop, where the evidence starts [m]
  double descent_rho;  // Where the ray goes below the passability floor [m]
  double end_rho;      // Ray end [m]
  double length;       // Horizontal length from the descent to the ray end [m]
  double depth;        // Depth of the ray end below the passability floor [m]
};

/**
 * @brief Checks single rays for evidence of a drop.
 *
 * A ray gives evidence when its end lies below the passability floor by more than the noise
 * margin, and the part below is long enough (min_evidence_length) or deep enough
 * (min_evidence_depth).
 *
 * Range noise moves a point along its ray, so it moves the height of a point at angle theta below
 * the horizontal by range_noise * sin(theta). The depth below the floor is the difference of two
 * measured heights, the lip and the end, so its noise is
 * range_noise * sqrt(sin^2(theta_lip) + sin^2(theta_end)). The margin is noise_margin times that,
 * counted once.
 */
class DropEvidenceFinder
{
public:
  explicit DropEvidenceFinder(const DropEvidenceFinderParams & params);

  /**
   * @brief Checks the ray that ended at hit.
   * @param lip Last ground point before the hit in the same column.
   * @param hit Measured point further from the sensor than the lip.
   * @return Evidence, or nothing when the ray does not prove a drop.
   */
  std::optional<DropEvidence> Find(const ColumnPoint & lip, const ColumnPoint & hit) const;

  /**
   * @brief Whether the hit lies below the passability floor of the lip at all, also within noise.
   */
  bool IsBelowFloor(const ColumnPoint & lip, const ColumnPoint & hit) const;

private:
  // Noise of the depth of hit below the floor of lip, times noise_margin [m]
  double NoiseMargin(const ColumnPoint & lip, const ColumnPoint & hit) const;

  const DropEvidenceFinderParams params_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_EVIDENCE_FINDER_HPP_
