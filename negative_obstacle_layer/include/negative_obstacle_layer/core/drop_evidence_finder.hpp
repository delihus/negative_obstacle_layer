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
  double descent_rho;  // Where the ray goes below the passability floor [m]
  double end_rho;      // Ray end moved back towards the sensor by the noise margin [m]
  double length;       // Horizontal length from the descent to the ray end [m]
  double depth;        // Depth of the ray end below the passability floor [m]
};

/**
 * @brief Checks single rays for evidence of a drop.
 *
 * Range noise moves a point along its ray. To keep noise from producing evidence, the lip is moved
 * away from the sensor and the hit towards it, both by noise_margin * range_noise. A ray gives
 * evidence when its moved end lies beyond the point where it goes below the passability floor,
 * and the part below is long enough (min_evidence_length) or deep enough (min_evidence_depth).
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

private:
  const DropEvidenceFinderParams params_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_EVIDENCE_FINDER_HPP_
