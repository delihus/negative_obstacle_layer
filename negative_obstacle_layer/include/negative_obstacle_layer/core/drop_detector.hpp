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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_DETECTOR_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_DETECTOR_HPP_

#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "negative_obstacle_layer/core/column_classifier.hpp"
#include "negative_obstacle_layer/core/column_splitter.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "negative_obstacle_layer/core/gravity_aligner.hpp"

namespace negative_obstacle_layer
{

struct DropDetectorParams
{
  DropEvidenceFinderParams evidence;
  double column_width;              // [rad]
  double lidar_min_vertical_angle;  // Lower edge of the lidar field of view in its own frame [rad]
  double lidar_max_vertical_angle;  // Upper edge of the lidar field of view in its own frame [rad]
  double max_range;                 // Points farther from the lidar along x or y are dropped [m]
};

/**
 * @brief Part of a ray below the passability floor, in the costmap frame.
 */
struct EvidenceSegment
{
  Eigen::Vector2d from;  // Where the ray goes below the floor [m]
  Eigen::Vector2d to;    // Ray end moved back by the noise margin [m]
};

/**
 * @brief What one point cloud says about the terrain, in the costmap frame.
 */
struct DropDetection
{
  std::vector<EvidenceSegment> evidence;
  std::vector<Eigen::Vector2d> ground;  // Points that are ground [m]
};

/**
 * @brief Detects drops in one point cloud: gravity alignment, crop to max_range, azimuth
 * columns, the start lip at the edge of the dead zone and the walk along each column.
 *
 * The crop is wider than the costmap on purpose. Evidence of a wide ditch ends on its far wall,
 * often a few metres beyond the edge; the part of the evidence inside the costmap is what the
 * grid keeps.
 *
 * Positions are put on the middle line of their column, so they can be off sideways by up to half
 * a column: 3.5 cm at 4 m for columns of 1 deg. A column without a start lip, e.g. behind a lidar
 * tilted forward, gives nothing.
 */
class DropDetector
{
public:
  explicit DropDetector(const DropDetectorParams & params);

  /**
   * @param points One point cloud in the lidar frame, as the driver gives it [m].
   * @param aligner Rotation and lidar position for this point cloud.
   * @param footprint_in_base Position of base_footprint in the robot base frame [m].
   * @param base_position Position of the robot base in the costmap frame [m].
   */
  DropDetection Detect(
    const std::vector<Eigen::Vector3d> & points, const GravityAligner & aligner,
    const Eigen::Vector3d & footprint_in_base, const Eigen::Vector2d & base_position) const;

private:
  const ColumnSplitter splitter_;
  const ColumnClassifier classifier_;
  const double lidar_min_vertical_angle_;
  const double lidar_max_vertical_angle_;
  const Eigen::AlignedBox2d window_;  // Square of max_range around the lidar
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_DETECTOR_HPP_
