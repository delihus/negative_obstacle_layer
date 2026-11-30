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

#include "negative_obstacle_layer/core/drop_detector.hpp"

#include <cmath>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "negative_obstacle_layer/core/azimuth_column.hpp"
#include "negative_obstacle_layer/core/column_classifier.hpp"
#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/dead_zone.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "negative_obstacle_layer/core/gravity_aligner.hpp"

namespace negative_obstacle_layer
{

DropDetector::DropDetector(const DropDetectorParams & params)
: splitter_(params.column_width),
  classifier_(params.evidence),
  lidar_min_vertical_angle_(params.lidar_min_vertical_angle)
{
}

DropDetection DropDetector::Detect(
  const std::vector<Eigen::Vector3d> & points, const GravityAligner & aligner,
  const Eigen::Vector3d & footprint_in_base, const Eigen::Vector2d & base_position,
  const Eigen::AlignedBox2d & costmap) const
{
  std::vector<Eigen::Vector3d> levelled;
  levelled.reserve(points.size());
  for (const Eigen::Vector3d & point : points) {
    levelled.push_back(aligner.Align(point));
  }

  // The columns are around the lidar, so the costmap window moves to be relative to it
  const Eigen::Vector2d lidar = base_position + aligner.SensorPosition().head<2>();
  const Eigen::AlignedBox2d window(costmap.min() - lidar, costmap.max() - lidar);
  const DeadZone dead_zone(
    aligner.RobotPlane(footprint_in_base), aligner.LidarAxis(), lidar_min_vertical_angle_);

  DropDetection detection;
  for (const AzimuthColumn & column : splitter_.Split(levelled, window)) {
    if (column.points.empty()) {
      continue;
    }
    const std::optional<ColumnPoint> start_lip = dead_zone.StartLip(column.azimuth);
    if (!start_lip) {
      continue;
    }

    const ClassifiedColumn classified = classifier_.Classify(column.points, *start_lip);
    const Eigen::Vector2d direction(std::cos(column.azimuth), std::sin(column.azimuth));
    for (const DropEvidence & evidence : classified.evidence) {
      detection.evidence.push_back(
        {lidar + evidence.descent_rho * direction, lidar + evidence.end_rho * direction});
    }
    for (const ColumnPoint & ground : classified.ground) {
      detection.ground.push_back(lidar + ground.rho * direction);
    }
  }
  return detection;
}

}  // namespace negative_obstacle_layer
