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

#ifndef NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_REAL_SCALE_COLUMN_HPP_
#define NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_REAL_SCALE_COLUMN_HPP_

#include <cmath>
#include <functional>
#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"
#include "utils/cast_rays.hpp"

// One azimuth column at the real scale: a Livox MID-360 0.86 m above the ground, as mounted on the
// HONP robot. The cases are drawn in ../core/drop_edge_cases.svg.
//
// Distances are horizontal from the lidar, heights relative to the ground under the robot. The
// lidar is 0.86 m above the ground. Rays go down from 67 deg (the dead zone edge) to 8 deg every
// 0.25 deg, as many point clouds of the MID-360 fill one column. Ranges are exact.

inline constexpr double kRealLidarHeight = 0.86;
inline constexpr double kRealSteepestRayDeg = 67.0;
inline constexpr double kRealShallowestRayDeg = 8.0;
inline constexpr double kRealRaySpacingDeg = 0.25;

// Default parameters of the layer: step 0.10 m, slope 20 deg, range noise 0.02 m, margin of 3
// deviations, evidence at least 0.10 m long or 0.03 m deep
inline constexpr double kRealMaxStepDown = 0.10;
inline constexpr double kRealMaxSlopeDeg = 20.0;
inline constexpr double kRealRangeNoise = 0.02;
inline constexpr double kRealNoiseMargin = 3.0;
inline constexpr double kRealMinEvidenceLength = 0.10;
inline constexpr double kRealMinEvidenceDepth = 0.03;

// One costmap cell; the tests accept positions off by up to one cell
inline constexpr double kCostmapCell = 0.05;

inline double Radians(const double degrees) { return degrees * M_PI / 180.0; }

inline negative_obstacle_layer::DropEvidenceFinderParams RealScaleParams()
{
  return negative_obstacle_layer::DropEvidenceFinderParams{
    negative_obstacle_layer::TraversabilityLimits{kRealMaxStepDown, Radians(kRealMaxSlopeDeg)},
    kRealRangeNoise, kRealNoiseMargin, kRealMinEvidenceLength, kRealMinEvidenceDepth};
}

// Edge of the dead zone on flat ground: the steepest ray hits it 0.365 m ahead of the lidar
inline negative_obstacle_layer::ColumnPoint RealScaleStartLip()
{
  return negative_obstacle_layer::ColumnPoint{
    kRealLidarHeight / std::tan(Radians(kRealSteepestRayDeg)), -kRealLidarHeight};
}

// Hits of the rays at the terrain, given as height over the distance from the lidar
inline std::vector<negative_obstacle_layer::ColumnPoint> RealScaleColumn(
  const std::function<double(double)> & terrain_height)
{
  constexpr double kMaxReach = 20.0;
  return CastRays(
    terrain_height, kRealLidarHeight, kRealSteepestRayDeg, kRealShallowestRayDeg,
    kRealRaySpacingDeg, kMaxReach);
}

#endif  // NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_REAL_SCALE_COLUMN_HPP_
