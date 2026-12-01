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

#ifndef NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_SIMPLE_ROBOT_HPP_
#define NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_SIMPLE_ROBOT_HPP_

#include <cmath>
#include <functional>
#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"
#include "utils/cast_rays.hpp"

// A made-up robot with round numbers, so that every expected value in the tests can be checked
// in the head. It is not a real robot: the real ones enter through the YAML parameters. All
// distances are in metres, measured from the lidar.
//
// The lidar is 4 m above flat ground and the lip is 3 m ahead, so the ray to the lip is the
// 3-4-5 triangle. Behind this lip the passability floor is:
//   - the step at -5 m from rho = 3 m to rho = 5 m (the step of 1 m at the slope of 1 in 2),
//   - then the slope: -6 m at 7 m, -7 m at 9 m, -8 m at 11 m, -8.5 m at 12 m.
// The side view with these values is in simple_robot.svg next to this file, and every core test
// case is drawn in test/core/test_cases.svg.

inline constexpr double kSensorHeight = 4.0;

// The robot drives down a 1 m step and a slope that drops 1 m every 2 m (26.6 deg)
inline constexpr double kMaxStepDown = 1.0;
inline constexpr double kMaxSlopeTan = 0.5;

inline constexpr double kLipDistance = 3.0;
inline constexpr negative_obstacle_layer::ColumnPoint kLip{kLipDistance, -kSensorHeight};

// A ray gives drop evidence when the part of it below the passability floor is at least 1 m
// long (horizontally, from where it goes below to its end) or its end lies at least 0.5 m deep
// (vertically, below the passability floor at that distance)
inline constexpr double kMinEvidenceLength = 1.0;
inline constexpr double kMinEvidenceDepth = 0.5;

// The ideal lidar measures exact ranges, so the scene geometry alone decides
inline constexpr double kNoRangeNoise = 0.0;

// The noisy lidar has 0.1 m of range noise and a margin of 5 deviations of the depth below the
// passability floor. That depth is the difference of the heights of the lip and the hit, so its
// noise is 0.1 m * sqrt(sin^2 of the lip ray + sin^2 of the hit ray).
inline constexpr double kRangeNoise = 0.1;
inline constexpr double kNoiseMargin = 5.0;

// Tolerance for results that differ only by floating point rounding
inline constexpr double kRoundingTolerance = 1e-12;

inline negative_obstacle_layer::TraversabilityLimits SimpleLimits()
{
  return negative_obstacle_layer::TraversabilityLimits{kMaxStepDown, std::atan(kMaxSlopeTan)};
}

inline negative_obstacle_layer::DropEvidenceFinderParams IdealLidarParams()
{
  return negative_obstacle_layer::DropEvidenceFinderParams{
    SimpleLimits(), kNoRangeNoise, kNoiseMargin, kMinEvidenceLength, kMinEvidenceDepth};
}

inline negative_obstacle_layer::DropEvidenceFinderParams NoisyLidarParams()
{
  return negative_obstacle_layer::DropEvidenceFinderParams{
    SimpleLimits(), kRangeNoise, kNoiseMargin, kMinEvidenceLength, kMinEvidenceDepth};
}

// One column of the simple robot cast at a terrain profile: rays from the one to the lip (3, -4),
// 53.1 deg down, to 5 deg every 0.25 deg, out to 40 m. The terrain is a height above the ground
// over the distance from the lidar.
inline std::vector<negative_obstacle_layer::ColumnPoint> SimpleRobotColumn(
  const std::function<double(double)> & terrain_height)
{
  constexpr double kShallowestRayDeg = 5.0;
  constexpr double kRaySpacingDeg = 0.25;
  constexpr double kMaxReach = 40.0;
  const double steepest_ray_deg = std::atan2(kSensorHeight, kLipDistance) * 180.0 / M_PI;
  return CastRays(
    terrain_height, kSensorHeight, steepest_ray_deg, kShallowestRayDeg, kRaySpacingDeg, kMaxReach);
}

#endif  // NEGATIVE_OBSTACLE_LAYER_TEST_UTILS_SIMPLE_ROBOT_HPP_
