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

#include <cmath>
#include <optional>

#include <Eigen/Geometry>

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/dead_zone.hpp"

#include "utils/simple_robot.hpp"

using negative_obstacle_layer::ColumnPoint;
using negative_obstacle_layer::DeadZone;

// The cases below are drawn in dead_zone_cases.svg next to this file.

// Level ground 4 m below the lidar
const Eigen::Hyperplane<double, 3> kLevelGround(
  Eigen::Vector3d::UnitZ(), Eigen::Vector3d(0.0, 0.0, -kSensorHeight));
const Eigen::Vector3d kLevelLidar = Eigen::Vector3d::UnitZ();

// The steepest ray goes 4 m down over 3 m, so it meets the level ground at the lip of the simple
// robot, (3, -4)
const double kSteepestRay = -std::atan2(4.0, 3.0);

// Most cases need only the lower edge of the field of view; this upper edge never limits it
const double kNoUpperEdge = M_PI / 2.0;

constexpr double kAhead = 0.0;
const double kLeft = M_PI / 2.0;
const double kBehind = M_PI;

void ExpectLipNear(const ColumnPoint & expected, const std::optional<ColumnPoint> & actual)
{
  ASSERT_TRUE(actual.has_value());
  EXPECT_NEAR(expected.rho, actual->rho, kRoundingTolerance);
  EXPECT_NEAR(expected.z, actual->z, kRoundingTolerance);
}

TEST(TestDeadZone, LevelLidarOnLevelGroundGivesTheSameStartLipAllAround)
{
  const DeadZone dead_zone(kLevelGround, kLevelLidar, kSteepestRay, kNoUpperEdge);

  ExpectLipNear(kLip, dead_zone.StartLip(kAhead));
  ExpectLipNear(kLip, dead_zone.StartLip(kLeft));
  ExpectLipNear(kLip, dead_zone.StartLip(-3.0 * M_PI / 4.0));
}

TEST(TestDeadZone, LidarTiltedForwardSeesSteeperInFront)
{
  // The lidar axis leans forward by the 3-4-5 tilt (36.9 deg). Its field of view starts 16.3 deg
  // below the plane across the axis, so in front the steepest ray is 36.9 + 16.3 = 53.1 deg down.
  const Eigen::Vector3d tilted_lidar(0.6, 0.0, 0.8);
  const double min_vertical_angle = std::atan2(3.0, 4.0) + kSteepestRay;

  const DeadZone dead_zone(kLevelGround, tilted_lidar, min_vertical_angle, kNoUpperEdge);

  ExpectLipNear(kLip, dead_zone.StartLip(kAhead));
}

TEST(TestDeadZone, LidarTiltedForwardSeesNoGroundBehind)
{
  // Behind, the same tilt lifts the lowest ray 20.6 deg above the horizon
  const Eigen::Vector3d tilted_lidar(0.6, 0.0, 0.8);
  const double min_vertical_angle = std::atan2(3.0, 4.0) + kSteepestRay;

  const DeadZone dead_zone(kLevelGround, tilted_lidar, min_vertical_angle, kNoUpperEdge);

  EXPECT_FALSE(dead_zone.StartLip(kBehind).has_value());
}

TEST(TestDeadZone, OnADownhillTheStartLipInFrontIsFurtherAndLower)
{
  // The robot stands on ground that falls 1 m in 2 m ahead: z = -4 - x / 2
  const Eigen::Hyperplane<double, 3> downhill(
    Eigen::Vector3d(0.5, 0.0, 1.0).normalized(), Eigen::Vector3d(0.0, 0.0, -kSensorHeight));
  const double ray_at_45_deg = -M_PI / 4.0;

  const DeadZone dead_zone(downhill, kLevelLidar, ray_at_45_deg, kNoUpperEdge);

  // The 45 deg ray z = -x meets z = -4 - x / 2 at x = 8; to the side the ground is level
  ExpectLipNear({8.0, -8.0}, dead_zone.StartLip(kAhead));
  ExpectLipNear({4.0, -4.0}, dead_zone.StartLip(kLeft));
}

TEST(TestDeadZone, OnAnUphillTheStartLipInFrontIsNearerAndHigher)
{
  // The robot stands on ground that rises 1 m in 3 m ahead: z = -4 + x / 3
  const Eigen::Hyperplane<double, 3> uphill(
    Eigen::Vector3d(-1.0, 0.0, 3.0).normalized(), Eigen::Vector3d(0.0, 0.0, -kSensorHeight));
  const double ray_at_45_deg = -M_PI / 4.0;

  const DeadZone dead_zone(uphill, kLevelLidar, ray_at_45_deg, kNoUpperEdge);

  // Ahead the 45 deg ray z = -x meets the rising ground at x = 3; behind the same plane falls
  // away and the ray meets it at 6 m
  ExpectLipNear({3.0, -3.0}, dead_zone.StartLip(kAhead));
  ExpectLipNear({6.0, -6.0}, dead_zone.StartLip(kBehind));
}

TEST(TestDeadZone, LidarThatSeesNothingBelowTheHorizonHasNoStartLip)
{
  // The lowest ray is level, so it runs along the level ground and never meets it
  const double horizon = 0.0;

  const DeadZone dead_zone(kLevelGround, kLevelLidar, horizon, kNoUpperEdge);

  EXPECT_FALSE(dead_zone.StartLip(kAhead).has_value());
}

TEST(TestDeadZone, LidarThatSeesStraightDownHasNoDeadZone)
{
  const double straight_down = -M_PI / 2.0;

  const DeadZone dead_zone(kLevelGround, kLevelLidar, straight_down, kNoUpperEdge);

  ExpectLipNear({0.0, -kSensorHeight}, dead_zone.StartLip(kAhead));
}

TEST(TestDeadZone, LidarUpsideDownLooksDownWithTheUpperEdgeOfItsView)
{
  // Mounted upside down, as on the Panther: its up axis points down, so the upper edge of its
  // field of view, 53.1 deg above the plane across the axis, is the steepest ray down
  const Eigen::Vector3d upside_down = -Eigen::Vector3d::UnitZ();
  const double lower_edge = -7.0 * M_PI / 180.0;
  const double upper_edge = -kSteepestRay;

  const DeadZone dead_zone(kLevelGround, upside_down, lower_edge, upper_edge);

  ExpectLipNear(kLip, dead_zone.StartLip(kAhead));
  ExpectLipNear(kLip, dead_zone.StartLip(kBehind));
}

TEST(TestDeadZone, UpperEdgeOfTheViewDoesNotChangeALevelLidar)
{
  // A level lidar looks down with its lower edge; the upper edge only cuts rays going up
  const double upper_edge = 52.0 * M_PI / 180.0;

  const DeadZone dead_zone(kLevelGround, kLevelLidar, kSteepestRay, upper_edge);

  ExpectLipNear(kLip, dead_zone.StartLip(kAhead));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
