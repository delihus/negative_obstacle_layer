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

#include <Eigen/Geometry>

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/gravity_aligner.hpp"

#include "utils/simple_robot.hpp"

using negative_obstacle_layer::GravityAligner;

// Tilt of a 3-4-5 triangle: a point 5 m along the tilted axis is 4 m along and 3 m across the
// untilted one
const double kTilt = std::atan2(3.0, 4.0);

const Eigen::Quaterniond kNoRotation = Eigen::Quaterniond::Identity();
constexpr double kNorthOfCostmap = 0.0;
const double kWestOfCostmap = M_PI / 2.0;

// Positive pitch turns the x axis down (right-hand rule about y): the nose of the robot goes down
Eigen::Quaterniond Pitch(const double angle)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitY()));
}

// Positive roll turns the y axis up (right-hand rule about x): the left side of the robot goes up
Eigen::Quaterniond Roll(const double angle)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitX()));
}

Eigen::Quaterniond Heading(const double angle)
{
  return Eigen::Quaterniond(Eigen::AngleAxisd(angle, Eigen::Vector3d::UnitZ()));
}

// The lidar 4 m above the robot base. Align() must not depend on its position.
Eigen::Isometry3d Mount(
  const Eigen::Quaterniond & orientation,
  const Eigen::Vector3d & position = Eigen::Vector3d(0.0, 0.0, kSensorHeight))
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.translate(position);
  mount.rotate(orientation);
  return mount;
}

// A mast 5 m tall leans by the 3-4-5 tilt to 3 m across and 4 m up
const Eigen::Vector3d kMastTop(0.0, 0.0, 5.0);

void ExpectPointNear(const Eigen::Vector3d & expected, const Eigen::Vector3d & actual)
{
  EXPECT_NEAR(expected.x(), actual.x(), kRoundingTolerance);
  EXPECT_NEAR(expected.y(), actual.y(), kRoundingTolerance);
  EXPECT_NEAR(expected.z(), actual.z(), kRoundingTolerance);
}

TEST(TestGravityAligner, LevelRobotKeepsThePoint)
{
  const GravityAligner aligner(Mount(kNoRotation), kNoRotation, kNorthOfCostmap);

  ExpectPointNear(
    {3.0, 4.0, -kSensorHeight}, aligner.Align(Eigen::Vector3d(3.0, 4.0, -kSensorHeight)));
}

TEST(TestGravityAligner, HeadingTurnsThePointIntoTheCostmapAxes)
{
  // The robot faces the y axis of the costmap, so a point ahead of it lies along y
  const GravityAligner aligner(Mount(kNoRotation), kNoRotation, kWestOfCostmap);

  ExpectPointNear(
    {0.0, 3.0, -kSensorHeight}, aligner.Align(Eigen::Vector3d(3.0, 0.0, -kSensorHeight)));
}

TEST(TestGravityAligner, NoseDownRobotSeesThePointAheadLower)
{
  // Driving down a slope: what the lidar sees 5 m straight ahead is 3 m below it
  const GravityAligner aligner(Mount(kNoRotation), Pitch(kTilt), kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(4.0, 0.0, -3.0), aligner.Align(Eigen::Vector3d(5.0, 0.0, 0.0)));
}

TEST(TestGravityAligner, RobotWithTheLeftSideUpSeesThePointOnTheLeftHigher)
{
  const GravityAligner aligner(Mount(kNoRotation), Roll(kTilt), kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(0.0, 4.0, 3.0), aligner.Align(Eigen::Vector3d(0.0, 5.0, 0.0)));
}

TEST(TestGravityAligner, HeadingOfTheImuIsIgnored)
{
  // The IMU heading has drifted by 90 deg; only odometry says where the robot faces
  const Eigen::Quaterniond drifted_imu = Heading(kWestOfCostmap) * Pitch(kTilt);

  const GravityAligner aligner(Mount(kNoRotation), drifted_imu, kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(4.0, 0.0, -3.0), aligner.Align(Eigen::Vector3d(5.0, 0.0, 0.0)));
}

TEST(TestGravityAligner, TiltIsAppliedInTheRobotFrameBeforeTheHeading)
{
  // Nose down while facing the y axis: the point ahead is lower and along y, not along x
  const GravityAligner aligner(Mount(kNoRotation), Pitch(kTilt), kWestOfCostmap);

  ExpectPointNear(Eigen::Vector3d(0.0, 4.0, -3.0), aligner.Align(Eigen::Vector3d(5.0, 0.0, 0.0)));
}

TEST(TestGravityAligner, MountTiltedDownLooksLevelWhenTheRobotClimbs)
{
  // A wedge tilts the lidar nose down; on an uphill slope as steep as the wedge the lidar is level
  const GravityAligner aligner(Mount(Pitch(kTilt)), Pitch(-kTilt), kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(5.0, 0.0, 0.0), aligner.Align(Eigen::Vector3d(5.0, 0.0, 0.0)));
}

TEST(TestGravityAligner, MountTiltedDownOnALevelRobotLooksAtTheGround)
{
  const GravityAligner aligner(Mount(Pitch(kTilt)), kNoRotation, kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(4.0, 0.0, -3.0), aligner.Align(Eigen::Vector3d(5.0, 0.0, 0.0)));
}

TEST(TestGravityAligner, MountIsAppliedBeforeTheTilt)
{
  // The lidar looks to the left of the robot. Pitching the robot nose down turns the robot about
  // that side axis, so a ray to the left stays level.
  const GravityAligner aligner(Mount(Heading(kWestOfCostmap)), Pitch(kTilt), kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(0.0, 5.0, 0.0), aligner.Align(Eigen::Vector3d(5.0, 0.0, 0.0)));
}

TEST(TestGravityAligner, QuaternionDoesNotHaveToBeNormalized)
{
  // IMU drivers give quaternions with rounding errors in the norm
  const Eigen::Quaterniond doubled(Pitch(kTilt).coeffs() * 2.0);

  const GravityAligner aligner(Mount(kNoRotation), doubled, kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(4.0, 0.0, -3.0), aligner.Align(Eigen::Vector3d(5.0, 0.0, 0.0)));
}

TEST(TestGravityAligner, LevelRobotHasTheLidarAboveTheBase)
{
  const GravityAligner aligner(Mount(kNoRotation), kNoRotation, kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(0.0, 0.0, kSensorHeight), aligner.SensorPosition());
}

TEST(TestGravityAligner, NoseDownRobotCarriesTheLidarForward)
{
  // Planar TF would keep the lidar at (0, 0, 5), 3 m behind where it is
  const GravityAligner aligner(Mount(kNoRotation, kMastTop), Pitch(kTilt), kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(3.0, 0.0, 4.0), aligner.SensorPosition());
}

TEST(TestGravityAligner, LidarPositionTurnsWithTheHeading)
{
  const GravityAligner aligner(Mount(kNoRotation, kMastTop), Pitch(kTilt), kWestOfCostmap);

  ExpectPointNear(Eigen::Vector3d(0.0, 3.0, 4.0), aligner.SensorPosition());
}

TEST(TestGravityAligner, WedgeTurnsTheLidarButDoesNotMoveIt)
{
  const GravityAligner aligner(Mount(Pitch(kTilt)), kNoRotation, kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(0.0, 0.0, kSensorHeight), aligner.SensorPosition());
}

TEST(TestGravityAligner, LevelRobotStandsOnTheGroundBelowTheLidar)
{
  const Eigen::Vector3d footprint_on_the_base = Eigen::Vector3d::Zero();

  const GravityAligner aligner(Mount(kNoRotation), kNoRotation, kNorthOfCostmap);
  const Eigen::Hyperplane<double, 3> plane = aligner.RobotPlane(footprint_on_the_base);

  ExpectPointNear(Eigen::Vector3d::UnitZ(), plane.normal());
  EXPECT_NEAR(kSensorHeight, plane.signedDistance(Eigen::Vector3d::Zero()), kRoundingTolerance);
}

TEST(TestGravityAligner, FootprintBelowTheBaseIsTheGround)
{
  // Like base_footprint, a wheel radius below base_link: the lidar 3 m above the base, the ground
  // 1 m below it
  const Eigen::Vector3d footprint_below_the_base(0.0, 0.0, -1.0);

  const GravityAligner aligner(
    Mount(kNoRotation, Eigen::Vector3d(0.0, 0.0, 3.0)), kNoRotation, kNorthOfCostmap);

  EXPECT_NEAR(
    kSensorHeight,
    aligner.RobotPlane(footprint_below_the_base).signedDistance(Eigen::Vector3d::Zero()),
    kRoundingTolerance);
}

TEST(TestGravityAligner, TiltedRobotPlaneLeansWithTheRobot)
{
  // The mast stays square to the robot plane, so the lidar is still 5 m above it
  const GravityAligner aligner(Mount(kNoRotation, kMastTop), Pitch(kTilt), kNorthOfCostmap);
  const Eigen::Hyperplane<double, 3> plane = aligner.RobotPlane(Eigen::Vector3d::Zero());

  ExpectPointNear(Eigen::Vector3d(0.6, 0.0, 0.8), plane.normal());
  EXPECT_NEAR(5.0, plane.signedDistance(Eigen::Vector3d::Zero()), kRoundingTolerance);
}

TEST(TestGravityAligner, WedgeTiltsTheLidarAxis)
{
  const GravityAligner aligner(Mount(Pitch(kTilt)), kNoRotation, kNorthOfCostmap);

  ExpectPointNear(Eigen::Vector3d(0.6, 0.0, 0.8), aligner.LidarAxis());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
