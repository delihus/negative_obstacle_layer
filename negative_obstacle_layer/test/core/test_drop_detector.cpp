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
#include <cstddef>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/gravity_aligner.hpp"

#include "utils/simple_robot.hpp"

using negative_obstacle_layer::DropDetection;
using negative_obstacle_layer::DropDetector;
using negative_obstacle_layer::DropDetectorParams;
using negative_obstacle_layer::EvidenceSegment;
using negative_obstacle_layer::GravityAligner;

// The cases below are drawn in drop_detector_cases.svg next to this file.

// The simple robot standing level at (10, 20) in the costmap frame. Its base is on the ground and
// the lidar 4 m above it. The steepest ray goes 4 m down over 3 m, so every start lip is (3, -4).
const Eigen::Vector2d kBase(10.0, 20.0);
const Eigen::Vector3d kFootprintOnTheBase = Eigen::Vector3d::Zero();
// Points up to 15 m from the lidar along x or y are tested
constexpr double kMaxRange = 15.0;
const double kSteepestRay = -std::atan2(4.0, 3.0);
const double kNoUpperEdge = M_PI / 2.0;

// Columns of 2 deg around the robot, starting at -180 deg. The middle lines are at odd degrees,
// so points put on them come out at exact positions.
const double kColumnWidth = 2.0 * M_PI / 180.0;
const double kAhead = 1.0 * M_PI / 180.0;
const double kLeft = 91.0 * M_PI / 180.0;
const double kBehind = 179.0 * M_PI / 180.0;
const double kRight = -89.0 * M_PI / 180.0;

constexpr double kNorthOfCostmap = 0.0;

DropDetector SimpleDropDetector()
{
  return DropDetector(
    DropDetectorParams{IdealLidarParams(), kColumnWidth, kSteepestRay, kNoUpperEdge, kMaxRange});
}

GravityAligner LevelRobot(
  const Eigen::Vector3d & lidar_in_base = Eigen::Vector3d(0.0, 0.0, kSensorHeight),
  const double heading = kNorthOfCostmap)
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.translate(lidar_in_base);
  return GravityAligner(mount, Eigen::Quaterniond::Identity(), heading);
}

Eigen::Vector2d Direction(const double azimuth)
{
  return Eigen::Vector2d(std::cos(azimuth), std::sin(azimuth));
}

// A point of the lidar frame on the middle line of a column
Eigen::Vector3d OnTheColumn(const double azimuth, const double rho, const double z)
{
  const Eigen::Vector2d horizontal = rho * Direction(azimuth);
  return Eigen::Vector3d(horizontal.x(), horizontal.y(), z);
}

// Where a point at rho on the middle line of a column lands in the costmap
Eigen::Vector2d InTheCostmap(const double azimuth, const double rho)
{
  return kBase + rho * Direction(azimuth);
}

bool InColumn(const Eigen::Vector2d & position, const double azimuth)
{
  const Eigen::Vector2d offset = position - kBase;
  const double angle = std::atan2(offset.y(), offset.x());
  return std::abs(std::remainder(angle - azimuth, 2.0 * M_PI)) < kColumnWidth / 2.0;
}

std::vector<Eigen::Vector2d> GroundInColumn(const DropDetection & detection, const double azimuth)
{
  std::vector<Eigen::Vector2d> ground;
  for (const Eigen::Vector2d & position : detection.ground) {
    if (InColumn(position, azimuth)) {
      ground.push_back(position);
    }
  }
  return ground;
}

std::vector<EvidenceSegment> EvidenceInColumn(const DropDetection & detection, const double azimuth)
{
  std::vector<EvidenceSegment> evidence;
  for (const EvidenceSegment & segment : detection.evidence) {
    if (InColumn(segment.to, azimuth)) {
      evidence.push_back(segment);
    }
  }
  return evidence;
}

// One point cloud with different terrain in four columns around the robot, the cases of
// TestColumnClassifier side by side:
//   ahead:  ditch, ground at 4 and 5 m, bottom seen at 10 and 11 m, ground again at 12 m,
//   left:   flat ground at 4, 5 and 6 m,
//   behind: the first point is already 4 m down, at 6 m,
//   right:  a post 2 m tall at 4 m, ground behind it at 8 and 9 m.
std::vector<Eigen::Vector3d> FourColumnsAroundTheRobot()
{
  return {OnTheColumn(kAhead, 4.0, -4.0),  OnTheColumn(kAhead, 5.0, -4.0),
          OnTheColumn(kAhead, 10.0, -8.0), OnTheColumn(kAhead, 11.0, -8.0),
          OnTheColumn(kAhead, 12.0, -4.0), OnTheColumn(kLeft, 4.0, -4.0),
          OnTheColumn(kLeft, 5.0, -4.0),   OnTheColumn(kLeft, 6.0, -4.0),
          OnTheColumn(kBehind, 6.0, -8.0), OnTheColumn(kRight, 4.0, -4.0),
          OnTheColumn(kRight, 4.0, -2.0),  OnTheColumn(kRight, 8.0, -4.0),
          OnTheColumn(kRight, 9.0, -4.0)};
}

DropDetection DetectAroundTheRobot()
{
  return SimpleDropDetector().Detect(
    FourColumnsAroundTheRobot(), LevelRobot(), kFootprintOnTheBase, kBase);
}

void ExpectNear(const Eigen::Vector2d & expected, const Eigen::Vector2d & actual)
{
  EXPECT_NEAR(expected.x(), actual.x(), kRoundingTolerance);
  EXPECT_NEAR(expected.y(), actual.y(), kRoundingTolerance);
}

TEST(TestDropDetector, DitchAheadGivesEvidenceFromTheLipToTheHit)
{
  // The rays to the ditch bottom cross the step below the lip at 6.25 and 6.875 m, but the terrain
  // between the lip at 5 m and there lies below them unseen, so the evidence starts at the lip
  const DropDetection detection = DetectAroundTheRobot();

  const std::vector<EvidenceSegment> evidence = EvidenceInColumn(detection, kAhead);
  ASSERT_EQ(2u, evidence.size());
  ExpectNear(InTheCostmap(kAhead, 5.0), evidence[0].from);
  ExpectNear(InTheCostmap(kAhead, 10.0), evidence[0].to);
  ExpectNear(InTheCostmap(kAhead, 5.0), evidence[1].from);
  ExpectNear(InTheCostmap(kAhead, 11.0), evidence[1].to);
  EXPECT_EQ(3u, GroundInColumn(detection, kAhead).size());
}

TEST(TestDropDetector, FlatGroundOnTheLeftIsGround)
{
  const DropDetection detection = DetectAroundTheRobot();

  EXPECT_TRUE(EvidenceInColumn(detection, kLeft).empty());
  const std::vector<Eigen::Vector2d> ground = GroundInColumn(detection, kLeft);
  ASSERT_EQ(3u, ground.size());
  for (std::size_t i = 0; i < 3; ++i) {
    ExpectNear(InTheCostmap(kLeft, 4.0 + i), ground[i]);
  }
}

TEST(TestDropDetector, DropBehindRightAfterTheDeadZoneGivesEvidence)
{
  // Tested against the start lip at 3 m: the ray to (6, -8) crosses the step at 3.75 m, and the
  // evidence starts at the start lip
  const DropDetection detection = DetectAroundTheRobot();

  const std::vector<EvidenceSegment> evidence = EvidenceInColumn(detection, kBehind);
  ASSERT_EQ(1u, evidence.size());
  ExpectNear(InTheCostmap(kBehind, 3.0), evidence[0].from);
  ExpectNear(InTheCostmap(kBehind, 6.0), evidence[0].to);
  EXPECT_TRUE(GroundInColumn(detection, kBehind).empty());
}

TEST(TestDropDetector, GroundBehindAPostOnTheRightIsNotEvidence)
{
  // The top of the post is an obstacle and the point at 8 m lies in its shadow
  const DropDetection detection = DetectAroundTheRobot();

  EXPECT_TRUE(EvidenceInColumn(detection, kRight).empty());
  const std::vector<Eigen::Vector2d> ground = GroundInColumn(detection, kRight);
  ASSERT_EQ(2u, ground.size());
  ExpectNear(InTheCostmap(kRight, 4.0), ground[0]);
  ExpectNear(InTheCostmap(kRight, 9.0), ground[1]);
}

TEST(TestDropDetector, EmptyColumnsGiveNothing)
{
  // 3 evidence segments and 3 + 3 + 2 ground points: all from the four columns above
  const DropDetection detection = DetectAroundTheRobot();

  EXPECT_EQ(3u, detection.evidence.size());
  EXPECT_EQ(8u, detection.ground.size());
}

TEST(TestDropDetector, ColumnWithoutAStartLipGivesNothing)
{
  // The lidar leans 36.9 deg forward on a wedge and its view starts 16.3 deg below the plane
  // across its axis, so behind the robot its lowest ray points 20.6 deg up and never reaches the
  // ground (TestDeadZone). The column behind can still have points above that ray, e.g. on a wall
  // 4 m behind and 2 m above the lidar (26.6 deg up). They have no start lip to be tested against.
  const double tilt = std::atan2(3.0, 4.0);
  const Eigen::Quaterniond wedge(Eigen::AngleAxisd(tilt, Eigen::Vector3d::UnitY()));
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.translate(Eigen::Vector3d(0.0, 0.0, kSensorHeight));
  mount.rotate(wedge);
  const GravityAligner aligner(mount, Eigen::Quaterniond::Identity(), kNorthOfCostmap);
  const DropDetector detector(DropDetectorParams{
    IdealLidarParams(), kColumnWidth, tilt + kSteepestRay, kNoUpperEdge, kMaxRange});
  const Eigen::Vector3d wall_behind_in_lidar = wedge.inverse() * OnTheColumn(kBehind, 4.0, 2.0);

  const DropDetection detection = detector.Detect(
    {wall_behind_in_lidar}, aligner, kFootprintOnTheBase, kBase);

  EXPECT_TRUE(detection.evidence.empty());
  EXPECT_TRUE(detection.ground.empty());
}

TEST(TestDropDetector, HeadingTurnsTheDetectionIntoTheCostmapAxes)
{
  // The robot faces the y axis of the costmap, so the column at 1 deg of the lidar is at 91 deg
  const double west_of_costmap = M_PI / 2.0;

  const DropDetection detection = SimpleDropDetector().Detect(
    {OnTheColumn(kAhead, 4.0, -kSensorHeight)},
    LevelRobot(Eigen::Vector3d(0.0, 0.0, kSensorHeight), west_of_costmap), kFootprintOnTheBase,
    kBase);

  ASSERT_EQ(1u, detection.ground.size());
  ExpectNear(InTheCostmap(kLeft, 4.0), detection.ground[0]);
}

TEST(TestDropDetector, LidarAheadOfTheBaseMovesTheDetection)
{
  const Eigen::Vector3d lidar_1_m_ahead(1.0, 0.0, kSensorHeight);

  const DropDetection detection = SimpleDropDetector().Detect(
    {OnTheColumn(kAhead, 4.0, -kSensorHeight)}, LevelRobot(lidar_1_m_ahead), kFootprintOnTheBase,
    kBase);

  ASSERT_EQ(1u, detection.ground.size());
  ExpectNear(Eigen::Vector2d(1.0, 0.0) + InTheCostmap(kAhead, 4.0), detection.ground[0]);
}

TEST(TestDropDetector, PointsBeyondTheMaxRangeAreIgnored)
{
  // With a range of 5 m the point at 6 m is dropped before it reaches the columns
  const double range_of_5_m = 5.0;
  const DropDetector short_range(
    DropDetectorParams{IdealLidarParams(), kColumnWidth, kSteepestRay, kNoUpperEdge, range_of_5_m});
  const std::vector<Eigen::Vector3d> points = {
    OnTheColumn(kAhead, 4.0, -kSensorHeight), OnTheColumn(kAhead, 6.0, -kSensorHeight)};

  const DropDetection detection = short_range.Detect(
    points, LevelRobot(), kFootprintOnTheBase, kBase);

  ASSERT_EQ(1u, detection.ground.size());
  ExpectNear(InTheCostmap(kAhead, 4.0), detection.ground[0]);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
