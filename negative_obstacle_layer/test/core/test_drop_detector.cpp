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
using negative_obstacle_layer::GravityAligner;

// The simple robot standing level at (10, 20) in the costmap frame. Its base is on the ground and
// the lidar 4 m above it. The steepest ray goes 4 m down over 3 m, so every start lip is (3, -4).
const Eigen::Vector2d kBase(10.0, 20.0);
const Eigen::Vector3d kFootprintOnTheBase = Eigen::Vector3d::Zero();
const Eigen::AlignedBox2d kLargeCostmap(kBase.array() - 15.0, kBase.array() + 15.0);
const double kSteepestRay = -std::atan2(4.0, 3.0);

// Columns of 2 deg; one of them has its middle line at 1 deg, so positions on it are exact
const double kColumnWidth = 2.0 * M_PI / 180.0;
const double kColumnMiddle = 1.0 * M_PI / 180.0;
const Eigen::Vector2d kAlongTheColumn(std::cos(kColumnMiddle), std::sin(kColumnMiddle));

constexpr double kNorthOfCostmap = 0.0;

DropDetector SimpleDropDetector()
{
  return DropDetector(DropDetectorParams{IdealLidarParams(), kColumnWidth, kSteepestRay});
}

GravityAligner LevelRobot(
  const Eigen::Vector3d & lidar_in_base = Eigen::Vector3d(0.0, 0.0, kSensorHeight),
  const double heading = kNorthOfCostmap)
{
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.translate(lidar_in_base);
  return GravityAligner(mount, Eigen::Quaterniond::Identity(), heading);
}

// A point of the lidar frame on the middle line of the column at 1 deg
Eigen::Vector3d OnTheColumn(const double rho, const double z)
{
  return Eigen::Vector3d(rho * kAlongTheColumn.x(), rho * kAlongTheColumn.y(), z);
}

void ExpectNear(const Eigen::Vector2d & expected, const Eigen::Vector2d & actual)
{
  EXPECT_NEAR(expected.x(), actual.x(), kRoundingTolerance);
  EXPECT_NEAR(expected.y(), actual.y(), kRoundingTolerance);
}

TEST(TestDropDetector, FlatGroundIsGroundInTheCostmapFrame)
{
  const std::vector<Eigen::Vector3d> points = {
    OnTheColumn(4.0, -kSensorHeight), OnTheColumn(5.0, -kSensorHeight),
    OnTheColumn(6.0, -kSensorHeight)};

  const DropDetection detection = SimpleDropDetector().Detect(
    points, LevelRobot(), kFootprintOnTheBase, kBase, kLargeCostmap);

  EXPECT_TRUE(detection.evidence.empty());
  ASSERT_EQ(3u, detection.ground.size());
  for (std::size_t i = 0; i < 3; ++i) {
    ExpectNear(kBase + (4.0 + i) * kAlongTheColumn, detection.ground[i]);
  }
}

TEST(TestDropDetector, DitchGivesEvidenceFromTheDescentToTheHit)
{
  // The ditch of TestColumnClassifier: ground at 4 and 5 m, bottom seen at 10 and 11 m, ground at
  // 12 m. The rays cross the step below the lip at 6.25 and 6.875 m.
  const std::vector<Eigen::Vector3d> points = {
    OnTheColumn(4.0, -4.0), OnTheColumn(5.0, -4.0), OnTheColumn(10.0, -8.0),
    OnTheColumn(11.0, -8.0), OnTheColumn(12.0, -4.0)};

  const DropDetection detection = SimpleDropDetector().Detect(
    points, LevelRobot(), kFootprintOnTheBase, kBase, kLargeCostmap);

  ASSERT_EQ(2u, detection.evidence.size());
  ExpectNear(kBase + 6.25 * kAlongTheColumn, detection.evidence[0].from);
  ExpectNear(kBase + 10.0 * kAlongTheColumn, detection.evidence[0].to);
  ExpectNear(kBase + 6.875 * kAlongTheColumn, detection.evidence[1].from);
  ExpectNear(kBase + 11.0 * kAlongTheColumn, detection.evidence[1].to);
  EXPECT_EQ(3u, detection.ground.size());
}

TEST(TestDropDetector, HeadingTurnsTheDetectionIntoTheCostmapAxes)
{
  // The robot faces the y axis of the costmap, so the column at 1 deg of the lidar is at 91 deg
  const double west_of_costmap = M_PI / 2.0;
  const Eigen::Vector2d at_91_deg(
    std::cos(west_of_costmap + kColumnMiddle), std::sin(west_of_costmap + kColumnMiddle));

  const DropDetection detection = SimpleDropDetector().Detect(
    {OnTheColumn(4.0, -kSensorHeight)},
    LevelRobot(Eigen::Vector3d(0.0, 0.0, kSensorHeight), west_of_costmap), kFootprintOnTheBase,
    kBase, kLargeCostmap);

  ASSERT_EQ(1u, detection.ground.size());
  ExpectNear(kBase + 4.0 * at_91_deg, detection.ground[0]);
}

TEST(TestDropDetector, LidarAheadOfTheBaseMovesTheDetection)
{
  const Eigen::Vector3d lidar_1_m_ahead(1.0, 0.0, kSensorHeight);

  const DropDetection detection = SimpleDropDetector().Detect(
    {OnTheColumn(4.0, -kSensorHeight)}, LevelRobot(lidar_1_m_ahead), kFootprintOnTheBase, kBase,
    kLargeCostmap);

  ASSERT_EQ(1u, detection.ground.size());
  ExpectNear(kBase + Eigen::Vector2d(1.0, 0.0) + 4.0 * kAlongTheColumn, detection.ground[0]);
}

TEST(TestDropDetector, PointsOutsideTheCostmapAreIgnored)
{
  // A costmap of 10 x 10 m around the robot: the point at 6 m is beyond its edge
  const Eigen::AlignedBox2d small_costmap(kBase.array() - 5.0, kBase.array() + 5.0);
  const std::vector<Eigen::Vector3d> points = {
    OnTheColumn(4.0, -kSensorHeight), OnTheColumn(6.0, -kSensorHeight)};

  const DropDetection detection = SimpleDropDetector().Detect(
    points, LevelRobot(), kFootprintOnTheBase, kBase, small_costmap);

  ASSERT_EQ(1u, detection.ground.size());
  ExpectNear(kBase + 4.0 * kAlongTheColumn, detection.ground[0]);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
