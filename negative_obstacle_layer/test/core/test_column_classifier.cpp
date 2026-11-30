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

#include <vector>

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/column_classifier.hpp"
#include "negative_obstacle_layer/core/column_point.hpp"
#include "utils/simple_robot.hpp"

// Columns on the simple robot with the ideal lidar: flat ground 4 m below the lidar, and the
// walk starts at the lip 3 m ahead, as if it were the edge of the dead zone. The world with all
// its values is in ../utils/simple_robot.svg, and the cases below are drawn in
// column_classifier_cases.svg next to this file.

constexpr double kGround = -kSensorHeight;

TEST(TestColumnClassifier, EmptyColumnGivesNothing)
{
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify({}, kLip);

  EXPECT_TRUE(classified.evidence.empty());
  EXPECT_TRUE(classified.ground.empty());
}

TEST(TestColumnClassifier, Requirement04FlatGroundIsAllGround)
{
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());
  const std::vector<negative_obstacle_layer::ColumnPoint> column = {
    {4.0, kGround}, {5.0, kGround}, {6.0, kGround}, {7.0, kGround}, {8.0, kGround}};

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify(column, kLip);

  EXPECT_TRUE(classified.evidence.empty());
  EXPECT_EQ(column.size(), classified.ground.size());
}

TEST(TestColumnClassifier, Requirement01EveryDitchBottomPointIsTestedAgainstTheLastGround)
{
  // Ground up to 5 m, a ditch 4 m deep seen at 10 and 11 m, ground again at 12 m. The ray to
  // (10, -8) just touches the lip (5, -4), so 10 m is the nearest bottom point the lidar can see.
  // The last ground before the ditch, (5, -4), stays the lip for both bottom points. Their rays go
  // below the 1 m step (-5 m) at 10 * 5 / 8 = 6.25 m and 11 * 5 / 8 = 6.875 m. The ray to
  // (12, -4) is shallower than the slope behind the lip, so that point is ground again.
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());
  const std::vector<negative_obstacle_layer::ColumnPoint> column = {
    {4.0, kGround}, {5.0, kGround}, {10.0, -8.0}, {11.0, -8.0}, {12.0, kGround}};

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify(column, kLip);

  ASSERT_EQ(2u, classified.evidence.size());
  EXPECT_NEAR(6.25, classified.evidence[0].descent_rho, kRoundingTolerance);
  EXPECT_NEAR(10.0, classified.evidence[0].end_rho, kRoundingTolerance);
  EXPECT_NEAR(6.875, classified.evidence[1].descent_rho, kRoundingTolerance);
  EXPECT_NEAR(11.0, classified.evidence[1].end_rho, kRoundingTolerance);
  ASSERT_EQ(3u, classified.ground.size());
  EXPECT_DOUBLE_EQ(4.0, classified.ground[0].rho);
  EXPECT_DOUBLE_EQ(5.0, classified.ground[1].rho);
  EXPECT_DOUBLE_EQ(12.0, classified.ground[2].rho);
}

TEST(TestColumnClassifier, Requirement01StartLipCatchesADropBeforeAnyGround)
{
  // The first point of the column is already 4 m down, at 6 m; its ray just touches the start lip
  // (3, -4). Tested against that lip, the ray goes below the step at 6 * 5 / 8 = 3.75 m: 2.25 m of
  // evidence.
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());
  const std::vector<negative_obstacle_layer::ColumnPoint> column = {{6.0, -8.0}};

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify(column, kLip);

  ASSERT_EQ(1u, classified.evidence.size());
  EXPECT_NEAR(3.75, classified.evidence[0].descent_rho, kRoundingTolerance);
  EXPECT_NEAR(2.25, classified.evidence[0].length, kRoundingTolerance);
  EXPECT_TRUE(classified.ground.empty());
}

TEST(TestColumnClassifier, PointsBehindAPostAreNotTested)
{
  // A post 2 m tall at 4 m. The ray over its top (4, -2) reaches the ground again at 8 m. Tested
  // against a lip on the post top, (8, -4) would give 2 m of evidence (the ray goes below the step
  // at 6 m), but it only lies in the post's shadow. The post top rises 2 m above the last ground,
  // more than the 1 m step the robot climbs, so it is an obstacle and (8, -4) is not tested. It
  // becomes the lip, and (9, -4) is ground again.
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());
  const std::vector<negative_obstacle_layer::ColumnPoint> column = {
    {4.0, kGround}, {4.0, -2.0}, {8.0, kGround}, {9.0, kGround}};

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify(column, kLip);

  EXPECT_TRUE(classified.evidence.empty());
  ASSERT_EQ(2u, classified.ground.size());
  EXPECT_DOUBLE_EQ(4.0, classified.ground[0].rho);
  EXPECT_DOUBLE_EQ(9.0, classified.ground[1].rho);
}

TEST(TestColumnClassifier, Requirement04PassableUpslopeIsGround)
{
  // From the ground at 4 m the next point is 1.5 m higher, 4 m further: a slope of 1 in 2.67, less
  // steep than the 1 in 2 the robot climbs. The robot could rise up to 2 m there (4 m * 0.5), so
  // the point is ground, not an obstacle.
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());
  const std::vector<negative_obstacle_layer::ColumnPoint> column = {{4.0, kGround}, {8.0, -2.5}};

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify(column, kLip);

  EXPECT_TRUE(classified.evidence.empty());
  EXPECT_EQ(2u, classified.ground.size());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
