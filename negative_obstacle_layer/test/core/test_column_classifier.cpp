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

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <vector>

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/column_classifier.hpp"
#include "negative_obstacle_layer/core/column_point.hpp"
#include "utils/real_scale_column.hpp"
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
  // (12, -4) is shallower than the slope behind the lip, so that point is ground again. Both
  // evidence segments start at the lip: the terrain between 5 m and the descent lies below the rays
  // unseen.
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());
  const std::vector<negative_obstacle_layer::ColumnPoint> column = {
    {4.0, kGround}, {5.0, kGround}, {10.0, -8.0}, {11.0, -8.0}, {12.0, kGround}};

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify(column, kLip);

  ASSERT_EQ(2u, classified.evidence.size());
  EXPECT_DOUBLE_EQ(5.0, classified.evidence[0].lip_rho);
  EXPECT_DOUBLE_EQ(5.0, classified.evidence[1].lip_rho);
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
  // (3, -4). Tested against that lip, the ray goes below the step at 6 * 5 / 8 = 3.75 m, so it is
  // 2.25 m long below the floor, and the evidence starts at the start lip.
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());
  const std::vector<negative_obstacle_layer::ColumnPoint> column = {{6.0, -8.0}};

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify(column, kLip);

  ASSERT_EQ(1u, classified.evidence.size());
  EXPECT_DOUBLE_EQ(kLipDistance, classified.evidence[0].lip_rho);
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

TEST(TestColumnClassifier, Requirement01SmallStepsInARowUseTheStepOnce)
{
  // Three steps of 0.6 m every 0.5 m, each under the 1 m the robot drives down, but together a
  // 1.8 m drop in 1.5 m. Every ground point allows one step and then the slope, and the floor is
  // the highest of these, so the floor of the lip at 3 m (-5 m up to 5 m) holds: (3.5, -4.6) is
  // ground, (4, -5.2) lies 0.2 m below the floor, too little to prove a drop, so it is neither
  // ground nor evidence, and (4.5, -5.8) lies 0.8 m below it and gives evidence. It starts at the
  // last ground, 3.5 m. Stepping the lip down from point to point would take all three as ground.
  const negative_obstacle_layer::ColumnClassifier classifier(IdealLidarParams());
  const std::vector<negative_obstacle_layer::ColumnPoint> column = {
    {3.5, -4.6}, {4.0, -5.2}, {4.5, -5.8}};

  const negative_obstacle_layer::ClassifiedColumn classified = classifier.Classify(column, kLip);

  ASSERT_EQ(1u, classified.ground.size());
  EXPECT_DOUBLE_EQ(3.5, classified.ground[0].rho);
  ASSERT_EQ(1u, classified.evidence.size());
  EXPECT_DOUBLE_EQ(3.5, classified.evidence[0].lip_rho);
  EXPECT_DOUBLE_EQ(4.5, classified.evidence[0].end_rho);
  EXPECT_NEAR(0.8, classified.evidence[0].depth, kRoundingTolerance);
}

// The cases below cast the rays of a whole column at a terrain profile and check where the terrain
// leaves the passability floor against where the first evidence starts. They are drawn in
// drop_edge_cases.svg next to this file. Beyond a ground point the floor lies one step lower as
// long as the slope from that point is above it, then follows the slope.

// The lip of a drop that starts at rho is the last hit before it
double LastHitBefore(
  const std::vector<negative_obstacle_layer::ColumnPoint> & column, const double rho)
{
  double last = 0.0;
  for (const negative_obstacle_layer::ColumnPoint & hit : column) {
    if (hit.rho <= rho) {
      last = hit.rho;
    }
  }
  return last;
}

// No ground on the stretch where the terrain lies below the floor
bool NoGroundBetween(
  const negative_obstacle_layer::ClassifiedColumn & classified, const double from, const double to)
{
  return std::none_of(
    classified.ground.begin(), classified.ground.end(),
    [from, to](const negative_obstacle_layer::ColumnPoint & p) {
      return p.rho > from && p.rho < to;
    });
}

double FirstEvidenceLip(const negative_obstacle_layer::ClassifiedColumn & classified)
{
  double lip = std::numeric_limits<double>::infinity();
  for (const negative_obstacle_layer::DropEvidence & evidence : classified.evidence) {
    lip = std::min(lip, evidence.lip_rho);
  }
  return lip;
}

// Height above the ground: flat up to break_rho, then down by slope metres every metre
std::function<double(double)> FlatThenDown(const double break_rho, const double slope)
{
  return [break_rho, slope](const double rho) {
    return rho < break_rho ? 0.0 : -(rho - break_rho) * slope;
  };
}

// Height above the ground: flat up to edge_rho, then a vertical step down
std::function<double(double)> StepDown(const double edge_rho, const double step)
{
  return [edge_rho, step](const double rho) { return rho < edge_rho ? 0.0 : -step; };
}

// On the simple robot, rays steeper than 1 in 1 reach the ground before 4 m, so a slope of 1 in 1
// is seen only if it starts before that. The slopes below start at 3.25 m.
constexpr double kBreak = 3.25;

negative_obstacle_layer::ClassifiedColumn ClassifySimpleRobotColumn(
  const std::vector<negative_obstacle_layer::ColumnPoint> & column,
  const negative_obstacle_layer::DropEvidenceFinderParams & params = IdealLidarParams())
{
  return negative_obstacle_layer::ColumnClassifier(params).Classify(column, kLip);
}

TEST(TestColumnClassifier, Requirement04SlopeUnderTheLimitIsGround)
{
  // 1 in 3 down from 3.25 m, gentler than the 1 in 2 limit: every hit is ground
  const auto column = SimpleRobotColumn(FlatThenDown(kBreak, 1.0 / 3.0));

  const negative_obstacle_layer::ClassifiedColumn classified = ClassifySimpleRobotColumn(column);

  EXPECT_TRUE(classified.evidence.empty());
  EXPECT_EQ(column.size(), classified.ground.size());
}

TEST(TestColumnClassifier, Requirement01SlopeOverTheLimitGivesEvidenceWhereItLeavesTheFloor)
{
  // 1 in 1 down from 3.25 m, twice the limit. After 1 m it is 1 m down, the whole step, and from
  // then on below the slope of 1 in 2, so it leaves the floor at 4.25 m. The first evidence starts
  // at the last hit before it, and no ground lies beyond. A lip stepping down from hit to hit took
  // the slope as ground out to 7.8 m and gave the first evidence at 12.1 m.
  const double leaves_the_floor = kBreak + kMaxStepDown;
  const auto column = SimpleRobotColumn(FlatThenDown(kBreak, 1.0));

  const negative_obstacle_layer::ClassifiedColumn classified = ClassifySimpleRobotColumn(column);

  ASSERT_FALSE(classified.evidence.empty());
  EXPECT_DOUBLE_EQ(LastHitBefore(column, leaves_the_floor), FirstEvidenceLip(classified));
  EXPECT_TRUE(NoGroundBetween(classified, leaves_the_floor, column.back().rho + 1.0));
}

TEST(TestColumnClassifier, Requirement01SteepWallSampledDenselyGivesEvidence)
{
  // A ditch 4 m deep whose wall goes down 1 in 1 from 3.25 m, hit every few centimetres near the
  // top. Each step between two hits is far under 1 m, so a lip stepping down from hit to hit
  // walked down the whole wall and gave no evidence at all. The wall leaves the floor at 4.25 m,
  // as the slope above, and no ground may lie on it, down to its foot at 7.25 m.
  const double depth = 4.0;
  const double leaves_the_floor = kBreak + kMaxStepDown;
  const double wall_foot = kBreak + depth;
  const std::function<double(double)> wall = FlatThenDown(kBreak, 1.0);
  const auto column =
    SimpleRobotColumn([&wall, depth](const double rho) { return std::max(wall(rho), -depth); });

  const negative_obstacle_layer::ClassifiedColumn classified = ClassifySimpleRobotColumn(column);

  ASSERT_FALSE(classified.evidence.empty());
  EXPECT_DOUBLE_EQ(LastHitBefore(column, leaves_the_floor), FirstEvidenceLip(classified));
  EXPECT_TRUE(NoGroundBetween(classified, leaves_the_floor, wall_foot));
}

TEST(TestColumnClassifier, Requirement04StepAtTheLimitIsNotEvidence)
{
  // A step of 1 m at 3.5 m, exactly what the robot drives down
  const negative_obstacle_layer::ClassifiedColumn classified =
    ClassifySimpleRobotColumn(SimpleRobotColumn(StepDown(3.5, kMaxStepDown)));

  EXPECT_TRUE(classified.evidence.empty());
}

TEST(TestColumnClassifier, Requirement01StepOverTheLimitGivesEvidenceAtTheEdge)
{
  // A step of 1.6 m at 3.5 m, seen by the noisy lidar. The ray over the edge, 4 m down over 3.5 m,
  // reaches the lower ground 1.4 m beyond it, within the 2 m where the floor is one step down, so
  // the hit lies 0.6 m below the floor. The edge and the hit are both seen at sin 0.75 below the
  // horizontal, so the noise of that depth is 0.1 m * sqrt(2) * 0.75 = 0.11 m and the margin of 5
  // deviations 0.53 m, under 0.6 m. With the margin counted on each point, the floor went down and
  // the hit up by 0.5 m * 0.75 each, 0.75 m in all, and the step gave no evidence.
  const double edge = 3.5;
  const auto column = SimpleRobotColumn(StepDown(edge, 1.6));

  const negative_obstacle_layer::ClassifiedColumn classified = ClassifySimpleRobotColumn(
    column, NoisyLidarParams());

  ASSERT_FALSE(classified.evidence.empty());
  EXPECT_DOUBLE_EQ(LastHitBefore(column, edge), FirstEvidenceLip(classified));
}

// The last case uses real terrain, so it runs at the real scale (../utils/real_scale_column.hpp):
// a lidar 0.86 m above the ground, a step of 0.10 m and a slope of 20 deg.

negative_obstacle_layer::ClassifiedColumn ClassifyRealScaleColumn(
  const std::vector<negative_obstacle_layer::ColumnPoint> & column)
{
  const negative_obstacle_layer::ColumnClassifier classifier(RealScaleParams());
  return classifier.Classify(column, RealScaleStartLip());
}

TEST(TestColumnClassifier, Requirement01DepotDitchBankGivesEvidenceWhereItLeavesTheFloor)
{
  // The ditch west of the depot (recording row_zachod): terrain under the lidar every 0.25 m from
  // the robot stopped 1 m before the edge, from the terrain grid of the world (1 m cells). The bank
  // steepens from 2 deg to 40 deg over a few metres. Where every earlier point allows one step and
  // the slope, the terrain first lies below the floor at 2.525 m from the lidar (found on this
  // profile every millimetre). The hits are 8 cm apart there, so the lip is the hit at 2.45 m.
  static const std::vector<double> heights = {
    -0.030, -0.049, -0.072, -0.098, -0.125, -0.156, -0.209, -0.285, -0.362, -0.441, -0.529,
    -0.650, -0.775, -0.903, -1.039, -1.223, -1.414, -1.608, -1.804, -2.012, -2.226, -2.440,
    -2.655, -2.828, -2.926, -3.005, -3.065, -3.085, -2.920, -2.757, -2.595, -2.435, -2.291};
  const double spacing = 0.25;
  const double leaves_the_floor = 2.525;
  const auto bank = [spacing](const double rho) {
    const double index = std::clamp(rho / spacing, 0.0, static_cast<double>(heights.size() - 1));
    const std::size_t below = std::min(static_cast<std::size_t>(index), heights.size() - 2);
    const double fraction = index - static_cast<double>(below);
    return heights[below] + fraction * (heights[below + 1] - heights[below]);
  };

  const auto column = RealScaleColumn(bank);

  const negative_obstacle_layer::ClassifiedColumn classified = ClassifyRealScaleColumn(column);

  ASSERT_FALSE(classified.evidence.empty());
  EXPECT_DOUBLE_EQ(LastHitBefore(column, leaves_the_floor), FirstEvidenceLip(classified));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
