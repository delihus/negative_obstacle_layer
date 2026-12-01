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

#include <optional>
#include <random>

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "utils/simple_robot.hpp"

// Every case below is drawn in test_cases.svg next to this file (panels 2 to 5), in the same order.
// The world of the simple robot with all its values is in ../utils/simple_robot.svg.

// Test hits start half a metre behind the lip and run every 10 cm to 10 m. Rays to flat ground
// beyond 8 m (4 m / 0.5) are shallower than the slope, so 10 m covers the whole range where drops
// differ from slopes.
constexpr double kFirstHitRho = kLipDistance + 0.5;
constexpr double kLastHitRho = 10.0;
constexpr double kHitSpacing = 0.1;

// Threshold no scene in these tests can reach; used to switch one evidence condition off
constexpr double kUnreachableThreshold = 100.0;

TEST(TestDropEvidenceFinder, NoisyFlatGroundGivesNoEvidence)
{
  // A point on flat ground needs a range error of at least 3 m (30 deviations) to give evidence,
  // so even 10 000 noisy points give none
  const int seed_for_repeatable_noise = 42;
  const int point_count = 10000;
  const double point_spacing = (kLastHitRho - kFirstHitRho) / point_count;
  const double unbiased_mean = 0.0;
  const negative_obstacle_layer::DropEvidenceFinder finder(NoisyLidarParams());
  std::mt19937 generator(seed_for_repeatable_noise);
  std::normal_distribution<double> range_error(unbiased_mean, kRangeNoise);

  for (int i = 0; i < point_count; ++i) {
    const double rho = kFirstHitRho + point_spacing * i;
    const negative_obstacle_layer::ColumnPoint hit = negative_obstacle_layer::MoveAlongRay(
      negative_obstacle_layer::ColumnPoint{rho, -kSensorHeight}, range_error(generator));
    EXPECT_FALSE(finder.Find(kLip, hit).has_value()) << "rho = " << rho;
  }
}

TEST(TestDropEvidenceFinder, Requirement04PassableStepGivesNoEvidence)
{
  // Step of 0.5 m, half of the 1 m limit
  const double passable_step_down = 0.5;
  const negative_obstacle_layer::DropEvidenceFinder finder(IdealLidarParams());

  for (double rho = kFirstHitRho; rho < kLastHitRho; rho += kHitSpacing) {
    const negative_obstacle_layer::ColumnPoint hit{rho, -kSensorHeight - passable_step_down};
    EXPECT_FALSE(finder.Find(kLip, hit).has_value()) << "rho = " << rho;
  }
}

TEST(TestDropEvidenceFinder, Requirement04PassableSlopeGivesNoEvidence)
{
  // Slope of 1 in 4, half as steep as the limit. The ideal lidar has no noise margin to hide
  // behind, so only the geometry keeps the points above the passability floor.
  const double passable_slope = 0.25;
  const negative_obstacle_layer::DropEvidenceFinder finder(IdealLidarParams());

  for (double rho = kFirstHitRho; rho < kLastHitRho; rho += kHitSpacing) {
    const negative_obstacle_layer::ColumnPoint hit{
      rho, -kSensorHeight - (rho - kLipDistance) * passable_slope};
    EXPECT_FALSE(finder.Find(kLip, hit).has_value()) << "rho = " << rho;
  }
}

TEST(TestDropEvidenceFinder, SlopeSteeperThanTheLimitGivesEvidence)
{
  // Slope of 1 in 1 (45 deg), twice as steep as the limit. Guards the test above: a finder that
  // never finds anything would pass it too.
  const double impassable_slope = 1.0;
  const negative_obstacle_layer::DropEvidenceFinder finder(IdealLidarParams());
  int evidence_count = 0;

  for (double rho = kFirstHitRho; rho < kLastHitRho; rho += kHitSpacing) {
    const negative_obstacle_layer::ColumnPoint hit{
      rho, -kSensorHeight - (rho - kLipDistance) * impassable_slope};
    evidence_count += finder.Find(kLip, hit).has_value() ? 1 : 0;
  }

  EXPECT_GT(evidence_count, 0);
}

TEST(TestDropEvidenceFinder, Requirement01DitchFloorGivesEvidence)
{
  // Ditch 3 m deep with a vertical wall at the lip, so its floor is 7 m below the sensor. The ray
  // at 45 deg passes 3 m below the sensor at the lip (over it) and hits the ditch floor at 7 m.
  // It goes below the passability floor at 5 m, where the step at -5 m ends, so 2 m of it lie
  // below. At 7 m the passability floor is at -6 m, 1 m above the hit.
  const negative_obstacle_layer::ColumnPoint hit{7.0, -7.0};
  const double expected_descent = 5.0;
  const double expected_length_below_passability_floor = 2.0;
  const double expected_depth_below_passability_floor = 1.0;
  const negative_obstacle_layer::DropEvidenceFinder finder(IdealLidarParams());

  const std::optional<negative_obstacle_layer::DropEvidence> evidence = finder.Find(kLip, hit);

  ASSERT_TRUE(evidence.has_value());
  EXPECT_DOUBLE_EQ(kLipDistance, evidence.value().lip_rho);
  EXPECT_NEAR(expected_descent, evidence.value().descent_rho, kRoundingTolerance);
  EXPECT_DOUBLE_EQ(hit.rho, evidence.value().end_rho);
  EXPECT_NEAR(expected_length_below_passability_floor, evidence.value().length, kRoundingTolerance);
  EXPECT_NEAR(expected_depth_below_passability_floor, evidence.value().depth, kRoundingTolerance);
}

TEST(TestDropEvidenceFinder, HitBeforeTheLipGivesNoEvidence)
{
  // A deep point closer than the lip is not behind it, whatever its height
  const negative_obstacle_layer::ColumnPoint hit{2.0, -8.0};
  const negative_obstacle_layer::DropEvidenceFinder finder(IdealLidarParams());

  EXPECT_FALSE(finder.Find(kLip, hit).has_value());
}

TEST(TestDropEvidenceFinder, ShallowRayFarFromTheRobotPassesOnLengthAlone)
{
  // Why: far from the robot rays are almost as shallow as the slope, so they sink below the
  // passability floor slowly. A far drop gives long but shallow evidence, and the length threshold
  // alone must catch it. The depth threshold is switched off, because this hit is exactly 0.5 m
  // deep.
  //
  // Ditch floor 9 m below the sensor, seen along the 3-4-5 ray at (12, -9). The ray meets the
  // slope at 10 m (see the passability floor tests), so 2 m of it lie below the passability floor.
  const negative_obstacle_layer::ColumnPoint hit{12.0, -9.0};
  const double expected_length_below_passability_floor = 2.0;
  negative_obstacle_layer::DropEvidenceFinderParams params = IdealLidarParams();
  params.min_evidence_depth = kUnreachableThreshold;

  const std::optional<negative_obstacle_layer::DropEvidence> evidence =
    negative_obstacle_layer::DropEvidenceFinder(params).Find(kLip, hit);
  ASSERT_TRUE(evidence.has_value());
  EXPECT_NEAR(expected_length_below_passability_floor, evidence.value().length, kRoundingTolerance);

  params.min_evidence_length = kUnreachableThreshold;
  EXPECT_FALSE(negative_obstacle_layer::DropEvidenceFinder(params).Find(kLip, hit).has_value());
}

TEST(TestDropEvidenceFinder, NoiseMarginCancelsWeakEvidence)
{
  // The same hit as above gives the ideal lidar evidence 2 m long and 0.5 m deep. The depth is the
  // difference of two measured heights, the lip seen at sin 0.8 below the horizontal and the hit at
  // sin 0.6, so with 0.1 m of range noise its noise is 0.1 m * sqrt(0.8^2 + 0.6^2) = 0.1 m. The
  // margin of 5 deviations is 0.5 m, and the hit is not deeper than that.
  const negative_obstacle_layer::ColumnPoint hit{12.0, -9.0};

  EXPECT_TRUE(
    negative_obstacle_layer::DropEvidenceFinder(IdealLidarParams()).Find(kLip, hit).has_value());
  EXPECT_FALSE(
    negative_obstacle_layer::DropEvidenceFinder(NoisyLidarParams()).Find(kLip, hit).has_value());
}

TEST(TestDropEvidenceFinder, SteepRayNearTheRobotPassesOnDepthAlone)
{
  // Why: near the robot rays are steep, so they reach the end soon after going below the
  // passability floor. A near drop gives short but deep evidence, and the depth threshold alone
  // must catch it.
  //
  // Wall 2 m down at a lip 1 m ahead. The ray 2 m down every metre passes over the lip at -2 m,
  // goes below the step at -5 m at 2.5 m and hits the bottom at (3, -6). Its part below the
  // passability floor is only 0.5 m long, under the 1 m threshold, but its end is 1 m deep, twice
  // the 0.5 m one.
  const negative_obstacle_layer::ColumnPoint near_lip{1.0, -kSensorHeight};
  const negative_obstacle_layer::ColumnPoint hit{3.0, -6.0};
  const double expected_length_below_passability_floor = 0.5;
  const double expected_depth_below_passability_floor = 1.0;
  negative_obstacle_layer::DropEvidenceFinderParams params = IdealLidarParams();

  const std::optional<negative_obstacle_layer::DropEvidence> evidence =
    negative_obstacle_layer::DropEvidenceFinder(params).Find(near_lip, hit);
  ASSERT_TRUE(evidence.has_value());
  EXPECT_DOUBLE_EQ(expected_length_below_passability_floor, evidence.value().length);
  EXPECT_DOUBLE_EQ(expected_depth_below_passability_floor, evidence.value().depth);

  params.min_evidence_depth = kUnreachableThreshold;
  EXPECT_FALSE(negative_obstacle_layer::DropEvidenceFinder(params).Find(near_lip, hit).has_value());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
