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

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/passability_floor.hpp"
#include "utils/simple_robot.hpp"

// Every case below is drawn in test_cases.svg next to this file (panel 1), in the same order.
// The world of the simple robot with all its values is in ../utils/simple_robot.svg.

// Lip 3 m ahead, 4 m below the sensor: the step part of the floor ends at 3 + 1 / 0.5 = 5 m
constexpr double kStepEndDistance = 5.0;

TEST(TestPassabilityFloor, SteepRayDescendsOnStep)
{
  // Ray 5 m down every 4 m: at the lip it is 3.75 m below the sensor, so it passes over the lip.
  // It reaches the step at -5 m at 4 m, before the step ends at 5 m.
  const double steep_ray_slope = 1.25;
  const double expected_descent = 4.0;
  const negative_obstacle_layer::PassabilityFloor passability_floor(kLip, SimpleLimits());

  const std::optional<double> descent = passability_floor.DescentDistance(steep_ray_slope);

  ASSERT_TRUE(descent.has_value());
  EXPECT_DOUBLE_EQ(expected_descent, descent.value());
}

TEST(TestPassabilityFloor, ShallowRayDescendsOnSlope)
{
  // Ray 3 m down every 4 m, steeper than the slope of 1 in 2. At the step end it is still at
  // -3.75 m, above the step. It meets the slope at 10 m, where both are 7.5 m below the sensor.
  const double shallow_ray_slope = 0.75;
  const double expected_descent = 10.0;
  const double expected_height = -7.5;
  const negative_obstacle_layer::PassabilityFloor passability_floor(kLip, SimpleLimits());

  const std::optional<double> descent = passability_floor.DescentDistance(shallow_ray_slope);

  ASSERT_TRUE(descent.has_value());
  EXPECT_NEAR(expected_descent, descent.value(), kRoundingTolerance);
  EXPECT_NEAR(expected_height, passability_floor.HeightAt(descent.value()), kRoundingTolerance);
}

TEST(TestPassabilityFloor, RayNotSteeperThanSlopeNeverDescends)
{
  // Ray 0.4 m down every metre, shallower than the slope of 0.5: the ray and the floor drift apart
  const double ray_slope_below_limit = 0.4;
  const negative_obstacle_layer::PassabilityFloor passability_floor(kLip, SimpleLimits());

  EXPECT_FALSE(passability_floor.DescentDistance(ray_slope_below_limit).has_value());
}

TEST(TestPassabilityFloor, StepThenSlope)
{
  // 1 m behind the lip the floor is on the step, 1 m under the lip. At 4 m behind it, past the
  // step end, it is on the slope: 4 m at 1 in 2 gives 2 m under the lip.
  const double on_step = 4.0;
  const double step_height = -5.0;
  const double on_slope = 7.0;
  const double slope_height = -6.0;
  const negative_obstacle_layer::PassabilityFloor passability_floor(kLip, SimpleLimits());

  EXPECT_DOUBLE_EQ(step_height, passability_floor.HeightAt(on_step));
  EXPECT_DOUBLE_EQ(step_height, passability_floor.HeightAt(kStepEndDistance));
  EXPECT_NEAR(slope_height, passability_floor.HeightAt(on_slope), kRoundingTolerance);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
