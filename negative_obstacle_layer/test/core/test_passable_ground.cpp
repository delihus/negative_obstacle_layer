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

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/passable_ground.hpp"
#include "utils/simple_robot.hpp"

// The simple robot: a step of 1 m and a slope of 1 in 2, so a step still reaches 2 m beyond its
// point. The walk starts at the lip (3, -4). The cases are drawn in passable_ground_cases.svg next
// to this file.

using negative_obstacle_layer::ColumnPoint;
using negative_obstacle_layer::PassableGround;

std::vector<double> FloorSettingDistances(const PassableGround & ground)
{
  std::vector<double> distances;
  for (const ColumnPoint & point : ground.FloorSettingGround()) {
    distances.push_back(point.rho);
  }
  return distances;
}

TEST(TestPassableGround, StartsAtTheStartLip)
{
  const PassableGround ground(kLip, SimpleLimits());

  EXPECT_DOUBLE_EQ(kLipDistance, ground.Lip().rho);
  EXPECT_EQ(std::vector<double>{kLipDistance}, FloorSettingDistances(ground));
}

TEST(TestPassableGround, PointsWithinTheStepReachAllSetTheFloor)
{
  // Ground every metre up to 5 m: all points lie at most 2 m behind the lip
  PassableGround ground(kLip, SimpleLimits());
  ground.Add({4.0, -4.0});
  ground.Add({5.0, -4.0});

  EXPECT_DOUBLE_EQ(5.0, ground.Lip().rho);
  EXPECT_EQ((std::vector<double>{3.0, 4.0, 5.0}), FloorSettingDistances(ground));
}

TEST(TestPassableGround, OlderPointsLeaveOnlyTheHighestSlope)
{
  // Ground at 4 m is 1 m higher than at 3 m. With the lip at 7 m both are more than 2 m behind, so
  // their floors beyond the lip are their slopes alone, z - (rho - rho_g) / 2. The one from 4 m
  // lies 1.5 m higher (-3 + 4 / 2 = -1 against -4 + 3 / 2 = -2.5), so it is the only older point
  // left.
  PassableGround ground(kLip, SimpleLimits());
  ground.Add({4.0, -3.0});
  ground.Add({6.0, -4.0});
  ground.Add({7.0, -4.0});

  EXPECT_EQ((std::vector<double>{6.0, 7.0, 4.0}), FloorSettingDistances(ground));
}

TEST(TestPassableGround, RestartForgetsTheGroundBefore)
{
  PassableGround ground(kLip, SimpleLimits());
  ground.Add({4.0, -4.0});

  ground.RestartFrom({8.0, -4.0});

  EXPECT_DOUBLE_EQ(8.0, ground.Lip().rho);
  EXPECT_EQ(std::vector<double>{8.0}, FloorSettingDistances(ground));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
