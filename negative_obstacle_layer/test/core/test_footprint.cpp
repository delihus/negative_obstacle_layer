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

#include <Eigen/Core>

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/footprint.hpp"

using negative_obstacle_layer::InsideFootprint;

// The cases are drawn in footprint_cases.svg next to this file.

// A robot 4 m long and 2 m wide, centred at the origin and facing +x
const std::vector<Eigen::Vector2d> kRectangle = {
  {-2.0, -1.0}, {2.0, -1.0}, {2.0, 1.0}, {-2.0, 1.0}};

// The same kind of robot turned by 45 deg: a square with corners on the axes, 2 m from the centre
const std::vector<Eigen::Vector2d> kDiamond = {{2.0, 0.0}, {0.0, 2.0}, {-2.0, 0.0}, {0.0, -2.0}};

TEST(TestFootprint, CentreAndCornersOfTheRobotAreInside)
{
  EXPECT_TRUE(InsideFootprint(kRectangle, {0.0, 0.0}));
  EXPECT_TRUE(InsideFootprint(kRectangle, {1.9, 0.9}));
  EXPECT_TRUE(InsideFootprint(kRectangle, {-1.9, -0.9}));
}

TEST(TestFootprint, PointsJustOutsideAreOutside)
{
  EXPECT_FALSE(InsideFootprint(kRectangle, {2.1, 0.0}));
  EXPECT_FALSE(InsideFootprint(kRectangle, {0.0, 1.1}));
  EXPECT_FALSE(InsideFootprint(kRectangle, {-3.0, -3.0}));
}

TEST(TestFootprint, TurnedFootprintCutsTheCorners)
{
  // (1, 1) lies on the edge from (2, 0) to (0, 2), (0.9, 0.9) just inside, (1.1, 1.1) just outside
  EXPECT_TRUE(InsideFootprint(kDiamond, {0.9, 0.9}));
  EXPECT_FALSE(InsideFootprint(kDiamond, {1.1, 1.1}));
  EXPECT_TRUE(InsideFootprint(kDiamond, {1.9, 0.0}));
}

TEST(TestFootprint, TooFewCornersHaveNoInside)
{
  EXPECT_FALSE(InsideFootprint({}, {0.0, 0.0}));
  EXPECT_FALSE(InsideFootprint({{-1.0, 0.0}, {1.0, 0.0}}, {0.0, 0.0}));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
