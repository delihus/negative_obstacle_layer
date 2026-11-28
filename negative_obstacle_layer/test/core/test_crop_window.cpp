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

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/cloud_point.hpp"
#include "negative_obstacle_layer/core/crop_window.hpp"

// The cases below are drawn from above in column_cases.svg next to this file.

// A local costmap of 10 x 10 m with the sensor in the middle
constexpr negative_obstacle_layer::CropWindow kWindow{-5.0, 5.0, -5.0, 5.0};

// The window keeps points at any height, so the tests use the height of flat ground below the
// simple robot's lidar
constexpr double kGroundHeight = -4.0;

TEST(TestCropWindow, KeepsPointsInsideAndOnTheEdges)
{
  EXPECT_TRUE(kWindow.Contains({3.0, 4.0, kGroundHeight}));
  EXPECT_TRUE(kWindow.Contains({5.0, 0.0, kGroundHeight}));
  EXPECT_TRUE(kWindow.Contains({0.0, -5.0, kGroundHeight}));
}

TEST(TestCropWindow, DropsPointsBeyondAnyEdge)
{
  EXPECT_FALSE(kWindow.Contains({6.0, 0.0, kGroundHeight}));
  EXPECT_FALSE(kWindow.Contains({-6.0, 0.0, kGroundHeight}));
  EXPECT_FALSE(kWindow.Contains({0.0, 6.0, kGroundHeight}));
  EXPECT_FALSE(kWindow.Contains({0.0, -6.0, kGroundHeight}));
}

TEST(TestCropWindow, KeepsTheCornerFurtherThanHalfTheWidth)
{
  // The costmap is a square, not a circle: its corner is 7.07 m from the sensor
  EXPECT_TRUE(kWindow.Contains({5.0, 5.0, kGroundHeight}));
}

TEST(TestCropWindow, KeepsPointsHighAboveAndDeepBelow)
{
  const double treetop = 20.0;
  const double quarry_floor = -30.0;

  EXPECT_TRUE(kWindow.Contains({3.0, 4.0, treetop}));
  EXPECT_TRUE(kWindow.Contains({3.0, 4.0, quarry_floor}));
}

TEST(TestCropWindow, DropsPointsWithNaNCoordinates)
{
  // Some lidar drivers mark missing returns with NaN
  EXPECT_FALSE(kWindow.Contains({NAN, 0.0, kGroundHeight}));
  EXPECT_FALSE(kWindow.Contains({0.0, NAN, kGroundHeight}));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
