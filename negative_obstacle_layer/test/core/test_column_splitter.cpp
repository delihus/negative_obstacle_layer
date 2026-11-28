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

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/azimuth_column.hpp"
#include "negative_obstacle_layer/core/cloud_point.hpp"
#include "negative_obstacle_layer/core/column_splitter.hpp"
#include "negative_obstacle_layer/core/crop_window.hpp"
#include "utils/simple_robot.hpp"

// The cases below are drawn from above in column_cases.svg next to this file.

// Four columns of 90 deg, one per quarter around the sensor, starting at -180 deg:
//   column 0: -180 to -90 deg, column 1: -90 to 0 deg, column 2: 0 to 90 deg, column 3: 90 to 180.
// Points use the 3-4-5 triangle, so each lies 5 m from the sensor.
constexpr double kQuarterTurn = M_PI / 2.0;
constexpr std::size_t kQuarterCount = 4;

// A local costmap of 10 x 10 m with the sensor in the middle
constexpr negative_obstacle_layer::CropWindow kWindow{-5.0, 5.0, -5.0, 5.0};

constexpr double kGroundHeight = -kSensorHeight;

TEST(TestColumnSplitter, WidthIsRoundedToFillTheFullTurn)
{
  // 360 / 100 = 3.6 columns, rounded to 4 columns of 90 deg
  const double requested_width = 100.0 * M_PI / 180.0;

  const negative_obstacle_layer::ColumnSplitter splitter(requested_width);

  EXPECT_EQ(kQuarterCount, splitter.ColumnCount());
  EXPECT_NEAR(kQuarterTurn, splitter.ColumnWidth(), kRoundingTolerance);
}

TEST(TestColumnSplitter, EmptyFrameGivesAllColumnsEmpty)
{
  const negative_obstacle_layer::ColumnSplitter splitter(kQuarterTurn);

  const std::vector<negative_obstacle_layer::AzimuthColumn> columns = splitter.Split({}, kWindow);

  ASSERT_EQ(kQuarterCount, columns.size());
  const double expected_azimuths[] = {-135.0, -45.0, 45.0, 135.0};
  for (std::size_t i = 0; i < kQuarterCount; ++i) {
    EXPECT_NEAR(expected_azimuths[i] * M_PI / 180.0, columns[i].azimuth, kRoundingTolerance);
    EXPECT_TRUE(columns[i].points.empty());
  }
}

TEST(TestColumnSplitter, EachPointGoesToItsQuarter)
{
  const negative_obstacle_layer::ColumnSplitter splitter(kQuarterTurn);
  const std::vector<negative_obstacle_layer::CloudPoint> points = {
    {-3.0, -4.0, kGroundHeight},  // behind on the right: column 0
    {3.0, -4.0, kGroundHeight},   // ahead on the right: column 1
    {3.0, 4.0, kGroundHeight},    // ahead on the left: column 2
    {-3.0, 4.0, kGroundHeight},   // behind on the left: column 3
  };

  const std::vector<negative_obstacle_layer::AzimuthColumn> columns = splitter.Split(
    points, kWindow);

  ASSERT_EQ(kQuarterCount, columns.size());
  for (const negative_obstacle_layer::AzimuthColumn & column : columns) {
    ASSERT_EQ(1u, column.points.size());
    EXPECT_DOUBLE_EQ(5.0, column.points[0].rho);
    EXPECT_DOUBLE_EQ(kGroundHeight, column.points[0].z);
  }
}

TEST(TestColumnSplitter, PointStraightBehindGoesToColumnZero)
{
  // atan2 gives +180 deg for y = 0 and -180 deg for y = -0; both are the same direction
  const negative_obstacle_layer::ColumnSplitter splitter(kQuarterTurn);
  const std::vector<negative_obstacle_layer::CloudPoint> points = {
    {-3.0, 0.0, kGroundHeight}, {-4.0, -0.0, kGroundHeight}};

  const std::vector<negative_obstacle_layer::AzimuthColumn> columns = splitter.Split(
    points, kWindow);

  EXPECT_EQ(2u, columns[0].points.size());
}

TEST(TestColumnSplitter, PointsAreSortedByDistanceFromTheSensor)
{
  // Three points ahead on the left, at 5, 2.5 and 1.25 m, given out of order
  const negative_obstacle_layer::ColumnSplitter splitter(kQuarterTurn);
  const std::vector<negative_obstacle_layer::CloudPoint> points = {
    {1.5, 2.0, kGroundHeight}, {3.0, 4.0, kGroundHeight}, {0.75, 1.0, kGroundHeight}};

  const std::vector<negative_obstacle_layer::AzimuthColumn> columns = splitter.Split(
    points, kWindow);

  const std::vector<negative_obstacle_layer::ColumnPoint> & column = columns[2].points;
  ASSERT_EQ(3u, column.size());
  EXPECT_DOUBLE_EQ(1.25, column[0].rho);
  EXPECT_DOUBLE_EQ(2.5, column[1].rho);
  EXPECT_DOUBLE_EQ(5.0, column[2].rho);
}

TEST(TestColumnSplitter, PointsOutsideTheCostmapAreDropped)
{
  // Of a ray of points every metre straight ahead, only those up to the window edge at 5 m stay
  const negative_obstacle_layer::ColumnSplitter splitter(kQuarterTurn);
  std::vector<negative_obstacle_layer::CloudPoint> points;
  for (int x = 1; x <= 50; ++x) {
    points.push_back({static_cast<double>(x), -0.1, kGroundHeight});
  }

  const std::vector<negative_obstacle_layer::AzimuthColumn> columns = splitter.Split(
    points, kWindow);

  const std::vector<negative_obstacle_layer::ColumnPoint> & column = columns[1].points;
  ASSERT_EQ(5u, column.size());
  EXPECT_NEAR(5.0, column.back().rho, 0.01);
}

TEST(TestColumnSplitter, PointsWithNaNHeightAreDropped)
{
  const negative_obstacle_layer::ColumnSplitter splitter(kQuarterTurn);
  const std::vector<negative_obstacle_layer::CloudPoint> points = {{3.0, 4.0, NAN}};

  const std::vector<negative_obstacle_layer::AzimuthColumn> columns = splitter.Split(
    points, kWindow);

  EXPECT_TRUE(columns[2].points.empty());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
