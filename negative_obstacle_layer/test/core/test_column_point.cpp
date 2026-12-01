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

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/column_point.hpp"

// Every case below is drawn in test_cases.svg next to this file (panel 6), in the same order.
// The world of the simple robot with all its values is in ../utils/simple_robot.svg.

TEST(TestColumnPoint, MoveAlongRayKeepsDirectionAndChangesRange)
{
  // 3-4-5 triangle: the point is 5 m from the sensor, so 1 m further scales it by 6 / 5
  const negative_obstacle_layer::ColumnPoint point{3.0, -4.0};
  const double move_away = 1.0;
  const double expected_scale = 6.0 / 5.0;

  const negative_obstacle_layer::ColumnPoint moved = negative_obstacle_layer::MoveAlongRay(
    point, move_away);

  EXPECT_DOUBLE_EQ(point.rho * expected_scale, moved.rho);
  EXPECT_DOUBLE_EQ(point.z * expected_scale, moved.z);
}

TEST(TestColumnPoint, MoveAlongRayNeverPassesTheSensor)
{
  // The point is 5 m from the sensor and is moved back by twice that
  const negative_obstacle_layer::ColumnPoint point{3.0, -4.0};
  const double move_back_past_sensor = -10.0;
  const negative_obstacle_layer::ColumnPoint sensor_origin{0.0, 0.0};

  const negative_obstacle_layer::ColumnPoint moved = negative_obstacle_layer::MoveAlongRay(
    point, move_back_past_sensor);

  EXPECT_DOUBLE_EQ(sensor_origin.rho, moved.rho);
  EXPECT_DOUBLE_EQ(sensor_origin.z, moved.z);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
