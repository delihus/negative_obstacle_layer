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
#include <cstdint>
#include <limits>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "gtest/gtest.h"

#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/header.hpp"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"
#include "negative_obstacle_layer/ros/conversions.hpp"

namespace nol = negative_obstacle_layer;

constexpr double kTolerance = 1e-6;

// A Livox-like cloud: x, y, z, intensity (float) and ring (uint16), so x, y and z are not the only
// fields and the reader has to use their offsets
sensor_msgs::msg::PointCloud2 LivoxLikeCloud(const std::vector<Eigen::Vector3f> & points)
{
  sensor_msgs::msg::PointCloud2 cloud;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2Fields(
    5, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1, sensor_msgs::msg::PointField::FLOAT32,
    "z", 1, sensor_msgs::msg::PointField::FLOAT32, "intensity", 1,
    sensor_msgs::msg::PointField::FLOAT32, "ring", 1, sensor_msgs::msg::PointField::UINT16);
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
  sensor_msgs::PointCloud2Iterator<float> intensity(cloud, "intensity");
  for (const Eigen::Vector3f & point : points) {
    *x = point.x();
    *y = point.y();
    *z = point.z();
    *intensity = 77.0F;
    ++x;
    ++y;
    ++z;
    ++intensity;
  }
  return cloud;
}

geometry_msgs::msg::Quaternion ToMessage(const Eigen::Quaterniond & q)
{
  geometry_msgs::msg::Quaternion message;
  message.w = q.w();
  message.x = q.x();
  message.y = q.y();
  message.z = q.z();
  return message;
}

// Cells of 1 m, 3 x 2 of them, with the lower left corner at (10, 20)
nol::DropGrid ThreeByTwoGrid()
{
  const nol::DropGridParams params{2.0, 1.0, 3.0, 5.0, -2.0, 5.0};
  nol::DropGrid grid(params, 1.0, Eigen::Array2i(3, 2));
  grid.MoveTo({10.0, 20.0});
  return grid;
}

TEST(TestConversions, PointsAreReadFromALivoxLikeCloud)
{
  const sensor_msgs::msg::PointCloud2 cloud =
    LivoxLikeCloud({{3.0F, 4.0F, -4.0F}, {1.0F, 2.0F, 3.0F}});

  const std::vector<Eigen::Vector3d> points = nol::ToPoints(cloud);

  ASSERT_EQ(2u, points.size());
  EXPECT_TRUE(points[0].isApprox(Eigen::Vector3d(3.0, 4.0, -4.0)));
  EXPECT_TRUE(points[1].isApprox(Eigen::Vector3d(1.0, 2.0, 3.0)));
}

TEST(TestConversions, PointsWithoutAReturnAreSkipped)
{
  // The driver marks a ray without a return with NaN
  const float no_return = std::numeric_limits<float>::quiet_NaN();
  const sensor_msgs::msg::PointCloud2 cloud =
    LivoxLikeCloud({{3.0F, 4.0F, -4.0F}, {no_return, no_return, no_return}});

  EXPECT_EQ(1u, nol::ToPoints(cloud).size());
}

TEST(TestConversions, BaseInGravityTakesTheImuMountAway)
{
  // The IMU sits turned by 90 deg in the base; the base is level and faces the world x axis, so
  // the IMU reports the 90 deg turn of its mount and the base comes out level
  const Eigen::Quaterniond quarter_turn(Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()));
  Eigen::Isometry3d imu_in_base = Eigen::Isometry3d::Identity();
  imu_in_base.rotate(quarter_turn);

  const Eigen::Quaterniond base = nol::BaseInGravity(ToMessage(quarter_turn), imu_in_base);

  EXPECT_TRUE(base.isApprox(Eigen::Quaterniond::Identity(), kTolerance));
}

TEST(TestConversions, BaseInGravityKeepsTheTiltOfTheRobot)
{
  const Eigen::Quaterniond nose_down(
    Eigen::AngleAxisd(std::atan2(3.0, 4.0), Eigen::Vector3d::UnitY()));

  const Eigen::Quaterniond base = nol::BaseInGravity(
    ToMessage(nose_down), Eigen::Isometry3d::Identity());

  EXPECT_TRUE(base.isApprox(nose_down, kTolerance));
}

TEST(TestConversions, HeadingIsTheTurnAboutZ)
{
  Eigen::Isometry3d base_in_costmap = Eigen::Isometry3d::Identity();
  base_in_costmap.translate(Eigen::Vector3d(10.0, 20.0, 0.0));
  base_in_costmap.rotate(Eigen::AngleAxisd(M_PI / 6.0, Eigen::Vector3d::UnitZ()));

  EXPECT_NEAR(M_PI / 6.0, nol::Heading(base_in_costmap), kTolerance);
}

TEST(TestConversions, DropMapHasDropsNoDropsAndUnknownCells)
{
  // Two point clouds with evidence in cell (0, 0), one with ground in cell (1, 0); the rest unknown
  nol::DropGrid grid = ThreeByTwoGrid();
  const nol::DropDetection evidence{{{{10.5, 20.5}, {10.5, 20.5}}}, {}};
  grid.Fuse(evidence, 0.0);
  grid.Fuse(evidence, 0.0);
  grid.Fuse(nol::DropDetection{{}, {{11.5, 20.5}}}, 0.0);

  const nav_msgs::msg::OccupancyGrid map = nol::ToDropMap(grid, std_msgs::msg::Header());

  EXPECT_EQ(3u, map.info.width);
  EXPECT_EQ(2u, map.info.height);
  EXPECT_FLOAT_EQ(1.0F, map.info.resolution);
  EXPECT_DOUBLE_EQ(10.0, map.info.origin.position.x);
  EXPECT_DOUBLE_EQ(20.0, map.info.origin.position.y);
  const std::vector<int8_t> rows_along_x{nol::kDropCell,    nol::kNoDropCell,  nol::kUnknownCell,
                                         nol::kUnknownCell, nol::kUnknownCell, nol::kUnknownCell};
  EXPECT_EQ(rows_along_x, map.data);
}

TEST(TestConversions, DropScoreMapScalesTheScoreBetweenTheLimits)
{
  // Limits -2 and 5: one point cloud with evidence gives 2, which is 4 / 7 of the way, 57
  nol::DropGrid grid = ThreeByTwoGrid();
  grid.Fuse(nol::DropDetection{{{{10.5, 20.5}, {10.5, 20.5}}}, {}}, 0.0);

  const nav_msgs::msg::OccupancyGrid map = nol::ToDropScoreMap(grid, std_msgs::msg::Header());

  EXPECT_EQ(57, map.data[0]);
  EXPECT_EQ(nol::kUnknownCell, map.data[1]);
}

TEST(TestConversions, PositionsBecomeAPointCloudOnTheGround)
{
  const sensor_msgs::msg::PointCloud2 cloud = nol::ToPointCloud(
    {{1.0, 2.0}, {3.0, 4.0}}, std_msgs::msg::Header());

  const std::vector<Eigen::Vector3d> points = nol::ToPoints(cloud);
  ASSERT_EQ(2u, points.size());
  EXPECT_TRUE(points[1].isApprox(Eigen::Vector3d(3.0, 4.0, 0.0)));
}

TEST(TestConversions, EvidenceSegmentsAreSampledAtTheSpacing)
{
  // 1 m every 0.5 m: both ends and the middle
  const std::vector<Eigen::Vector2d> points = nol::PointsAlong({{{0.0, 0.0}, {1.0, 0.0}}}, 0.5);

  ASSERT_EQ(3u, points.size());
  EXPECT_TRUE(points[1].isApprox(Eigen::Vector2d(0.5, 0.0)));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
