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

#include "negative_obstacle_layer/ros/conversions.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/header.hpp"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"

namespace negative_obstacle_layer
{

namespace
{

// Empty map with the size, resolution and origin of the grid. OccupancyGrid stores the cells row
// by row along x: cell (i, j) is at i + j * width.
nav_msgs::msg::OccupancyGrid EmptyMap(const DropGrid & grid, const std_msgs::msg::Header & header)
{
  nav_msgs::msg::OccupancyGrid map;
  map.header = header;
  map.info.resolution = static_cast<float>(grid.Resolution());
  const Eigen::Array2i grid_size = grid.Size();
  map.info.width = static_cast<uint32_t>(grid_size.x());
  map.info.height = static_cast<uint32_t>(grid_size.y());
  map.info.origin.position.x = grid.Origin().x();
  map.info.origin.position.y = grid.Origin().y();
  map.info.origin.orientation.w = 1.0;
  map.data.assign(static_cast<std::size_t>(map.info.width) * map.info.height, kUnknownCell);
  return map;
}

std::size_t MapIndex(const nav_msgs::msg::OccupancyGrid & map, const int i, const int j)
{
  return static_cast<std::size_t>(i) + static_cast<std::size_t>(j) * map.info.width;
}

}  // namespace

std::vector<Eigen::Vector3d> ToPoints(const sensor_msgs::msg::PointCloud2 & cloud)
{
  std::vector<Eigen::Vector3d> points;
  points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    const Eigen::Vector3d point(*x, *y, *z);
    if (point.allFinite()) {
      points.push_back(point);
    }
  }
  return points;
}

Eigen::Quaterniond BaseInGravity(
  const geometry_msgs::msg::Quaternion & imu_orientation, const Eigen::Isometry3d & imu_in_base)
{
  const Eigen::Quaterniond imu_in_gravity(
    imu_orientation.w, imu_orientation.x, imu_orientation.y, imu_orientation.z);
  const Eigen::Quaterniond imu_rotation_in_base(imu_in_base.linear());
  return imu_in_gravity.normalized() * imu_rotation_in_base.inverse();
}

double Heading(const Eigen::Isometry3d & base_in_costmap)
{
  const Eigen::Matrix3d rotation = base_in_costmap.linear();
  return std::atan2(rotation(1, 0), rotation(0, 0));
}

nav_msgs::msg::OccupancyGrid ToDropMap(const DropGrid & grid, const std_msgs::msg::Header & header)
{
  nav_msgs::msg::OccupancyGrid map = EmptyMap(grid, header);
  const Eigen::Array2i grid_size = grid.Size();

  for (int j = 0; j < grid_size.y(); ++j) {
    for (int i = 0; i < grid_size.x(); ++i) {
      switch (grid.StateAt({i, j})) {
        case CellState::kDrop:
          map.data[MapIndex(map, i, j)] = kDropCell;
          break;
        case CellState::kNoDrop:
          map.data[MapIndex(map, i, j)] = kNoDropCell;
          break;
        case CellState::kUnknown:
          break;
      }
    }
  }
  return map;
}

nav_msgs::msg::OccupancyGrid ToDropScoreMap(
  const DropGrid & grid, const std_msgs::msg::Header & header)
{
  nav_msgs::msg::OccupancyGrid map = EmptyMap(grid, header);
  const double lowest = grid.Params().min_score;
  const double span = std::max(grid.Params().max_score - lowest, 1e-9);
  const Eigen::Array2i grid_size = grid.Size();
  const Eigen::ArrayXX<bool> & known = grid.KnownGrid();
  const Eigen::ArrayXXd & scores = grid.ScoreGrid();

  for (int j = 0; j < grid_size.y(); ++j) {
    for (int i = 0; i < grid_size.x(); ++i) {
      if (known(i, j)) {
        const double scaled = 100.0 * (scores(i, j) - lowest) / span;
        map.data[MapIndex(map, i, j)] = static_cast<int8_t>(std::lround(scaled));
      }
    }
  }
  return map;
}

sensor_msgs::msg::PointCloud2 ToPointCloud(
  const std::vector<Eigen::Vector2d> & positions, const std_msgs::msg::Header & header)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = header;
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(positions.size());
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");

  for (const Eigen::Vector2d & position : positions) {
    *x = static_cast<float>(position.x());
    *y = static_cast<float>(position.y());
    *z = 0.0F;
    ++x;
    ++y;
    ++z;
  }
  return cloud;
}

std::vector<Eigen::Vector2d> PointsAlong(
  const std::vector<EvidenceSegment> & segments, const double spacing)
{
  std::vector<Eigen::Vector2d> points;
  for (const EvidenceSegment & segment : segments) {
    const Eigen::Vector2d along = segment.to - segment.from;
    const int steps = std::max(1, static_cast<int>(std::ceil(along.norm() / spacing)));
    
    for (int step = 0; step <= steps; ++step) {
      points.push_back(segment.from + along * step / steps);
    }
  }
  return points;
}

}  // namespace negative_obstacle_layer
