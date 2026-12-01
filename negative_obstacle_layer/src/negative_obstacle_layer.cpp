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

#include "negative_obstacle_layer/negative_obstacle_layer.hpp"

#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_eigen/tf2_eigen.hpp"

#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/header.hpp"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"
#include "negative_obstacle_layer/core/footprint.hpp"
#include "negative_obstacle_layer/core/gravity_aligner.hpp"
#include "negative_obstacle_layer/params_conversion.hpp"
#include "negative_obstacle_layer/ros/conversions.hpp"

namespace negative_obstacle_layer
{

namespace
{

constexpr int kWarningPeriodMs = 5000;
constexpr double kDefaultDropMargin = 0.30;

// How long a point cloud waits for the TF of its time stamp
const rclcpp::Duration kTransformTimeout = rclcpp::Duration::from_seconds(0.1);

}  // namespace

void NegativeObstacleLayer::onInitialize()
{
  const auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("NegativeObstacleLayer: the costmap node is gone");
  }
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("drop_margin", rclcpp::ParameterValue(kDefaultDropMargin));
  declareParameter("clear_footprint", rclcpp::ParameterValue(true));
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".drop_margin", drop_margin_);
  node->get_parameter(name_ + ".clear_footprint", clear_footprint_);

  param_listener_ = std::make_shared<ParamListener>(
    node->get_node_parameters_interface(), logger_, name_);
  params_ = param_listener_->get_params();

  global_frame_ = layered_costmap_->getGlobalFrameID();
  node->get_parameter("robot_base_frame", robot_base_frame_);

  detector_ = std::make_unique<DropDetector>(ToDropDetectorParams(params_));

  cloud_subscription_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    params_.pointcloud_topic, rclcpp::SensorDataQoS(),
    std::bind(&NegativeObstacleLayer::OnPointCloud, this, std::placeholders::_1));
  imu_subscription_ = node->create_subscription<sensor_msgs::msg::Imu>(
    params_.imu_topic, rclcpp::SensorDataQoS(),
    std::bind(&NegativeObstacleLayer::OnImu, this, std::placeholders::_1));
  ground_publisher_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(name_ + "/ground", 1);
  evidence_publisher_ = node->create_publisher<sensor_msgs::msg::PointCloud2>(
    name_ + "/evidence", 1);

  current_ = false;
  RCLCPP_INFO(
    logger_, "%s: drops from %s into %s, drop margin %.2f m, footprint %s", name_.c_str(),
    params_.pointcloud_topic.c_str(), global_frame_.c_str(), drop_margin_,
    clear_footprint_ ? "cleared" : "not cleared");
}

void NegativeObstacleLayer::activate()
{
  ground_publisher_->on_activate();
  evidence_publisher_->on_activate();
}

void NegativeObstacleLayer::deactivate()
{
  ground_publisher_->on_deactivate();
  evidence_publisher_->on_deactivate();
}

void NegativeObstacleLayer::reset()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  MakeGrid();
  current_ = false;
}

void NegativeObstacleLayer::matchSize()
{
  const std::lock_guard<std::mutex> lock(mutex_);
  MakeGrid();
}

void NegativeObstacleLayer::MakeGrid()
{
  const nav2_costmap_2d::Costmap2D * master = layered_costmap_->getCostmap();
  const Eigen::Array2i size(
    static_cast<int>(master->getSizeInCellsX()), static_cast<int>(master->getSizeInCellsY()));
  grid_ = std::make_unique<DropGrid>(ToDropGridParams(params_), master->getResolution(), size);
  grid_->MoveTo(Eigen::Vector2d(master->getOriginX(), master->getOriginY()));

  // Cells within drop_margin of a drop cell, as offsets in cells
  margin_offsets_.clear();
  const int reach = static_cast<int>(std::ceil(drop_margin_ / master->getResolution()));
  for (int dj = -reach; dj <= reach; ++dj) {
    for (int di = -reach; di <= reach; ++di) {
      if (std::hypot(di, dj) * master->getResolution() <= drop_margin_ + 1e-9) {
        margin_offsets_.emplace_back(di, dj);
      }
    }
  }
}

void NegativeObstacleLayer::OnImu(const sensor_msgs::msg::Imu::ConstSharedPtr & imu)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  latest_imu_ = imu;
}

void NegativeObstacleLayer::OnPointCloud(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  RefreshParams();
  if (!grid_) {
    return;
  }
  if (!latest_imu_) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, kWarningPeriodMs, "%s: no IMU on %s yet, point clouds are skipped",
      name_.c_str(), params_.imu_topic.c_str());
    return;
  }

  Eigen::Vector2d base_position;
  Eigen::Vector3d footprint_in_base;
  const std::optional<GravityAligner> aligner = AlignerFor(
    *cloud, base_position, footprint_in_base);
  if (!aligner) {
    return;
  }
  if (last_base_position_) {
    distance_driven_ += (base_position - *last_base_position_).norm();
  }
  last_base_position_ = base_position;

  const DropDetection detection = detector_->Detect(
    ToPoints(*cloud), *aligner, footprint_in_base, base_position);
  grid_->Fuse(detection, distance_driven_);
  last_cloud_time_ = clock_->now();

  if (params_.publish_debug && ground_publisher_->is_activated()) {
    std_msgs::msg::Header header;
    header.stamp = cloud->header.stamp;
    header.frame_id = global_frame_;
    ground_publisher_->publish(ToPointCloud(detection.ground, header));
    evidence_publisher_->publish(
      ToPointCloud(PointsAlong(detection.evidence, grid_->Resolution() / 2.0), header));
  }
}

std::optional<GravityAligner> NegativeObstacleLayer::AlignerFor(
  const sensor_msgs::msg::PointCloud2 & cloud, Eigen::Vector2d & base_position,
  Eigen::Vector3d & footprint_in_base)
{
  try {
    const Eigen::Isometry3d base_in_costmap = tf2::transformToEigen(tf_->lookupTransform(
      global_frame_, robot_base_frame_, cloud.header.stamp, kTransformTimeout));
    const Eigen::Isometry3d lidar_in_base = tf2::transformToEigen(
      tf_->lookupTransform(robot_base_frame_, cloud.header.frame_id, tf2::TimePointZero));
    const Eigen::Isometry3d imu_in_base = tf2::transformToEigen(
      tf_->lookupTransform(robot_base_frame_, latest_imu_->header.frame_id, tf2::TimePointZero));
    footprint_in_base =
      tf2::transformToEigen(
        tf_->lookupTransform(robot_base_frame_, params_.footprint_frame, tf2::TimePointZero))
        .translation();

    base_position = base_in_costmap.translation().head<2>();
    return GravityAligner(
      lidar_in_base, BaseInGravity(latest_imu_->orientation, imu_in_base),
      Heading(base_in_costmap));
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, kWarningPeriodMs, "%s: point cloud skipped, no transform: %s",
      name_.c_str(), exception.what());
    return std::nullopt;
  }
}

void NegativeObstacleLayer::RefreshParams()
{
  if (!param_listener_->is_old(params_)) {
    return;
  }
  params_ = param_listener_->get_params();
  detector_ = std::make_unique<DropDetector>(ToDropDetectorParams(params_));
  if (grid_) {
    grid_->SetParams(ToDropGridParams(params_));
  }
}

void NegativeObstacleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  const nav2_costmap_2d::Costmap2D * master = layered_costmap_->getCostmap();
  const Eigen::Array2i size(
    static_cast<int>(master->getSizeInCellsX()), static_cast<int>(master->getSizeInCellsY()));
  if (!grid_ || (grid_->Size() != size).any() || grid_->Resolution() != master->getResolution()) {
    MakeGrid();
  }
  grid_->MoveTo(Eigen::Vector2d(master->getOriginX(), master->getOriginY()));

  footprint_.clear();
  if (clear_footprint_) {
    const Eigen::Rotation2Dd rotation(robot_yaw);
    for (const geometry_msgs::msg::Point & corner : layered_costmap_->getFootprint()) {
      footprint_.push_back(
        Eigen::Vector2d(robot_x, robot_y) + rotation * Eigen::Vector2d(corner.x, corner.y));
    }
    grid_->MarkPassable(footprint_, distance_driven_);
  }

  current_ = last_cloud_time_ &&
             (clock_->now() - *last_cloud_time_).seconds() <= params_.expected_update_rate;
  if (!enabled_) {
    return;
  }

  // Drops come and go anywhere in the window, so the whole window is updated
  *min_x = std::min(*min_x, master->getOriginX());
  *min_y = std::min(*min_y, master->getOriginY());
  *max_x = std::max(*max_x, master->getOriginX() + master->getSizeInMetersX());
  *max_y = std::max(*max_y, master->getOriginY() + master->getSizeInMetersY());
}

void NegativeObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j, int max_i, int max_j)
{
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_ || !grid_) {
    return;
  }

  const int size_x = static_cast<int>(master_grid.getSizeInCellsX());
  const int size_y = static_cast<int>(master_grid.getSizeInCellsY());
  for (int j = 0; j < size_y; ++j) {
    for (int i = 0; i < size_x; ++i) {
      if (grid_->StateAt({i, j}) != CellState::kDrop) {
        continue;
      }
      for (const Eigen::Array2i & offset : margin_offsets_) {
        const int mi = i + offset.x();
        const int mj = j + offset.y();
        if (mi < min_i || mi >= max_i || mj < min_j || mj >= max_j) {
          continue;
        }
        double wx = 0.0;
        double wy = 0.0;
        master_grid.mapToWorld(
          static_cast<unsigned int>(mi), static_cast<unsigned int>(mj), wx, wy);
        if (!InsideFootprint(footprint_, Eigen::Vector2d(wx, wy))) {
          master_grid.setCost(
            static_cast<unsigned int>(mi), static_cast<unsigned int>(mj),
            nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }
}

}  // namespace negative_obstacle_layer

PLUGINLIB_EXPORT_CLASS(negative_obstacle_layer::NegativeObstacleLayer, nav2_costmap_2d::Layer)
