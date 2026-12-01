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

#include "negative_obstacle_layer/negative_obstacle_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <functional>
#include <memory>
#include <numeric>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/header.hpp"
#include "tf2/exceptions.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"
#include "negative_obstacle_layer/core/gravity_aligner.hpp"
#include "negative_obstacle_layer/params_conversion.hpp"
#include "negative_obstacle_layer/ros/conversions.hpp"

namespace negative_obstacle_layer
{

namespace
{

constexpr int kWarningPeriodMs = 5000;

// How long a point cloud waits for the TF of its time stamp
const rclcpp::Duration kTransformTimeout = rclcpp::Duration::from_seconds(0.1);

// Number of point clouds summed up in one timing report
constexpr std::size_t kTimingWindow = 50;

using Clock = std::chrono::steady_clock;

double MillisecondsSince(const Clock::time_point start)
{
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

// Value below which the given share of the values lies, e.g. 0.95 for the 95th percentile
double Percentile(std::vector<double> values, const double share)
{
  const std::size_t index = std::min(
    values.size() - 1, static_cast<std::size_t>(share * static_cast<double>(values.size())));
  std::nth_element(values.begin(), values.begin() + index, values.end());
  return values[index];
}

}  // namespace

NegativeObstacleNode::NegativeObstacleNode(const rclcpp::NodeOptions & options)
: Node("negative_obstacle_node", options)
{
  param_listener_ = std::make_shared<ParamListener>(get_node_parameters_interface());
  params_ = param_listener_->get_params();
  node_param_listener_ =
    std::make_shared<negative_obstacle_node::ParamListener>(get_node_parameters_interface());
  node_params_ = node_param_listener_->get_params();

  detector_ = std::make_unique<DropDetector>(ToDropDetectorParams(params_));
  const int cells = static_cast<int>(std::lround(node_params_.grid_size / node_params_.resolution));
  grid_ = std::make_unique<DropGrid>(
    ToDropGridParams(params_), node_params_.resolution, Eigen::Array2i(cells, cells));

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    params_.pointcloud_topic, rclcpp::SensorDataQoS(),
    std::bind(&NegativeObstacleNode::OnPointCloud, this, std::placeholders::_1));
  imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
    params_.imu_topic, rclcpp::SensorDataQoS(),
    std::bind(&NegativeObstacleNode::OnImu, this, std::placeholders::_1));

  costmap_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>("~/costmap", 1);
  drop_score_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>("~/drop_score", 1);
  ground_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/ground", 1);
  evidence_publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("~/evidence", 1);

  publish_timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / node_params_.publish_rate),
    std::bind(&NegativeObstacleNode::PublishMaps, this));
}

void NegativeObstacleNode::OnImu(const sensor_msgs::msg::Imu::ConstSharedPtr & imu)
{
  latest_imu_ = imu;
}

void NegativeObstacleNode::OnPointCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud)
{
  RefreshParams();
  if (!latest_imu_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningPeriodMs, "No IMU on %s yet, point clouds are skipped",
      params_.imu_topic.c_str());
    return;
  }

  CloudTiming timing{};
  const Clock::time_point start = Clock::now();
  Clock::time_point stage = start;

  Eigen::Vector2d base_position;
  Eigen::Vector3d footprint_in_base;
  const std::optional<GravityAligner> aligner = AlignerFor(
    *cloud, base_position, footprint_in_base);
  if (!aligner) {
    return;
  }
  timing.transforms = MillisecondsSince(stage);

  if (last_base_position_) {
    distance_driven_ += (base_position - *last_base_position_).norm();
  }
  last_base_position_ = base_position;

  stage = Clock::now();
  const std::vector<Eigen::Vector3d> points = ToPoints(*cloud);
  timing.points = points.size();
  timing.conversion = MillisecondsSince(stage);

  stage = Clock::now();
  const DropDetection detection = detector_->Detect(
    points, *aligner, footprint_in_base, base_position);
  timing.detection = MillisecondsSince(stage);

  // The grid is the square of grid_size around the robot; evidence beyond it is dropped there
  stage = Clock::now();
  const Eigen::Vector2d half_size = Eigen::Vector2d::Constant(node_params_.grid_size / 2.0);
  grid_->MoveTo(base_position - half_size);
  grid_->Fuse(detection, distance_driven_);
  timing.grid = MillisecondsSince(stage);
  last_cloud_time_ = now();

  if (params_.publish_debug) {
    std_msgs::msg::Header header;
    header.stamp = cloud->header.stamp;
    header.frame_id = node_params_.global_frame;
    ground_publisher_->publish(ToPointCloud(detection.ground, header));
    evidence_publisher_->publish(
      ToPointCloud(PointsAlong(detection.evidence, node_params_.resolution / 2.0), header));
  }
  timing.debug = MillisecondsSince(stage) - timing.grid;
  timing.total = MillisecondsSince(start);
  ReportTiming(timing);
}

void NegativeObstacleNode::ReportTiming(const CloudTiming & timing)
{
  timings_.push_back(timing);
  if (timings_.size() < kTimingWindow) {
    return;
  }

  std::vector<double> totals;
  CloudTiming mean{};
  for (const CloudTiming & t : timings_) {
    totals.push_back(t.total);
    mean.points += t.points;
    mean.transforms += t.transforms;
    mean.conversion += t.conversion;
    mean.detection += t.detection;
    mean.grid += t.grid;
    mean.debug += t.debug;
  }
  const double count = static_cast<double>(timings_.size());
  RCLCPP_INFO(
    get_logger(),
    "Point cloud callback over %zu clouds (%.0f points each): total mean %.1f ms, p95 %.1f ms, "
    "max %.1f ms; mean by stage: TF %.2f, conversion %.2f, detection %.2f, grid %.2f, debug %.2f "
    "ms",
    timings_.size(), static_cast<double>(mean.points) / count,
    std::accumulate(totals.begin(), totals.end(), 0.0) / count, Percentile(totals, 0.95),
    *std::max_element(totals.begin(), totals.end()), mean.transforms / count,
    mean.conversion / count, mean.detection / count, mean.grid / count, mean.debug / count);
  timings_.clear();
}

std::optional<GravityAligner> NegativeObstacleNode::AlignerFor(
  const sensor_msgs::msg::PointCloud2 & cloud, Eigen::Vector2d & base_position,
  Eigen::Vector3d & footprint_in_base)
{
  try {
    const Eigen::Isometry3d base_in_costmap = tf2::transformToEigen(tf_buffer_->lookupTransform(
      node_params_.global_frame, node_params_.robot_base_frame, cloud.header.stamp,
      kTransformTimeout));
    const Eigen::Isometry3d lidar_in_base = tf2::transformToEigen(tf_buffer_->lookupTransform(
      node_params_.robot_base_frame, cloud.header.frame_id, tf2::TimePointZero));
    const Eigen::Isometry3d imu_in_base = tf2::transformToEigen(tf_buffer_->lookupTransform(
      node_params_.robot_base_frame, latest_imu_->header.frame_id, tf2::TimePointZero));
    footprint_in_base = tf2::transformToEigen(tf_buffer_->lookupTransform(
                                                node_params_.robot_base_frame,
                                                params_.footprint_frame, tf2::TimePointZero))
                          .translation();

    base_position = base_in_costmap.translation().head<2>();
    return GravityAligner(
      lidar_in_base, BaseInGravity(latest_imu_->orientation, imu_in_base),
      Heading(base_in_costmap));
  } catch (const tf2::TransformException & exception) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), kWarningPeriodMs, "Point cloud skipped, no transform: %s",
      exception.what());
    return std::nullopt;
  }
}

void NegativeObstacleNode::PublishMaps()
{
  std_msgs::msg::Header header;
  header.stamp = now();
  header.frame_id = node_params_.global_frame;

  nav_msgs::msg::OccupancyGrid costmap = ToDropMap(*grid_, header);
  const bool current = last_cloud_time_ &&
                       (now() - *last_cloud_time_).seconds() <= params_.expected_update_rate;
  if (!current) {
    // No recent point cloud: nothing in the map can be trusted
    std::fill(costmap.data.begin(), costmap.data.end(), kUnknownCell);
  }
  costmap_publisher_->publish(costmap);

  if (params_.publish_debug) {
    drop_score_publisher_->publish(ToDropScoreMap(*grid_, header));
  }
}

void NegativeObstacleNode::RefreshParams()
{
  if (!param_listener_->is_old(params_)) {
    return;
  }
  params_ = param_listener_->get_params();
  detector_ = std::make_unique<DropDetector>(ToDropDetectorParams(params_));
  grid_->SetParams(ToDropGridParams(params_));
}

}  // namespace negative_obstacle_layer
