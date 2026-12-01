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
#include <memory>
#include <vector>

#include "gtest/gtest.h"

#include "rclcpp/rclcpp.hpp"

#include "rcl_interfaces/msg/parameter_descriptor.hpp"

#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "negative_obstacle_layer/negative_obstacle_layer_parameters.hpp"
#include "negative_obstacle_layer/params_conversion.hpp"

class TestParamsConversion : public testing::Test
{
protected:
  // Round values inside the YAML bounds; read-only parameters can only be set at start-up
  static constexpr double kMaxStepDown = 0.5;
  static constexpr double kMaxSlopeDeg = 45.0;
  static constexpr double kRangeNoise = 0.05;
  static constexpr double kNoiseMargin = 2.0;
  static constexpr double kMinEvidenceLength = 0.5;
  static constexpr double kMinEvidenceDepth = 0.25;
  static constexpr double kColumnWidthDeg = 2.0;
  static constexpr double kLidarMinVerticalAngleDeg = -45.0;

  void SetUp() override
  {
    const std::vector<rclcpp::Parameter> overrides{
      rclcpp::Parameter("max_step_down", kMaxStepDown),
      rclcpp::Parameter("max_slope", kMaxSlopeDeg),
      rclcpp::Parameter("range_noise", kRangeNoise),
      rclcpp::Parameter("noise_margin", kNoiseMargin),
      rclcpp::Parameter("min_evidence_length", kMinEvidenceLength),
      rclcpp::Parameter("min_evidence_depth", kMinEvidenceDepth),
      rclcpp::Parameter("column_width", kColumnWidthDeg),
      rclcpp::Parameter("lidar_min_vertical_angle", kLidarMinVerticalAngleDeg)};
    node_ = std::make_shared<rclcpp::Node>(
      "test_params_conversion", rclcpp::NodeOptions().parameter_overrides(overrides));
    param_listener_ = std::make_shared<negative_obstacle_layer::ParamListener>(node_);
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<negative_obstacle_layer::ParamListener> param_listener_;
};

TEST_F(TestParamsConversion, ParametersReachTheCoreWithSlopeInRadians)
{
  // 45 deg is pi / 4 rad
  const double max_slope_rad = M_PI / 4.0;

  const negative_obstacle_layer::DropEvidenceFinderParams params =
    negative_obstacle_layer::ToDropEvidenceFinderParams(param_listener_->get_params());

  EXPECT_DOUBLE_EQ(kMaxStepDown, params.limits.max_step_down);
  EXPECT_DOUBLE_EQ(max_slope_rad, params.limits.max_slope);
  EXPECT_DOUBLE_EQ(kRangeNoise, params.range_noise);
  EXPECT_DOUBLE_EQ(kNoiseMargin, params.noise_margin);
  EXPECT_DOUBLE_EQ(kMinEvidenceLength, params.min_evidence_length);
  EXPECT_DOUBLE_EQ(kMinEvidenceDepth, params.min_evidence_depth);
}

TEST_F(TestParamsConversion, ColumnWidthReachesTheCoreInRadians)
{
  // 2 deg is pi / 90 rad
  const double column_width_rad = M_PI / 90.0;

  EXPECT_DOUBLE_EQ(
    column_width_rad, negative_obstacle_layer::ToColumnWidth(param_listener_->get_params()));
}

TEST_F(TestParamsConversion, LidarMinVerticalAngleReachesTheCoreInRadians)
{
  // -45 deg is -pi / 4 rad
  const double min_vertical_angle_rad = -M_PI / 4.0;

  EXPECT_DOUBLE_EQ(
    min_vertical_angle_rad,
    negative_obstacle_layer::ToLidarMinVerticalAngle(param_listener_->get_params()));
}

TEST_F(TestParamsConversion, DropDetectorGetsAllSettings)
{
  const negative_obstacle_layer::DropDetectorParams params =
    negative_obstacle_layer::ToDropDetectorParams(param_listener_->get_params());

  EXPECT_DOUBLE_EQ(kRangeNoise, params.evidence.range_noise);
  EXPECT_DOUBLE_EQ(M_PI / 90.0, params.column_width);
  EXPECT_DOUBLE_EQ(-M_PI / 4.0, params.lidar_min_vertical_angle);
  EXPECT_DOUBLE_EQ(52.0 * M_PI / 180.0, params.lidar_max_vertical_angle);
  EXPECT_DOUBLE_EQ(15.0, params.max_range);
}

TEST_F(TestParamsConversion, DropGridGetsTheDropScoreDefaults)
{
  // Defaults from the YAML: ln 7, ln 3, ln 9 and the two limits
  const negative_obstacle_layer::DropGridParams grid =
    negative_obstacle_layer::ToDropGridParams(param_listener_->get_params());

  EXPECT_DOUBLE_EQ(1.95, grid.evidence_step);
  EXPECT_DOUBLE_EQ(1.10, grid.ground_step);
  EXPECT_DOUBLE_EQ(2.20, grid.drop_threshold);
  EXPECT_DOUBLE_EQ(3.90, grid.max_score);
  EXPECT_DOUBLE_EQ(-2.0, grid.min_score);
  EXPECT_DOUBLE_EQ(1.0, grid.memory_distance);
}

TEST_F(TestParamsConversion, TunableParametersHaveSliderRanges)
{
  // bounds<> of min_evidence_depth in the YAML; rqt_reconfigure draws a slider over this range
  const double slider_from = 0.0;
  const double slider_to = 0.3;
  const std::size_t single_range = 1;

  const rcl_interfaces::msg::ParameterDescriptor descriptor =
    node_->describe_parameter("min_evidence_depth");

  ASSERT_EQ(single_range, descriptor.floating_point_range.size());
  EXPECT_DOUBLE_EQ(slider_from, descriptor.floating_point_range.front().from_value);
  EXPECT_DOUBLE_EQ(slider_to, descriptor.floating_point_range.front().to_value);
}

TEST_F(TestParamsConversion, ValueOutsideTheRangeIsRejected)
{
  // range_noise is bounded to 0.005-0.10 m; 1 m is ten times the upper bound
  const double range_noise_far_above_bound = 1.0;

  const rcl_interfaces::msg::SetParametersResult result =
    node_->set_parameter(rclcpp::Parameter("range_noise", range_noise_far_above_bound));

  EXPECT_FALSE(result.successful);
}

TEST_F(TestParamsConversion, RobotLimitsAreReadOnly)
{
  // A valid value inside the bounds, so only read_only can reject it
  const double valid_step_down = 0.2;

  const rcl_interfaces::msg::SetParametersResult result =
    node_->set_parameter(rclcpp::Parameter("max_step_down", valid_step_down));

  EXPECT_FALSE(result.successful);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
