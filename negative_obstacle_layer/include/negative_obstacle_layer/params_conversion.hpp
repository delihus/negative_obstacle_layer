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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_PARAMS_CONVERSION_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_PARAMS_CONVERSION_HPP_

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"
#include "negative_obstacle_layer/negative_obstacle_layer_parameters.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Converts ROS parameters to the settings of the core library. Angles go from degrees in
 * the parameters to radians in the core.
 * @param params Parameters read by the listener generated from
 *   src/negative_obstacle_layer_parameters.yaml.
 * @return Settings of DropEvidenceFinder.
 */
DropEvidenceFinderParams ToDropEvidenceFinderParams(const Params & params);

/**
 * @brief Reads the width of an azimuth column for ColumnSplitter.
 * @param params Parameters read by the listener.
 * @return Column width [rad].
 */
double ToColumnWidth(const Params & params);

/**
 * @brief Reads the lower edge of the lidar field of view for DeadZone.
 * @param params Parameters read by the listener.
 * @return Lower edge of the field of view [rad].
 */
double ToLidarMinVerticalAngle(const Params & params);

/**
 * @brief Reads the upper edge of the lidar field of view for DeadZone.
 * @param params Parameters read by the listener.
 * @return Upper edge of the field of view [rad].
 */
double ToLidarMaxVerticalAngle(const Params & params);

/**
 * @brief Collects all settings of DropDetector.
 * @param params Parameters read by the listener.
 * @return Settings of DropDetector, angles in radians.
 */
DropDetectorParams ToDropDetectorParams(const Params & params);

/**
 * @brief Reads the drop score steps and limits for DropGrid.
 * @param params Parameters read by the listener.
 * @return Settings of DropGrid.
 */
DropGridParams ToDropGridParams(const Params & params);

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_PARAMS_CONVERSION_HPP_
