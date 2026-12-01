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

#include "negative_obstacle_layer/params_conversion.hpp"

#include <cmath>

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"
#include "negative_obstacle_layer/negative_obstacle_layer_parameters.hpp"

namespace negative_obstacle_layer
{

DropEvidenceFinderParams ToDropEvidenceFinderParams(const Params & params)
{
  const TraversabilityLimits limits{params.max_step_down, params.max_slope * M_PI / 180.0};
  return DropEvidenceFinderParams{
    limits, params.range_noise, params.noise_margin, params.min_evidence_length,
    params.min_evidence_depth};
}

double ToColumnWidth(const Params & params) { return params.column_width * M_PI / 180.0; }

double ToLidarMinVerticalAngle(const Params & params)
{
  return params.lidar_min_vertical_angle * M_PI / 180.0;
}

double ToLidarMaxVerticalAngle(const Params & params)
{
  return params.lidar_max_vertical_angle * M_PI / 180.0;
}

DropDetectorParams ToDropDetectorParams(const Params & params)
{
  return DropDetectorParams{
    ToDropEvidenceFinderParams(params), ToColumnWidth(params), ToLidarMinVerticalAngle(params),
    ToLidarMaxVerticalAngle(params), params.max_range};
}

DropGridParams ToDropGridParams(const Params & params)
{
  return DropGridParams{params.drop_score_evidence,  params.drop_score_ground,
                        params.drop_score_threshold, params.drop_score_max,
                        params.drop_score_min,       params.memory_distance};
}

}  // namespace negative_obstacle_layer
