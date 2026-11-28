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

#include "negative_obstacle_layer/core/column_splitter.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "negative_obstacle_layer/core/azimuth_column.hpp"
#include "negative_obstacle_layer/core/cloud_point.hpp"
#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/crop_window.hpp"

namespace negative_obstacle_layer
{

namespace
{

constexpr double kFullTurn = 2.0 * M_PI;

std::size_t WholeColumnCount(double column_width)
{
  const long count = std::lround(kFullTurn / column_width);
  return count > 1 ? static_cast<std::size_t>(count) : 1;
}

}  // namespace

ColumnSplitter::ColumnSplitter(double column_width)
: column_count_(WholeColumnCount(column_width)), column_width_(kFullTurn / column_count_)
{
}

std::vector<AzimuthColumn> ColumnSplitter::Split(
  const std::vector<CloudPoint> & points, const CropWindow & window) const
{
  std::vector<AzimuthColumn> columns(column_count_);
  for (std::size_t i = 0; i < column_count_; ++i) {
    columns[i].azimuth = -M_PI + (i + 0.5) * column_width_;
  }

  for (const CloudPoint & point : points) {
    if (!window.Contains(point) || !std::isfinite(point.z)) {
      continue;
    }
    const double azimuth = std::atan2(point.y, point.x);
    const double rho = std::hypot(point.x, point.y);
    columns[ColumnIndex(azimuth)].points.push_back(ColumnPoint{rho, point.z});
  }

  for (AzimuthColumn & column : columns) {
    std::sort(
      column.points.begin(), column.points.end(),
      [](const ColumnPoint & a, const ColumnPoint & b) { return a.rho < b.rho; });
  }
  return columns;
}

std::size_t ColumnSplitter::ColumnIndex(double azimuth) const
{
  const auto index = static_cast<std::size_t>(std::floor((azimuth + M_PI) / column_width_));

  // atan2 returns +180 deg for points straight behind on the negative x axis, the same direction
  // as -180 deg, so the index past the last column wraps to column 0
  return index < column_count_ ? index : 0;
}

}  // namespace negative_obstacle_layer
