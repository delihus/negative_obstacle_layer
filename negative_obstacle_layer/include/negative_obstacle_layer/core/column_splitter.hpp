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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_SPLITTER_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_SPLITTER_HPP_

#include <cstddef>
#include <vector>

#include "negative_obstacle_layer/core/azimuth_column.hpp"
#include "negative_obstacle_layer/core/cloud_point.hpp"
#include "negative_obstacle_layer/core/crop_window.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Splits the points of one frame into azimuth columns around the sensor.
 *
 * The full turn is divided into equal columns. The requested width is rounded so that a whole
 * number of columns fills the turn, e.g. 100 deg gives four columns of 90 deg. Column 0 starts at
 * -180 deg and the columns follow counterclockwise.
 */
class ColumnSplitter
{
public:
  /**
   * @param column_width Requested width of a column [rad], larger than zero.
   */
  explicit ColumnSplitter(double column_width);

  /**
   * @brief Drops the points outside the window and puts the rest into columns.
   * @param points Points of one frame.
   * @param window Area of the local costmap relative to the sensor.
   * @return All columns in order, also the empty ones, each sorted by distance from the sensor.
   */
  std::vector<AzimuthColumn> Split(
    const std::vector<CloudPoint> & points, const CropWindow & window) const;

  std::size_t ColumnCount() const { return column_count_; }
  double ColumnWidth() const { return column_width_; }

private:
  std::size_t ColumnIndex(double azimuth) const;

  const std::size_t column_count_;
  const double column_width_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_SPLITTER_HPP_
