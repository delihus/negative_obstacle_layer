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

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "negative_obstacle_layer/core/azimuth_column.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief Splits the points of one frame into azimuth columns around the sensor.
 *
 * The full turn is divided into equal columns. The requested width is rounded so that a whole
 * number of columns fills the turn, e.g. 100 deg gives four columns of 90 deg. Column 0 starts at
 * -180 deg and the columns follow counterclockwise.
 *
 * Points come from GravityAligner: the sensor at the origin, z up, x and y along the costmap axes.
 *
 * Points outside the costmap window are dropped, so a long lidar range does not slow a frame down.
 * The window contains the sensor, so it cuts off only the far end of each column, and a missing
 * point is never evidence of a drop. A drop that is seen only beyond the window is missed, so the
 * window has to reach further than the distance at which drops must be confirmed.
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
   * @param points Points of one frame in the levelled frame.
   * @param window Area of the local costmap in x and y relative to the sensor [m]. Its edges belong
   * to it; a point with a NaN coordinate is never inside.
   * @return All columns in order, also the empty ones, each sorted by distance from the sensor.
   */
  std::vector<AzimuthColumn> Split(
    const std::vector<Eigen::Vector3d> & points, const Eigen::AlignedBox2d & window) const;

  std::size_t ColumnCount() const { return column_count_; }
  double ColumnWidth() const { return column_width_; }

private:
  std::size_t ColumnIndex(double azimuth) const;

  const std::size_t column_count_;
  const double column_width_;
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_COLUMN_SPLITTER_HPP_
