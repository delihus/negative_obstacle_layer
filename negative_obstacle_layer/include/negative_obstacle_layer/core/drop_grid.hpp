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

#ifndef NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_GRID_HPP_
#define NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_GRID_HPP_

#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Core>

#include "negative_obstacle_layer/core/drop_detector.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief How one point cloud changes the drop score of a cell of DropGrid.
 */
struct DropGridParams
{
  double evidence_step;   // Added for a point cloud with evidence in the cell
  double ground_step;     // Taken away for a point cloud with ground in the cell and no evidence
  double drop_threshold;  // The cell is a drop above this score
  double max_score;       // With ground_step it sets how many ground point clouds clear a drop
  double min_score;
  double memory_distance;  // Distance driven after which a cell not seen again is unknown [m]
};

/**
 * @brief What the grid knows about a cell.
 */
enum class CellState {
  kUnknown,  // Never seen, or came into the grid when it moved
  kNoDrop,   // Seen, the drop score is at or below the threshold: no drop, or not yet
  kDrop,     // The drop score is above the threshold
};

/**
 * @brief Grid in the costmap frame that gathers drop evidence over point clouds.
 *
 * Every cell holds a drop score: the log-odds that it is a drop, 0 when nothing is known. A point
 * cloud changes a cell at most once, however many rays end in it: up by evidence_step with
 * evidence, otherwise down by ground_step with a ground point. A single point cloud with evidence
 * is not yet a drop; with the default values two point clouds are. Time alone never clears a cell,
 * only ground seen there again. A cell that was seen stays known even when its score comes back to
 * 0, so a cleared drop is not mistaken for a cell nobody has looked at.
 *
 * A cell not seen again while the robot drives memory_distance becomes unknown. Odometry drifts on
 * slopes, so an old drop would end up in the wrong place. Standing still never forgets anything.
 *
 * The grid moves with the robot like a rolling local costmap: cells that stay inside keep their
 * values, cells that come in are unknown.
 */
class DropGrid
{
public:
  /**
   * @param params Drop score steps and limits.
   * @param resolution Side of a cell [m], as in the costmap.
   * @param size Number of cells along x and y, as in the costmap.
   */
  DropGrid(const DropGridParams & params, double resolution, const Eigen::Array2i & size);

  /**
   * @brief Moves the grid so its lower left corner is at origin, rounded down to whole cells.
   * @param origin Lower left corner in the costmap frame [m].
   */
  void MoveTo(const Eigen::Vector2d & origin);

  /**
   * @brief Adds the drop detection of one point cloud and forgets the cells not seen for too long.
   * @param detection Drop detection of the point cloud.
   * @param distance_driven Total distance the robot has driven so far, from odometry [m].
   */
  void Fuse(const DropDetection & detection, double distance_driven);

  /**
   * @return Drop score of the cell under position, or nothing outside the grid.
   */
  std::optional<double> Score(const Eigen::Vector2d & position) const;

  /**
   * @return State of the cell under position; unknown outside the grid.
   */
  CellState State(const Eigen::Vector2d & position) const;

  /**
   * @return State of the cell with index (i, j), counted from the origin along x and y.
   */
  CellState StateAt(const Eigen::Array2i & index) const;

  bool IsDrop(const Eigen::Vector2d & position) const;

  /**
   * @brief Takes new score steps, limits and memory, e.g. from sliders. The cells keep what they
   * know; the new values apply from the next point cloud.
   */
  /**
   * @brief Marks the cells under the robot footprint as passable: the robot stands on them. Their
   * drop score drops to min_score, as after much ground, and they count as seen now.
   * @param footprint Corners of the footprint in the grid frame [m].
   * @param distance_driven Distance driven so far [m], as in Fuse.
   */
  void MarkPassable(const std::vector<Eigen::Vector2d> & footprint, double distance_driven);

  void SetParams(const DropGridParams & params) { params_ = params; }

  const DropGridParams & Params() const { return params_; }
  const Eigen::Vector2d & Origin() const { return origin_; }
  Eigen::Array2i Size() const
  {
    return Eigen::Array2i(
      static_cast<int>(score_grid_.rows()), static_cast<int>(score_grid_.cols()));
  }
  double Resolution() const { return resolution_; }
  const Eigen::ArrayXXd & ScoreGrid() const { return score_grid_; }
  const Eigen::ArrayXX<bool> & KnownGrid() const { return known_grid_; }

private:
  // Grid of what one point cloud saw in each cell. Higher values win, so evidence wins over ground.
  using MarkGrid = Eigen::Array<std::uint8_t, Eigen::Dynamic, Eigen::Dynamic>;
  static constexpr std::uint8_t kSawNothing = 0;
  static constexpr std::uint8_t kSawGround = 1;
  static constexpr std::uint8_t kSawEvidence = 2;

  /**
   * @brief Marks the cell that contains position, unless it already has a higher mark.
   */
  void MarkCell(const Eigen::Vector2d & position, std::uint8_t seen, MarkGrid & cloud_marks) const;

  /**
   * @brief Marks every cell an evidence segment crosses.
   */
  void MarkCellsAlong(const EvidenceSegment & segment, MarkGrid & cloud_marks) const;

  /**
   * @brief Changes the scores of the marked cells, keeps them between the limits and remembers
   * the cells as known, seen at distance_driven.
   */
  void UpdateScores(const MarkGrid & cloud_marks, double distance_driven);

  /**
   * @brief Makes the cells not seen in the last memory_distance driven unknown again.
   */
  void ForgetCellsNotSeenSince(double distance_driven);

  /**
   * @return Index (i, j) of the cell that contains position, or nothing outside the grid.
   */
  std::optional<Eigen::Array2i> CellIndex(const Eigen::Vector2d & position) const;

  DropGridParams params_;
  const double resolution_;
  Eigen::Vector2d origin_;
  Eigen::ArrayXXd score_grid_;
  Eigen::ArrayXX<bool>
    known_grid_;  // Seen in at least one point cloud since the cell came into the grid
  Eigen::ArrayXXd seen_at_grid_;  // Distance driven when the cell was last seen [m]
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_GRID_HPP_
