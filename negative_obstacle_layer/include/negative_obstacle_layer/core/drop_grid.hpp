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

#include <Eigen/Core>

#include "negative_obstacle_layer/core/drop_detector.hpp"

namespace negative_obstacle_layer
{

/**
 * @brief How one frame changes the drop score of a cell of DropGrid.
 */
struct DropGridParams
{
  double evidence_step;   // Added for a frame with evidence in the cell
  double ground_step;     // Taken away for a frame with ground in the cell and no evidence
  double drop_threshold;  // The cell is a drop above this score
  double max_score;       // With ground_step it sets how many ground frames clear a drop
  double min_score;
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
 * @brief Grid in the costmap frame that gathers drop evidence over frames.
 *
 * Every cell holds a drop score: the log-odds that it is a drop, 0 when nothing is known. A frame
 * changes a cell at most once, however many rays end in it: up by evidence_step with evidence,
 * otherwise down by ground_step with a ground point. A single frame of evidence is not yet a drop;
 * with the default values two frames are. Time alone never clears a cell, only ground seen there
 * again. A cell that was seen stays known even when its score comes back to 0, so a cleared
 * drop is not mistaken for a cell nobody has looked at.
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
   * @brief Adds one frame of drop detection.
   */
  void Fuse(const DropDetection & detection);

  /**
   * @return Drop score of the cell under position, or nothing outside the grid.
   */
  std::optional<double> Score(const Eigen::Vector2d & position) const;

  /**
   * @return State of the cell under position; unknown outside the grid.
   */
  CellState State(const Eigen::Vector2d & position) const;

  bool IsDrop(const Eigen::Vector2d & position) const;

  const Eigen::Vector2d & Origin() const { return origin_; }
  double Resolution() const { return resolution_; }
  const Eigen::ArrayXXd & ScoreGrid() const { return score_grid_; }
  const Eigen::ArrayXX<bool> & KnownGrid() const { return known_grid_; }

private:
  // Grid of what one frame saw in each cell. Higher values win, so evidence wins over ground.
  using MarkGrid = Eigen::Array<std::uint8_t, Eigen::Dynamic, Eigen::Dynamic>;
  static constexpr std::uint8_t kSawNothing = 0;
  static constexpr std::uint8_t kSawGround = 1;
  static constexpr std::uint8_t kSawEvidence = 2;

  /**
   * @brief Marks the cell that contains position, unless it already has a higher mark.
   */
  void MarkCell(const Eigen::Vector2d & position, std::uint8_t seen, MarkGrid & frame_marks) const;

  /**
   * @brief Marks every cell an evidence segment crosses.
   */
  void MarkCellsAlong(const EvidenceSegment & segment, MarkGrid & frame_marks) const;

  /**
   * @brief Changes the scores of the marked cells, keeps them between the limits and remembers
   * the cells as known.
   */
  void UpdateScores(const MarkGrid & frame_marks);

  /**
   * @return Index (i, j) of the cell that contains position, or nothing outside the grid.
   */
  std::optional<Eigen::Array2i> CellIndex(const Eigen::Vector2d & position) const;

  const DropGridParams params_;
  const double resolution_;
  Eigen::Vector2d origin_;
  Eigen::ArrayXXd score_grid_;
  Eigen::ArrayXX<bool> known_grid_;  // Seen in at least one frame since the cell came into the grid
};

}  // namespace negative_obstacle_layer

#endif  // NEGATIVE_OBSTACLE_LAYER_NEGATIVE_OBSTACLE_LAYER_CORE_DROP_GRID_HPP_
