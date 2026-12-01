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

#include "negative_obstacle_layer/core/drop_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/footprint.hpp"

namespace negative_obstacle_layer
{

namespace
{

// Moves the cells of a grid by whole cells. Cells that stay inside keep their values; cells that
// come in get new_cell_value.
template <typename Cells>
Cells Shifted(
  const Cells & cells, const Eigen::Array2i & shift_in_cells,
  const typename Cells::Scalar new_cell_value)
{
  const Eigen::Array2i size(cells.rows(), cells.cols());
  const Eigen::Array2i overlap = size - shift_in_cells.abs();
  Cells shifted = Cells::Constant(size.x(), size.y(), new_cell_value);
  if ((overlap > 0).all()) {
    // Moving the grid forward by n cells moves its old cell n to cell 0, and the other way round
    const Eigen::Array2i old_start = shift_in_cells.max(0);
    const Eigen::Array2i new_start = (-shift_in_cells).max(0);
    shifted.block(new_start.x(), new_start.y(), overlap.x(), overlap.y()) = cells.block(
      old_start.x(), old_start.y(), overlap.x(), overlap.y());
  }
  return shifted;
}

}  // namespace

DropGrid::DropGrid(const DropGridParams & params, double resolution, const Eigen::Array2i & size)
: params_(params),
  resolution_(resolution),
  origin_(Eigen::Vector2d::Zero()),
  score_grid_(Eigen::ArrayXXd::Zero(size.x(), size.y())),
  known_grid_(Eigen::ArrayXX<bool>::Constant(size.x(), size.y(), false)),
  seen_at_grid_(Eigen::ArrayXXd::Zero(size.x(), size.y()))
{
}

void DropGrid::MoveTo(const Eigen::Vector2d & origin)
{
  const Eigen::Vector2d new_origin = (origin.array() / resolution_).floor() * resolution_;
  const Eigen::Array2i shift_in_cells =
    ((new_origin - origin_).array() / resolution_).round().cast<int>();

  score_grid_ = Shifted(score_grid_, shift_in_cells, 0.0);
  known_grid_ = Shifted(known_grid_, shift_in_cells, false);
  seen_at_grid_ = Shifted(seen_at_grid_, shift_in_cells, 0.0);
  origin_ = new_origin;
}

void DropGrid::Fuse(const DropDetection & detection, const double distance_driven)
{
  // What this point cloud saw in each cell, at most one mark per cell
  MarkGrid cloud_marks = MarkGrid::Constant(score_grid_.rows(), score_grid_.cols(), kSawNothing);
  for (const Eigen::Vector2d & ground : detection.ground) {
    MarkCell(ground, kSawGround, cloud_marks);
  }
  for (const EvidenceSegment & segment : detection.evidence) {
    MarkCellsAlong(segment, cloud_marks);
  }

  UpdateScores(cloud_marks, distance_driven);
  ForgetCellsNotSeenSince(distance_driven);
}

void DropGrid::MarkPassable(
  const std::vector<Eigen::Vector2d> & footprint, const double distance_driven)
{
  for (int j = 0; j < score_grid_.cols(); ++j) {
    for (int i = 0; i < score_grid_.rows(); ++i) {
      const Eigen::Vector2d centre = origin_ + resolution_ * Eigen::Vector2d(i + 0.5, j + 0.5);
      if (InsideFootprint(footprint, centre)) {
        score_grid_(i, j) = params_.min_score;
        known_grid_(i, j) = true;
        seen_at_grid_(i, j) = distance_driven;
      }
    }
  }
}

void DropGrid::MarkCell(
  const Eigen::Vector2d & position, const std::uint8_t seen, MarkGrid & cloud_marks) const
{
  if (const std::optional<Eigen::Array2i> index = CellIndex(position)) {
    std::uint8_t & mark = cloud_marks(index->x(), index->y());
    mark = std::max(mark, seen);
  }
}

void DropGrid::MarkCellsAlong(const EvidenceSegment & segment, MarkGrid & cloud_marks) const
{
  // Points every half cell along the segment are close enough that no crossed cell is skipped
  const Eigen::Vector2d along = segment.to - segment.from;
  const int steps = std::max(1, static_cast<int>(std::ceil(2.0 * along.norm() / resolution_)));
  for (int step = 0; step <= steps; ++step) {
    MarkCell(segment.from + along * step / steps, kSawEvidence, cloud_marks);
  }
}

void DropGrid::UpdateScores(const MarkGrid & cloud_marks, const double distance_driven)
{
  // 1 in the cells where this point cloud saw evidence or ground, 0 elsewhere
  const Eigen::ArrayXXd saw_evidence = (cloud_marks == kSawEvidence).cast<double>();
  const Eigen::ArrayXXd saw_ground = (cloud_marks == kSawGround).cast<double>();
  score_grid_ = score_grid_ + params_.evidence_step * saw_evidence -
                params_.ground_step * saw_ground;
  score_grid_ = score_grid_.max(params_.min_score).min(params_.max_score);
  const auto seen_now = cloud_marks != kSawNothing;
  known_grid_ = known_grid_ || seen_now;
  seen_at_grid_ = seen_now.select(distance_driven, seen_at_grid_);
}

void DropGrid::ForgetCellsNotSeenSince(const double distance_driven)
{
  const auto forgotten = known_grid_ && (distance_driven - seen_at_grid_ > params_.memory_distance);
  score_grid_ = forgotten.select(0.0, score_grid_);
  known_grid_ = known_grid_ && !forgotten;
}

std::optional<double> DropGrid::Score(const Eigen::Vector2d & position) const
{
  const std::optional<Eigen::Array2i> index = CellIndex(position);
  if (!index) {
    return std::nullopt;
  }
  return score_grid_(index->x(), index->y());
}

CellState DropGrid::State(const Eigen::Vector2d & position) const
{
  const std::optional<Eigen::Array2i> index = CellIndex(position);
  return index ? StateAt(*index) : CellState::kUnknown;
}

CellState DropGrid::StateAt(const Eigen::Array2i & index) const
{
  if (!known_grid_(index.x(), index.y())) {
    return CellState::kUnknown;
  }
  if (score_grid_(index.x(), index.y()) > params_.drop_threshold) {
    return CellState::kDrop;
  }
  return CellState::kNoDrop;
}

bool DropGrid::IsDrop(const Eigen::Vector2d & position) const
{
  return State(position) == CellState::kDrop;
}

std::optional<Eigen::Array2i> DropGrid::CellIndex(const Eigen::Vector2d & position) const
{
  // Cell (i, j) covers [i, i + 1) cell sizes from the origin along x and [j, j + 1) along y
  const Eigen::Vector2d index = ((position - origin_) / resolution_).array().floor();

  // Indices of the grid run from (0, 0) to the last cell; NaN or an index outside is not contained
  const Eigen::AlignedBox2d grid_indices(
    Eigen::Vector2d::Zero(), Eigen::Vector2d(score_grid_.rows() - 1, score_grid_.cols() - 1));
  if (!grid_indices.contains(index)) {
    return std::nullopt;
  }
  return index.array().cast<int>();
}

}  // namespace negative_obstacle_layer
