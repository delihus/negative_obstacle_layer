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

#include <optional>
#include <vector>

#include <Eigen/Core>

#include "gtest/gtest.h"

#include "negative_obstacle_layer/core/drop_detector.hpp"
#include "negative_obstacle_layer/core/drop_grid.hpp"

#include "utils/simple_robot.hpp"

using negative_obstacle_layer::CellState;
using negative_obstacle_layer::DropDetection;
using negative_obstacle_layer::DropGrid;
using negative_obstacle_layer::DropGridParams;

// The cases below are drawn in drop_grid_cases.svg next to this file.

// Round drop scores: a point cloud with evidence adds 2, a point cloud with ground takes 1 away.
// Above 3 a cell is a drop, so two point clouds of evidence make one. The limits are 5 and -2. A
// cell not seen again while the robot drives 5 m is forgotten.
const DropGridParams kSimpleGrid{2.0, 1.0, 3.0, 5.0, -2.0, 5.0};

// Distance driven for point clouds taken while the robot stands still
constexpr double kStandingStill = 0.0;

// Cells of 1 m, 10 x 10 of them, the lower left corner at (0, 0): the cell of a point is its
// coordinates rounded down
constexpr double kCellSize = 1.0;
const Eigen::Array2i kTenByTen(10, 10);

// Evidence over three cells in row 5: x from 2 to 4
const DropDetection kEvidenceAcrossThreeCells{{{{2.5, 5.5}, {4.5, 5.5}}}, {}};
const Eigen::Vector2d kInTheMiddleCell(3.5, 5.5);

// Ground in the same middle cell
const DropDetection kGroundInTheMiddleCell{{}, {kInTheMiddleCell}};

DropGrid SimpleGrid() { return DropGrid(kSimpleGrid, kCellSize, kTenByTen); }

TEST(TestDropGrid, NewGridKnowsNothing)
{
  const DropGrid grid = SimpleGrid();

  EXPECT_DOUBLE_EQ(0.0, *grid.Score(kInTheMiddleCell));
  EXPECT_EQ(CellState::kUnknown, grid.State(kInTheMiddleCell));
}

TEST(TestDropGrid, SeenGroundIsNoDrop)
{
  DropGrid grid = SimpleGrid();

  grid.Fuse(kGroundInTheMiddleCell, kStandingStill);

  EXPECT_EQ(CellState::kNoDrop, grid.State(kInTheMiddleCell));
  EXPECT_EQ(CellState::kUnknown, grid.State({5.5, 5.5}));
}

TEST(TestDropGrid, ACellBackAtZeroIsStillKnown)
{
  // One point cloud with evidence and two of ground: 2 - 1 - 1 = 0, the same score as a new cell,
  // but the cell has been seen and is no drop
  DropGrid grid = SimpleGrid();

  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kGroundInTheMiddleCell, kStandingStill);
  grid.Fuse(kGroundInTheMiddleCell, kStandingStill);

  EXPECT_DOUBLE_EQ(0.0, *grid.Score(kInTheMiddleCell));
  EXPECT_EQ(CellState::kNoDrop, grid.State(kInTheMiddleCell));
}

TEST(TestDropGrid, ADropStaysWhenItIsNoLongerSeen)
{
  // Point clouds that see nothing in the cell, e.g. when it is behind the robot, leave it as it is;
  // the robot stands still, so it never forgets
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);

  for (int cloud = 0; cloud < 10; ++cloud) {
    grid.Fuse(DropDetection{}, kStandingStill);
  }

  EXPECT_EQ(CellState::kDrop, grid.State(kInTheMiddleCell));
}

TEST(TestDropGrid, OneCloudWithEvidenceIsNotYetADrop)
{
  DropGrid grid = SimpleGrid();

  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);

  EXPECT_DOUBLE_EQ(2.0, *grid.Score({2.5, 5.5}));
  EXPECT_DOUBLE_EQ(2.0, *grid.Score(kInTheMiddleCell));
  EXPECT_DOUBLE_EQ(2.0, *grid.Score({4.5, 5.5}));
  EXPECT_FALSE(grid.IsDrop(kInTheMiddleCell));
}

TEST(TestDropGrid, TwoCloudsWithEvidenceMakeADrop)
{
  DropGrid grid = SimpleGrid();

  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);

  EXPECT_DOUBLE_EQ(4.0, *grid.Score(kInTheMiddleCell));
  EXPECT_TRUE(grid.IsDrop(kInTheMiddleCell));
  EXPECT_FALSE(grid.IsDrop({5.5, 5.5}));
}

TEST(TestDropGrid, TheUpperLimitSetsHowManyGroundCloudsClearADrop)
{
  // Three point clouds of evidence reach the limit of 5, not 6, so two point clouds of ground bring
  // the cell down to 3, which is no longer a drop
  DropGrid grid = SimpleGrid();
  for (int cloud = 0; cloud < 3; ++cloud) {
    grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  }

  grid.Fuse(kGroundInTheMiddleCell, kStandingStill);
  EXPECT_TRUE(grid.IsDrop(kInTheMiddleCell));

  grid.Fuse(kGroundInTheMiddleCell, kStandingStill);
  EXPECT_DOUBLE_EQ(3.0, *grid.Score(kInTheMiddleCell));
  EXPECT_FALSE(grid.IsDrop(kInTheMiddleCell));
}

TEST(TestDropGrid, GroundStopsAtTheLowerLimit)
{
  DropGrid grid = SimpleGrid();

  for (int cloud = 0; cloud < 5; ++cloud) {
    grid.Fuse(kGroundInTheMiddleCell, kStandingStill);
  }

  EXPECT_DOUBLE_EQ(-2.0, *grid.Score(kInTheMiddleCell));
}

TEST(TestDropGrid, EvidenceWinsOverGroundInTheSameCloud)
{
  // A ray can end on ground in a cell that another ray proves to be a drop
  DropGrid grid = SimpleGrid();

  grid.Fuse(DropDetection{kEvidenceAcrossThreeCells.evidence, {kInTheMiddleCell}}, kStandingStill);

  EXPECT_DOUBLE_EQ(2.0, *grid.Score(kInTheMiddleCell));
}

TEST(TestDropGrid, ACloudChangesACellOnlyOnce)
{
  // Two evidence segments and two ground points in one cell count as one point cloud with evidence
  DropGrid grid = SimpleGrid();
  const DropDetection crowded{
    {{{3.2, 5.5}, {3.8, 5.5}}, {{3.5, 5.2}, {3.5, 5.8}}}, {{3.1, 5.1}, {3.9, 5.9}}};

  grid.Fuse(crowded, kStandingStill);

  EXPECT_DOUBLE_EQ(2.0, *grid.Score(kInTheMiddleCell));
}

TEST(TestDropGrid, MovingTheGridKeepsWhatItAlreadyKnows)
{
  // The robot drives 3 m along x: the drop stays where it is in the costmap frame, the 3 columns
  // of cells that come in on the right are unknown and the left ones are gone
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);

  grid.MoveTo({3.0, 0.0});

  EXPECT_TRUE(grid.IsDrop(kInTheMiddleCell));
  EXPECT_FALSE(grid.Score({2.5, 5.5}).has_value());
  EXPECT_EQ(CellState::kUnknown, grid.State({12.5, 5.5}));
}

TEST(TestDropGrid, DrivingAlongADitchMapsTheCellsThatComeIn)
{
  // The robot drives 1 m along x per point cloud next to a ditch in row 5 of the costmap. Each
  // point cloud the lidar sees the ditch from 2 to 4 m ahead of the grid's left edge. The cells
  // that come in ahead are unknown until two point clouds have seen them; the ditch behind stays a
  // drop.
  DropGrid grid = SimpleGrid();
  for (int cloud = 0; cloud < 4; ++cloud) {
    const double x = cloud;
    grid.MoveTo({x, 0.0});
    const double distance_driven = x;
    grid.Fuse(DropDetection{{{{x + 2.5, 5.5}, {x + 4.5, 5.5}}}, {}}, distance_driven);
  }

  // Cells x 3..6 got evidence in at least two point clouds, x 7 only in the last one (no drop yet),
  // x 8 has not been seen; x 2 got one point cloud but has left the grid
  for (const double x : {3.5, 4.5, 5.5, 6.5}) {
    EXPECT_EQ(CellState::kDrop, grid.State({x, 5.5})) << "x = " << x;
  }
  EXPECT_EQ(CellState::kNoDrop, grid.State({7.5, 5.5}));
  EXPECT_EQ(CellState::kUnknown, grid.State({8.5, 5.5}));
}

TEST(TestDropGrid, OriginIsRoundedDownToWholeCells)
{
  DropGrid grid = SimpleGrid();

  grid.MoveTo({3.7, -0.2});

  EXPECT_DOUBLE_EQ(3.0, grid.Origin().x());
  EXPECT_DOUBLE_EQ(-1.0, grid.Origin().y());
}

TEST(TestDropGrid, EvidenceOutsideTheGridIsIgnored)
{
  // The segment runs from inside to 5 m beyond the right edge
  DropGrid grid = SimpleGrid();

  grid.Fuse(DropDetection{{{{8.5, 5.5}, {15.0, 5.5}}}, {}}, kStandingStill);

  EXPECT_DOUBLE_EQ(2.0, *grid.Score({9.5, 5.5}));
  EXPECT_FALSE(grid.Score({12.5, 5.5}).has_value());
}

TEST(TestDropGrid, ADropIsForgottenAfterDrivingTheMemoryDistance)
{
  // Seen at 0 m; still remembered at exactly 5 m driven, unknown at 5.5 m
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);

  grid.Fuse(DropDetection{}, 5.0);
  EXPECT_EQ(CellState::kDrop, grid.State(kInTheMiddleCell));

  grid.Fuse(DropDetection{}, 5.5);
  EXPECT_EQ(CellState::kUnknown, grid.State(kInTheMiddleCell));
  EXPECT_DOUBLE_EQ(0.0, *grid.Score(kInTheMiddleCell));
}

TEST(TestDropGrid, SeeingACellAgainRenewsItsMemory)
{
  // Seen again at 4 m, so at 8 m it was seen only 4 m ago; forgotten after 9 m
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kEvidenceAcrossThreeCells, 4.0);

  grid.Fuse(DropDetection{}, 8.0);
  EXPECT_EQ(CellState::kDrop, grid.State(kInTheMiddleCell));

  grid.Fuse(DropDetection{}, 9.5);
  EXPECT_EQ(CellState::kUnknown, grid.State(kInTheMiddleCell));
}

TEST(TestDropGrid, AForgottenCellStartsFromNothing)
{
  // After it is forgotten, one point cloud with evidence gives 2 again, not a drop
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(DropDetection{}, 6.0);

  grid.Fuse(kEvidenceAcrossThreeCells, 6.0);

  EXPECT_DOUBLE_EQ(2.0, *grid.Score(kInTheMiddleCell));
  EXPECT_EQ(CellState::kNoDrop, grid.State(kInTheMiddleCell));
}

TEST(TestDropGrid, CellsUnderTheRobotArePassable)
{
  // A drop over x from 2 to 5 in row 5, then the robot stands on x from 3 to 5, rows 5 and 6 (drawn
  // in footprint_cases.svg). The robot stands there, so the two drop cells under it drop to the
  // lower limit and the unseen cells in row 6 become known ground. The drop cell at x = 2 to 3 is
  // not under the robot and stays.
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  const std::vector<Eigen::Vector2d> footprint = {{3.0, 5.0}, {5.0, 5.0}, {5.0, 7.0}, {3.0, 7.0}};

  grid.MarkPassable(footprint, kStandingStill);

  EXPECT_EQ(CellState::kDrop, grid.State({2.5, 5.5}));
  EXPECT_EQ(CellState::kNoDrop, grid.State({3.5, 5.5}));
  EXPECT_DOUBLE_EQ(kSimpleGrid.min_score, *grid.Score({4.5, 5.5}));
  EXPECT_EQ(CellState::kNoDrop, grid.State({3.5, 6.5}));
  EXPECT_EQ(CellState::kUnknown, grid.State({5.5, 6.5}));
}

TEST(TestDropGrid, NewParamsKeepWhatTheGridKnows)
{
  // A slider lowers the threshold from 3 to 1: the cell seen once (score 2) becomes a drop
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells, kStandingStill);
  DropGridParams lower_threshold = kSimpleGrid;
  lower_threshold.drop_threshold = 1.0;

  grid.SetParams(lower_threshold);

  EXPECT_DOUBLE_EQ(2.0, *grid.Score(kInTheMiddleCell));
  EXPECT_EQ(CellState::kDrop, grid.State(kInTheMiddleCell));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
