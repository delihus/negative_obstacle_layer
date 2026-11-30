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

// Round drop scores: a frame of evidence adds 2, a frame of ground takes 1 away. Above 3 a cell is
// a drop, so two frames of evidence make one. The limits are 5 and -2.
const DropGridParams kSimpleGrid{2.0, 1.0, 3.0, 5.0, -2.0};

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

  grid.Fuse(kGroundInTheMiddleCell);

  EXPECT_EQ(CellState::kNoDrop, grid.State(kInTheMiddleCell));
  EXPECT_EQ(CellState::kUnknown, grid.State({5.5, 5.5}));
}

TEST(TestDropGrid, ACellBackAtZeroIsStillKnown)
{
  // One frame of evidence and two of ground: 2 - 1 - 1 = 0, the same score as a new cell, but
  // the cell has been seen and is no drop
  DropGrid grid = SimpleGrid();

  grid.Fuse(kEvidenceAcrossThreeCells);
  grid.Fuse(kGroundInTheMiddleCell);
  grid.Fuse(kGroundInTheMiddleCell);

  EXPECT_DOUBLE_EQ(0.0, *grid.Score(kInTheMiddleCell));
  EXPECT_EQ(CellState::kNoDrop, grid.State(kInTheMiddleCell));
}

TEST(TestDropGrid, ADropStaysWhenItIsNoLongerSeen)
{
  // Frames that see nothing in the cell, e.g. when it is behind the robot, leave it as it is
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells);
  grid.Fuse(kEvidenceAcrossThreeCells);

  for (int frame = 0; frame < 10; ++frame) {
    grid.Fuse(DropDetection{});
  }

  EXPECT_EQ(CellState::kDrop, grid.State(kInTheMiddleCell));
}

TEST(TestDropGrid, OneFrameOfEvidenceIsNotYetADrop)
{
  DropGrid grid = SimpleGrid();

  grid.Fuse(kEvidenceAcrossThreeCells);

  EXPECT_DOUBLE_EQ(2.0, *grid.Score({2.5, 5.5}));
  EXPECT_DOUBLE_EQ(2.0, *grid.Score(kInTheMiddleCell));
  EXPECT_DOUBLE_EQ(2.0, *grid.Score({4.5, 5.5}));
  EXPECT_FALSE(grid.IsDrop(kInTheMiddleCell));
}

TEST(TestDropGrid, TwoFramesOfEvidenceMakeADrop)
{
  DropGrid grid = SimpleGrid();

  grid.Fuse(kEvidenceAcrossThreeCells);
  grid.Fuse(kEvidenceAcrossThreeCells);

  EXPECT_DOUBLE_EQ(4.0, *grid.Score(kInTheMiddleCell));
  EXPECT_TRUE(grid.IsDrop(kInTheMiddleCell));
  EXPECT_FALSE(grid.IsDrop({5.5, 5.5}));
}

TEST(TestDropGrid, TheUpperLimitSetsHowManyGroundFramesClearADrop)
{
  // Three frames of evidence reach the limit of 5, not 6, so two frames of ground bring the cell
  // down to 3, which is no longer a drop
  DropGrid grid = SimpleGrid();
  for (int frame = 0; frame < 3; ++frame) {
    grid.Fuse(kEvidenceAcrossThreeCells);
  }

  grid.Fuse(kGroundInTheMiddleCell);
  EXPECT_TRUE(grid.IsDrop(kInTheMiddleCell));

  grid.Fuse(kGroundInTheMiddleCell);
  EXPECT_DOUBLE_EQ(3.0, *grid.Score(kInTheMiddleCell));
  EXPECT_FALSE(grid.IsDrop(kInTheMiddleCell));
}

TEST(TestDropGrid, GroundStopsAtTheLowerLimit)
{
  DropGrid grid = SimpleGrid();

  for (int frame = 0; frame < 5; ++frame) {
    grid.Fuse(kGroundInTheMiddleCell);
  }

  EXPECT_DOUBLE_EQ(-2.0, *grid.Score(kInTheMiddleCell));
}

TEST(TestDropGrid, EvidenceWinsOverGroundInTheSameFrame)
{
  // A ray can end on ground in a cell that another ray proves to be a drop
  DropGrid grid = SimpleGrid();

  grid.Fuse(DropDetection{kEvidenceAcrossThreeCells.evidence, {kInTheMiddleCell}});

  EXPECT_DOUBLE_EQ(2.0, *grid.Score(kInTheMiddleCell));
}

TEST(TestDropGrid, AFrameChangesACellOnlyOnce)
{
  // Two evidence segments and two ground points in one cell count as one frame of evidence
  DropGrid grid = SimpleGrid();
  const DropDetection crowded{
    {{{3.2, 5.5}, {3.8, 5.5}}, {{3.5, 5.2}, {3.5, 5.8}}}, {{3.1, 5.1}, {3.9, 5.9}}};

  grid.Fuse(crowded);

  EXPECT_DOUBLE_EQ(2.0, *grid.Score(kInTheMiddleCell));
}

TEST(TestDropGrid, MovingTheGridKeepsWhatItAlreadyKnows)
{
  // The robot drives 3 m along x: the drop stays where it is in the costmap frame, the 3 columns
  // of cells that come in on the right are unknown and the left ones are gone
  DropGrid grid = SimpleGrid();
  grid.Fuse(kEvidenceAcrossThreeCells);
  grid.Fuse(kEvidenceAcrossThreeCells);

  grid.MoveTo({3.0, 0.0});

  EXPECT_TRUE(grid.IsDrop(kInTheMiddleCell));
  EXPECT_FALSE(grid.Score({2.5, 5.5}).has_value());
  EXPECT_EQ(CellState::kUnknown, grid.State({12.5, 5.5}));
}

TEST(TestDropGrid, DrivingAlongADitchMapsTheCellsThatComeIn)
{
  // The robot drives 1 m along x per frame next to a ditch in row 5 of the costmap. Each frame
  // the lidar sees the ditch from 2 to 4 m ahead of the grid's left edge. The cells that come in
  // ahead are unknown until two frames have seen them; the ditch behind stays a drop.
  DropGrid grid = SimpleGrid();
  for (int frame = 0; frame < 4; ++frame) {
    const double x = frame;
    grid.MoveTo({x, 0.0});
    grid.Fuse(DropDetection{{{{x + 2.5, 5.5}, {x + 4.5, 5.5}}}, {}});
  }

  // Cells x 3..6 got evidence in at least two frames, x 7 only in the last one (no drop yet),
  // x 8 has not been seen; x 2 got one frame but has left the grid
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

  grid.Fuse(DropDetection{{{{8.5, 5.5}, {15.0, 5.5}}}, {}});

  EXPECT_DOUBLE_EQ(2.0, *grid.Score({9.5, 5.5}));
  EXPECT_FALSE(grid.Score({12.5, 5.5}).has_value());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
