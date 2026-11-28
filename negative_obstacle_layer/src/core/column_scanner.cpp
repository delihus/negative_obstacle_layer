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

#include "negative_obstacle_layer/core/column_scanner.hpp"

#include <optional>
#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/drop_evidence_finder.hpp"

namespace negative_obstacle_layer
{

ColumnScanner::ColumnScanner(const DropEvidenceFinderParams & params) : finder_(params) {}

ColumnScan ColumnScanner::Scan(
  const std::vector<ColumnPoint> & points, const ColumnPoint & start_lip) const
{
  ColumnScan scan;
  ColumnPoint lip = start_lip;
  for (const ColumnPoint & point : points) {
    const std::optional<DropEvidence> evidence = finder_.Find(lip, point);
    if (evidence) {
      scan.evidence.push_back(*evidence);
    } else {
      scan.ground.push_back(point);
      lip = point;
    }
  }
  return scan;
}

}  // namespace negative_obstacle_layer
