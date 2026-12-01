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

#include "negative_obstacle_layer/core/passable_ground.hpp"

#include <cmath>
#include <limits>
#include <vector>

#include "negative_obstacle_layer/core/column_point.hpp"
#include "negative_obstacle_layer/core/traversability_limits.hpp"

namespace negative_obstacle_layer
{

PassableGround::PassableGround(const ColumnPoint & start_lip, const TraversabilityLimits & limits)
: max_slope_tan_(std::tan(limits.max_slope)),
  step_reach_(
    max_slope_tan_ > 0.0 ? limits.max_step_down / max_slope_tan_
                         : std::numeric_limits<double>::infinity())
{
  recent_.push_back(start_lip);
}

void PassableGround::Add(const ColumnPoint & ground)
{
  recent_.push_back(ground);

  // A point more than step_reach_ behind the lip floors everything beyond the lip with its slope
  // alone. All slopes have the same angle, so only the highest of them can be the floor.
  while (recent_.front().rho < ground.rho - step_reach_) {
    const ColumnPoint & older = recent_.front();
    const auto slope_height = [this](const ColumnPoint & p) {
      return p.z + p.rho * max_slope_tan_;
    };
    if (!highest_older_slope_ || slope_height(older) > slope_height(*highest_older_slope_)) {
      highest_older_slope_ = older;
    }
    recent_.pop_front();
  }
}

void PassableGround::RestartFrom(const ColumnPoint & lip)
{
  recent_.clear();
  recent_.push_back(lip);
  highest_older_slope_.reset();
}

const ColumnPoint & PassableGround::Lip() const { return recent_.back(); }

std::vector<ColumnPoint> PassableGround::FloorSettingGround() const
{
  std::vector<ColumnPoint> floor_setting_ground(recent_.begin(), recent_.end());
  if (highest_older_slope_) {
    floor_setting_ground.push_back(*highest_older_slope_);
  }
  return floor_setting_ground;
}

}  // namespace negative_obstacle_layer
