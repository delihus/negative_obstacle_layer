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

#include "negative_obstacle_layer/core/crop_window.hpp"

#include "negative_obstacle_layer/core/cloud_point.hpp"

namespace negative_obstacle_layer
{

bool CropWindow::Contains(const CloudPoint & point) const
{
  // Comparisons with NaN are false, so a point with a NaN coordinate stays outside
  return point.x >= min_x && point.x <= max_x && point.y >= min_y && point.y <= max_y;
}

}  // namespace negative_obstacle_layer
