// Copyright (c) 2021, Samsung Research America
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
// limitations under the License. Reserved.

#include <algorithm>
#include <cmath>

#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_smac_planner/collision_checker.hpp"

namespace nav2_smac_planner
{

GridCollisionChecker::GridCollisionChecker(
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros,
  unsigned int num_quantizations,
  nav2::LifecycleNode::SharedPtr node)
: FootprintCollisionChecker(costmap_ros ? costmap_ros->getCostmap() : nullptr)
{
  if (node) {
    clock_ = node->get_clock();
    logger_ = node->get_logger();
  }

  // Convert number of regular bins into angles
  float bin_size = 2 * M_PI / static_cast<float>(num_quantizations);
  angles_.reserve(num_quantizations);
  for (unsigned int i = 0; i != num_quantizations; i++) {
    angles_.push_back(bin_size * i);
  }
}

// GridCollisionChecker::GridCollisionChecker(
//   nav2_costmap_2d::Costmap2D * costmap,
//   std::vector<float> & angles)
// : FootprintCollisionChecker(costmap),
//   angles_(angles)
// {
// }

void GridCollisionChecker::setFootprint(
  const nav2_costmap_2d::Footprint & footprint,
  const bool & radius,
  const double & possible_collision_cost)
{
  possible_collision_cost_ = static_cast<float>(possible_collision_cost);
  footprint_is_radius_ = radius;

  // Use radius, no caching or inflation field required
  if (radius) {
    return;
  }

  if (possible_collision_cost_ <= 0.0f) {
    RCLCPP_ERROR_THROTTLE(
      logger_, *clock_, 1000,
      "Inflation layer either not found or inflation is not set sufficiently for "
      "optimized non-circular collision checking capabilities. It is HIGHLY recommended to set"
      " the inflation radius to be at MINIMUM half of the robot's largest cross-section. See "
      "github.com/ros-planning/navigation2/tree/main/nav2_smac_planner#potential-fields"
      " for full instructions. This will substantially impact run-time performance.");
  }

  // No change, no updates required
  if (footprint == unoriented_footprint_) {
    return;
  }

  oriented_footprints_.clear();
  oriented_footprints_.reserve(angles_.size());
  double sin_th, cos_th;
  geometry_msgs::msg::Point new_pt;
  const unsigned int footprint_size = footprint.size();

  // Precompute the orientation bins for checking to use
  for (unsigned int i = 0; i != angles_.size(); i++) {
    sin_th = sin(angles_[i]);
    cos_th = cos(angles_[i]);
    nav2_costmap_2d::Footprint oriented_footprint;
    oriented_footprint.reserve(footprint_size);

    for (unsigned int j = 0; j < footprint_size; j++) {
      new_pt.x = footprint[j].x * cos_th - footprint[j].y * sin_th;
      new_pt.y = footprint[j].x * sin_th + footprint[j].y * cos_th;
      oriented_footprint.push_back(new_pt);
    }

    oriented_footprints_.push_back(oriented_footprint);
  }

  unoriented_footprint_ = footprint;
}

bool GridCollisionChecker::inCollision(
  const float & x,
  const float & y,
  const float & angle_bin,
  const bool & traverse_unknown)
{
  if (isPoseInCollision(x, y, angle_bin, traverse_unknown)) {
    return true;
  }
  if (use_clearance_cost_) {
    addClearanceCost(x, y, angle_bin);
  }
  return false;
}

bool GridCollisionChecker::isPoseInCollision(
  const float & x,
  const float & y,
  const float & angle_bin,
  const bool & traverse_unknown)
{
  // Check to make sure cell is inside the map
  if (outsideRange(costmap_->getSizeInCellsX(), x) ||
    outsideRange(costmap_->getSizeInCellsY(), y))
  {
    return true;
  }

  // Assumes setFootprint already set
  center_cost_ = static_cast<float>(costmap_->getCost(
      static_cast<unsigned int>(x), static_cast<unsigned int>(y)));

  // Lethal, or above the max cost outside of the start and goal relief zones. This is checked
  // from the cell center, rather than the continuous pose because its validity is a property of
  // the cell, like the cost is to keep consistency for any pose within a cell
  if (center_cost_ != UNKNOWN_COST &&
    exceedsMaxCost(
      center_cost_, std::floor(x) + 0.5f, std::floor(y) + 0.5f))
  {
    return true;
  }

  if (!footprint_is_radius_) {
    // if footprint, then we check for the footprint's points, but first see
    // if the robot is even potentially in an inscribed collision
    if (center_cost_ < possible_collision_cost_ && possible_collision_cost_ > 0.0f) {
      return false;
    }

    // If its unknown, no need to even check the footprint, its invalid
    if (center_cost_ == UNKNOWN_COST && !traverse_unknown) {
      return true;
    }

    // if possible inscribed, need to check actual footprint pose.
    // Use precomputed oriented footprints are done on initialization,
    // offset by translation value to collision check
    double wx, wy;
    costmap_->mapToWorldContinuous(x, y, wx, wy);
    geometry_msgs::msg::Point new_pt;
    const nav2_costmap_2d::Footprint & oriented_footprint = oriented_footprints_[angle_bin];
    nav2_costmap_2d::Footprint current_footprint;
    current_footprint.reserve(oriented_footprint.size());
    for (unsigned int i = 0; i < oriented_footprint.size(); ++i) {
      new_pt.x = wx + oriented_footprint[i].x;
      new_pt.y = wy + oriented_footprint[i].y;
      current_footprint.push_back(new_pt);
    }

    float footprint_cost = static_cast<float>(footprintCost(current_footprint));

    if (footprint_cost == UNKNOWN_COST && traverse_unknown) {
      return false;
    }

    // if occupied or unknown and not to traverse unknown space
    return footprint_cost >= OCCUPIED_COST;
  } else {
    // if radius, then the center cost's unknown state, we know its valid already
    return center_cost_ == UNKNOWN_COST && !traverse_unknown;
  }
}

bool GridCollisionChecker::inCollision(
  const unsigned int & i,
  const bool & traverse_unknown)
{
  // Check the center of the cell
  const unsigned int size_x = costmap_->getSizeInCellsX();
  return inCollision(
    static_cast<float>(i % size_x) + 0.5f, static_cast<float>(i / size_x) + 0.5f, 0.0f,
    traverse_unknown);
}

void GridCollisionChecker::setMaxCost(
  const float max_cost, const float relief_radius,
  const float start_x, const float start_y, const float goal_x, const float goal_y)
{
  max_cost_ = std::min(max_cost, MAX_NON_OBSTACLE_COST);
  relief_radius_sq_ = relief_radius * relief_radius;
  start_x_ = start_x;
  start_y_ = start_y;
  goal_x_ = goal_x;
  goal_y_ = goal_y;
}

void GridCollisionChecker::setClearanceCost(const SearchInfo & info)
{
  distance_tiles_.clear();
  use_clearance_cost_ = !footprint_is_radius_ &&
    (info.footprint_clearance_cost > 0.0f || info.desired_clearance > 0.0f);
  if (!use_clearance_cost_) {
    return;
  }

  clearance_cost_ = info.footprint_clearance_cost;
  clearance_range_ = std::max(info.footprint_clearance_range, info.desired_clearance);
  clearance_scaling_factor_ = info.footprint_clearance_scaling_factor;
  desired_clearance_ = info.desired_clearance;
  desired_clearance_penalty_ = info.desired_clearance_penalty;
  cost_penalty_ = info.cost_penalty;
  use_quadratic_cost_penalty_ = info.use_quadratic_cost_penalty;

  tiles_per_row_ = costmap_->getSizeInCellsX() / TILE_SIZE + 1;
  distance_tiles_.resize(tiles_per_row_ * (costmap_->getSizeInCellsY() / TILE_SIZE + 1));

  const auto radii = nav2_costmap_2d::calculateMinAndMaxDistances(unoriented_footprint_);
  inscribed_radius_ = static_cast<float>(radii.first);
  circumscribed_radius_ = static_cast<float>(radii.second);

  // Points along the edges of the footprint for each angle bin, relative to the center
  constexpr double spacing = 0.15;
  const double resolution = costmap_->getResolution();
  footprint_edges_.clear();
  footprint_edges_.reserve(oriented_footprints_.size());
  for (const auto & footprint : oriented_footprints_) {
    std::vector<std::pair<float, float>> points;
    for (size_t i = 0; i < footprint.size(); ++i) {
      const auto & a = footprint[i];
      const auto & b = footprint[(i + 1) % footprint.size()];
      const int num = std::max(
        1, static_cast<int>(std::ceil(std::hypot(b.x - a.x, b.y - a.y) / spacing)));
      for (int k = 0; k < num; ++k) {
        points.emplace_back(
          (a.x + (b.x - a.x) * k / num) / resolution, (a.y + (b.y - a.y) * k / num) / resolution);
      }
    }
    footprint_edges_.push_back(points);
  }
}

void GridCollisionChecker::addClearanceCost(
  const float & x, const float & y, const float & angle_bin)
{
  // Skip the footprint when the center is too far from any obstacle for it to matter
  if (getObstacleDistance(static_cast<int>(x), static_cast<int>(y)) >=
    circumscribed_radius_ + clearance_range_)
  {
    return;
  }

  const int size_x = costmap_->getSizeInCellsX(), size_y = costmap_->getSizeInCellsY();
  float clearance = clearance_range_;
  const size_t bin = static_cast<size_t>(angle_bin + 0.5f) % footprint_edges_.size();
  for (const auto & [dx, dy] : footprint_edges_[bin]) {
    const int px = static_cast<int>(x + dx), py = static_cast<int>(y + dy);
    if (px >= 0 && py >= 0 && px < size_x && py < size_y) {
      clearance = std::min(clearance, getObstacleDistance(px, py));
    }
  }

  center_cost_ = std::max(center_cost_, getCostOfClearance(clearance));
}

float GridCollisionChecker::getMinClearanceCost(const unsigned int mx, const unsigned int my)
{
  if (!use_clearance_cost_) {
    return 0.0f;
  }

  // The footprint contains its inscribed circle, so no heading has more clearance than the circle
  const float clearance = getObstacleDistance(mx, my) - inscribed_radius_;
  return clearance < clearance_range_ ? getCostOfClearance(std::max(clearance, 0.0f)) : 0.0f;
}

float GridCollisionChecker::getCostOfClearance(const float clearance) const
{
  // Exponential decay from contact, down to 0 at the end of the range
  const float end = std::exp(-clearance_scaling_factor_ * clearance_range_);
  float cost = clearance_cost_ *
    (std::exp(-clearance_scaling_factor_ * clearance) - end) / (1.0f - end);

  // Under the desired clearance, a meter costs as much as `penalty` additional meters in free
  // space, rising to twice that at contact. Inverts how the traversal cost uses the cost
  if (clearance < desired_clearance_ && cost_penalty_ > 0.0f) {
    const float extra =
      desired_clearance_penalty_ * (2.0f - clearance / desired_clearance_) / cost_penalty_;
    cost = std::max(
      cost, MAX_NON_OBSTACLE_COST * (use_quadratic_cost_penalty_ ? std::sqrt(extra) : extra));
  }
  return cost;
}

float GridCollisionChecker::getObstacleDistance(const int x, const int y)
{
  std::vector<float> & tile = distance_tiles_[(y / TILE_SIZE) * tiles_per_row_ + x / TILE_SIZE];
  if (tile.empty()) {
    const float resolution = costmap_->getResolution();
    const int size_x = costmap_->getSizeInCellsX(), size_y = costmap_->getSizeInCellsY();
    // Include the obstacles around the tile that are close enough to matter
    const int margin =
      static_cast<int>(std::ceil((circumscribed_radius_ + clearance_range_) / resolution)) + 1;
    const int size = TILE_SIZE + 2 * margin;
    const int x0 = x / TILE_SIZE * TILE_SIZE - margin;
    const int y0 = y / TILE_SIZE * TILE_SIZE - margin;
    const unsigned char * costs = costmap_->getCharMap();

    // Cells to the closest lethal cell in the same row
    const int far = margin + 1;
    std::vector<int> row_distance(size * size, far);
    for (int j = 0; j < size; ++j) {
      if (y0 + j < 0 || y0 + j >= size_y) {
        continue;
      }
      const auto is_lethal = [&](const int i) {
          return x0 + i >= 0 && x0 + i < size_x &&
                 costs[(y0 + j) * size_x + x0 + i] == nav2_costmap_2d::LETHAL_OBSTACLE;
        };
      int last = far;
      for (int i = 0; i < size; ++i) {
        last = is_lethal(i) ? 0 : std::min(last + 1, far);
        row_distance[j * size + i] = last;
      }
      last = far;
      for (int i = size - 1; i >= 0; --i) {
        last = is_lethal(i) ? 0 : std::min(last + 1, far);
        row_distance[j * size + i] = std::min(row_distance[j * size + i], last);
      }
    }

    // Then the closest over the rows around
    tile.resize(TILE_SIZE * TILE_SIZE);
    std::vector<int> closest(TILE_SIZE);
    for (int j = 0; j < TILE_SIZE; ++j) {
      std::fill(closest.begin(), closest.end(), far * far);
      for (int d = -margin; d <= margin; ++d) {
        const int * row = &row_distance[(j + margin + d) * size + margin];
        for (int i = 0; i < TILE_SIZE; ++i) {
          closest[i] = std::min(closest[i], row[i] * row[i] + d * d);
        }
      }
      for (int i = 0; i < TILE_SIZE; ++i) {
        tile[j * TILE_SIZE + i] = std::sqrt(closest[i]) * resolution;
      }
    }
  }
  return tile[(y % TILE_SIZE) * TILE_SIZE + x % TILE_SIZE];
}

float GridCollisionChecker::getCost()
{
  // Assumes inCollision called prior
  return static_cast<float>(center_cost_);
}

}  // namespace nav2_smac_planner
