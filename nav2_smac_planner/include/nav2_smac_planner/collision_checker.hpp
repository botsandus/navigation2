// Copyright (c) 2020, Samsung Research America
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

#include <memory>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_smac_planner/constants.hpp"
#include "nav2_smac_planner/types.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#ifndef NAV2_SMAC_PLANNER__COLLISION_CHECKER_HPP_
#define NAV2_SMAC_PLANNER__COLLISION_CHECKER_HPP_

namespace nav2_smac_planner
{

/**
 * @class nav2_smac_planner::GridCollisionChecker
 * @brief A costmap grid collision checker
 */
class GridCollisionChecker
  : public nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>
{
public:
  /**
   * @brief A constructor for nav2_smac_planner::GridCollisionChecker
   * for use when regular bin intervals are appropriate
   * @param costmap The costmap to collision check against
   * @param num_quantizations The number of quantizations to precompute footprint
   * @param node Node to extract clock and logger from
   * orientations for to speed up collision checking
   */
  GridCollisionChecker(
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap,
    unsigned int num_quantizations,
    nav2::LifecycleNode::SharedPtr node);

  /**
   * @brief A constructor for nav2_smac_planner::GridCollisionChecker
   * for use when irregular bin intervals are appropriate
   * @param costmap The costmap to collision check against
   * @param angles The vector of possible angle bins to precompute for
   * orientations for to speed up collision checking, in radians
   */
  // GridCollisionChecker(
  //   nav2_costmap_2d::Costmap2D * costmap,
  //   std::vector<float> & angles);

  /**
   * @brief Set the footprint to use with collision checker
   * @param footprint The footprint to collision check against
   * @param radius Whether or not the footprint is a circle and use radius collision checking
   */
  void setFootprint(
    const nav2_costmap_2d::Footprint & footprint,
    const bool & radius,
    const double & possible_collision_cost);

  /**
   * @brief Check if in collision with costmap and footprint at pose
   * @param x X coordinate of pose to check against
   * @param y Y coordinate of pose to check against
   * @param theta Angle bin number of pose to check against (NOT radians)
   * @param traverse_unknown Whether or not to traverse in unknown space
   * @return boolean if in collision or not.
   */
  bool inCollision(
    const float & x,
    const float & y,
    const float & theta,
    const bool & traverse_unknown);

  /**
   * @brief Check if in collision with costmap and footprint at the center of a cell
   * @param i Index to search collision status of
   * @param traverse_unknown Whether or not to traverse in unknown space
   * @return boolean if in collision or not.
   */
  bool inCollision(
    const unsigned int & i,
    const bool & traverse_unknown);

  /**
   * @brief Set the max center cost to traverse, except within a radius of the start and goal
   * @param max_cost Max center cost, MAX_NON_OBSTACLE_COST to disable
   * @param relief_radius Radius around the start and goal, in cells, to not apply the max cost
   * @param start_x Start X coordinate
   * @param start_y Start Y coordinate
   * @param goal_x Goal X coordinate
   * @param goal_y Goal Y coordinate
   */
  void setMaxCost(
    const float max_cost, const float relief_radius,
    const float start_x, const float start_y, const float goal_x, const float goal_y);

  /**
   * @brief Set up the cost of the clearance between the footprint and the obstacles for a plan,
   * from the current costmap and footprint. Does nothing for a circular footprint
   * @param info Search info
   */
  void setClearanceCost(const SearchInfo & info);

  /**
   * @brief Lowest clearance cost of the footprint centered in a cell, over all of its headings
   * @param mx Map x coordinate of the cell
   * @param my Map y coordinate of the cell
   * @return Lower bound of the cost, 0 without a clearance cost
   */
  float getMinClearanceCost(const unsigned int mx, const unsigned int my);

  /**
   * @brief Whether a center cost is non-traversable at a position due to lethal or max cost
   * @param cost Center cost
   * @param x X coordinate
   * @param y Y coordinate
   * @return If non-traversable
   */
  inline bool exceedsMaxCost(const float & cost, const float & x, const float & y) const
  {
    if (cost <= max_cost_) {
      return false;
    }
    if (cost > MAX_NON_OBSTACLE_COST) {
      return true;
    }
    // Allow higher costs within the relief radius of the start and goal
    const float dsx = x - start_x_;
    const float dsy = y - start_y_;
    const float dgx = x - goal_x_;
    const float dgy = y - goal_y_;
    return dsx * dsx + dsy * dsy >= relief_radius_sq_ && dgx * dgx + dgy * dgy >= relief_radius_sq_;
  }

  /**
   * @brief Get cost at footprint pose in costmap
   * @return the cost at the pose in costmap
   */
  float getCost();

  /**
   * @brief Get the angles of the precomputed footprint orientations
   * @return the ordered vector of angles corresponding to footprints
   */
  std::vector<float> & getPrecomputedAngles()
  {
    return angles_;
  }

  /**
   * @brief Check if value outside the range, excluding a border at the map's edges
   * @param max Maximum value of the range
   * @param value the value to check if it is within the range
   * @return boolean if in range or not
   */
  inline bool outsideRange(const unsigned int & max, const float & value) const
  {
    // The value cannot be within 3 cells of the map border
    return value < 3.0f || value + 3.0f >= max;
  }

protected:
  /**
   * @brief Check if in collision, setting the center cost only
   */
  bool isPoseInCollision(
    const float & x, const float & y, const float & theta, const bool & traverse_unknown);

  /**
   * @brief Raise the cost of a pose by the clearance of its footprint
   */
  void addClearanceCost(const float & x, const float & y, const float & angle_bin);

  /**
   * @brief Cost of a clearance in meters
   */
  float getCostOfClearance(const float clearance) const;

  /**
   * @brief Distance from a cell to the closest lethal cell. Computed on demand by tiles, since a
   * search only visits a small part of large costmaps
   * @return Distance in meters, exact up to the circumscribed radius plus the clearance range
   */
  float getObstacleDistance(const int x, const int y);

  static constexpr int TILE_SIZE = 64;
  bool use_clearance_cost_{false};
  float clearance_cost_{0.0f}, clearance_range_{0.0f}, clearance_scaling_factor_{0.0f};
  float desired_clearance_{0.0f}, desired_clearance_penalty_{0.0f};
  float cost_penalty_{0.0f};
  bool use_quadratic_cost_penalty_{false};
  float inscribed_radius_{0.0f}, circumscribed_radius_{0.0f};
  int tiles_per_row_{0};
  std::vector<std::vector<float>> distance_tiles_;
  std::vector<std::vector<std::pair<float, float>>> footprint_edges_;  // In cells, by angle bin

  std::vector<nav2_costmap_2d::Footprint> oriented_footprints_;
  nav2_costmap_2d::Footprint unoriented_footprint_;
  float center_cost_;
  bool footprint_is_radius_{false};
  std::vector<float> angles_;
  float possible_collision_cost_{-1};
  float max_cost_{MAX_NON_OBSTACLE_COST};
  float relief_radius_sq_{0.0f};
  float start_x_{0.0f}, start_y_{0.0f}, goal_x_{0.0f}, goal_y_{0.0f};
  rclcpp::Logger logger_{rclcpp::get_logger("SmacPlannerCollisionChecker")};
  rclcpp::Clock::SharedPtr clock_;
};

}  // namespace nav2_smac_planner

#endif  // NAV2_SMAC_PLANNER__COLLISION_CHECKER_HPP_
