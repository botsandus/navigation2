// Copyright (c) 2020 Shivang Patel
// Copyright (c) 2020 Samsung Research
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

#include <cmath>
#include <string>
#include <utility>
#include <vector>
#include <memory>

#include "gtest/gtest.h"
#include "nav2_smac_planner/collision_checker.hpp"
#include "nav2_smac_planner/obstacle_heuristic.hpp"

using namespace nav2_costmap_2d;  // NOLINT

TEST(collision_footprint, test_basic)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testA");
  nav2_costmap_2d::Costmap2D * costmap_ = new nav2_costmap_2d::Costmap2D(100, 100, 0.1, 0, 0, 0);

  geometry_msgs::msg::Point p1;
  p1.x = -0.5;
  p1.y = 0.0;
  geometry_msgs::msg::Point p2;
  p2.x = 0.0;
  p2.y = 0.5;
  geometry_msgs::msg::Point p3;
  p3.x = 0.5;
  p3.y = 0.0;
  geometry_msgs::msg::Point p4;
  p4.x = 0.0;
  p4.y = -0.5;

  nav2_costmap_2d::Footprint footprint = {p1, p2, p3, p4};

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmap_;

  nav2_smac_planner::GridCollisionChecker collision_checker(costmap_ros, 72, node);
  collision_checker.setFootprint(footprint, false /*use footprint*/, 0.0);
  collision_checker.inCollision(5.0, 5.0, 0.0, false);
  float cost = collision_checker.getCost();
  EXPECT_NEAR(cost, 0.0, 0.001);
  delete costmap_;
}

TEST(collision_footprint, test_point_cost)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testB");
  nav2_costmap_2d::Costmap2D * costmap_ = new nav2_costmap_2d::Costmap2D(100, 100, 0.1, 0, 0, 0);

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmap_;

  nav2_smac_planner::GridCollisionChecker collision_checker(costmap_ros, 72, node);
  nav2_costmap_2d::Footprint footprint;
  collision_checker.setFootprint(footprint, true /*radius / pointcose*/, 0.0);

  collision_checker.inCollision(5.0, 5.0, 0.0, false);
  float cost = collision_checker.getCost();
  EXPECT_NEAR(cost, 0.0, 0.001);
  delete costmap_;
}

TEST(collision_footprint, test_world_to_map)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testC");
  nav2_costmap_2d::Costmap2D * costmap_ = new nav2_costmap_2d::Costmap2D(100, 100, 0.1, 0, 0, 0);

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmap_;

  nav2_smac_planner::GridCollisionChecker collision_checker(costmap_ros, 72, node);
  nav2_costmap_2d::Footprint footprint;
  collision_checker.setFootprint(footprint, true /*radius / point cost*/, 0.0);

  unsigned int x, y;

  collision_checker.worldToMap(1.0, 1.0, x, y);

  collision_checker.inCollision(x, y, 0.0, false);
  float cost = collision_checker.getCost();

  EXPECT_NEAR(cost, 0.0, 0.001);

  costmap->setCost(50, 50, 200);
  collision_checker.worldToMap(5.0, 5.0, x, y);

  collision_checker.inCollision(x, y, 0.0, false);
  EXPECT_NEAR(collision_checker.getCost(), 200.0, 0.001);
  delete costmap_;
}

TEST(collision_footprint, test_footprint_at_pose_with_movement)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testD");
  nav2_costmap_2d::Costmap2D * costmap_ = new nav2_costmap_2d::Costmap2D(100, 100, 0.1, 0, 0, 254);

  for (unsigned int i = 40; i <= 60; ++i) {
    for (unsigned int j = 40; j <= 60; ++j) {
      costmap_->setCost(i, j, 128);
    }
  }

  geometry_msgs::msg::Point p1;
  p1.x = -1.0;
  p1.y = 1.0;
  geometry_msgs::msg::Point p2;
  p2.x = 1.0;
  p2.y = 1.0;
  geometry_msgs::msg::Point p3;
  p3.x = 1.0;
  p3.y = -1.0;
  geometry_msgs::msg::Point p4;
  p4.x = -1.0;
  p4.y = -1.0;

  nav2_costmap_2d::Footprint footprint = {p1, p2, p3, p4};

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmap_;

  nav2_smac_planner::GridCollisionChecker collision_checker(costmap_ros, 72, node);
  collision_checker.setFootprint(footprint, false /*use footprint*/, 0.0);

  EXPECT_FALSE(collision_checker.inCollision(50, 50, 0.0, false));
  float cost = collision_checker.getCost();
  EXPECT_NEAR(cost, 128.0, 0.001);

  EXPECT_TRUE(collision_checker.inCollision(50, 49, 0.0, false));
  float up_value = collision_checker.getCost();
  EXPECT_NEAR(up_value, 128.0, 0.001);  // center cost

  EXPECT_TRUE(collision_checker.inCollision(50, 52, 0.0, false));
  float down_value = collision_checker.getCost();
  EXPECT_NEAR(down_value, 128.0, 0.001);  // center cost

  EXPECT_TRUE(collision_checker.inCollision(11, 11, 0.0, false));
  float other_value = collision_checker.getCost();
  EXPECT_NEAR(other_value, 254.0, 0.001);  // center cost

  delete costmap_;
}

TEST(collision_footprint, test_point_and_line_cost)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testE");
  nav2_costmap_2d::Costmap2D * costmap_ = new nav2_costmap_2d::Costmap2D(
    100, 100, 0.10000, 0, 0.0, 128.0);

  costmap_->setCost(62, 50, 254);
  costmap_->setCost(39, 60, 254);

  geometry_msgs::msg::Point p1;
  p1.x = -1.0;
  p1.y = 1.0;
  geometry_msgs::msg::Point p2;
  p2.x = 1.0;
  p2.y = 1.0;
  geometry_msgs::msg::Point p3;
  p3.x = 1.0;
  p3.y = -1.0;
  geometry_msgs::msg::Point p4;
  p4.x = -1.0;
  p4.y = -1.0;

  nav2_costmap_2d::Footprint footprint = {p1, p2, p3, p4};

  // Convert raw costmap into a costmap ros object
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmap_;

  nav2_smac_planner::GridCollisionChecker collision_checker(costmap_ros, 72, node);
  collision_checker.setFootprint(footprint, false /*use footprint*/, 0.0);

  EXPECT_FALSE(collision_checker.inCollision(50, 50, 0.0, false));
  float value = collision_checker.getCost();
  EXPECT_NEAR(value, 128.0, 0.001);

  EXPECT_TRUE(collision_checker.inCollision(49, 50, 0.0, false));
  float left_value = collision_checker.getCost();
  EXPECT_NEAR(left_value, 128.0, 0.001);  // center cost

  EXPECT_TRUE(collision_checker.inCollision(52, 50, 0.0, false));
  float right_value = collision_checker.getCost();
  EXPECT_NEAR(right_value, 128.0, 0.001);  // center cost

  EXPECT_TRUE(collision_checker.inCollision(39, 60, 0.0, false));
  float other_value = collision_checker.getCost();
  EXPECT_NEAR(other_value, 254.0, 0.001);  // center cost

  delete costmap_;
}

// Regression test for #5996: poses are checked at their continuous coordinates
TEST(collision_footprint, test_fractional_pose_coordinates)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testF");
  nav2_costmap_2d::Costmap2D * costmap_ = new nav2_costmap_2d::Costmap2D(
    10, 10, 1.0, 0.0, 0.0, 0);

  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  auto costmap = costmap_ros->getCostmap();
  *costmap = *costmap_;

  nav2_smac_planner::GridCollisionChecker collision_checker(costmap_ros, 72, node);

  // A fractional pose belongs to the cell obtained by truncating its map coordinates.
  nav2_costmap_2d::Footprint empty_footprint;
  collision_checker.setFootprint(empty_footprint, true, 0.0);
  costmap->setCost(4, 5, 254);
  EXPECT_TRUE(collision_checker.inCollision(4.6, 5.1, 0.0, false));
  EXPECT_NEAR(collision_checker.getCost(), 254.0, 0.001);

  // A non-circular footprint must be translated to the exact continuous pose.
  costmap->setCost(4, 5, 0);
  costmap->setCost(3, 5, 254);
  geometry_msgs::msg::Point p1;
  p1.x = -0.4;
  p1.y = 0.4;
  geometry_msgs::msg::Point p2;
  p2.x = 0.4;
  p2.y = 0.4;
  geometry_msgs::msg::Point p3;
  p3.x = 0.4;
  p3.y = -0.4;
  geometry_msgs::msg::Point p4;
  p4.x = -0.4;
  p4.y = -0.4;
  nav2_costmap_2d::Footprint footprint = {p1, p2, p3, p4};
  collision_checker.setFootprint(footprint, false, 0.0);
  EXPECT_TRUE(collision_checker.inCollision(4.01, 4.99, 0.0, false));

  // The containing-cell cost must prevent an early exit before footprint checking.
  costmap->setCost(3, 5, 0);
  costmap->setCost(4, 5, 254);
  costmap->setCost(5, 5, 0);
  collision_checker.setFootprint(footprint, false, 128.0);
  EXPECT_TRUE(collision_checker.inCollision(4.6, 5.1, 0.0, false));

  delete costmap_;
}

TEST(collision_footprint, test_max_traversal_cost)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testA");
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  *costmap_ros->getCostmap() = nav2_costmap_2d::Costmap2D(100, 100, 0.05, 0, 0, 0);
  costmap_ros->getCostmap()->setCost(50, 50, 245);
  costmap_ros->getCostmap()->setCost(70, 70, NO_INFORMATION);

  nav2_smac_planner::GridCollisionChecker checker(costmap_ros, 72, node);
  checker.setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);

  // Disabled by default, and when set above the max non-obstacle cost
  EXPECT_FALSE(checker.inCollision(50.0f, 50.0f, 0.0f, false));
  checker.setMaxCost(300.0f, 20.0f, 5.0f, 5.0f, 95.0f, 95.0f);
  EXPECT_FALSE(checker.inCollision(50.0f, 50.0f, 0.0f, false));

  // Above the max cost is blocked, except within the relief radius of the start or goal
  checker.setMaxCost(240.0f, 20.0f, 5.0f, 5.0f, 95.0f, 95.0f);
  EXPECT_TRUE(checker.inCollision(50.0f, 50.0f, 0.0f, false));
  EXPECT_TRUE(checker.inCollision(50u * 100u + 50u, false));
  EXPECT_FALSE(checker.exceedsMaxCost(240.0f, 50.0f, 50.0f));  // at max cost
  EXPECT_FALSE(checker.exceedsMaxCost(252.0f, 24.0f, 5.0f));  // in start relief
  EXPECT_FALSE(checker.exceedsMaxCost(252.0f, 95.0f, 76.0f));  // in goal relief
  EXPECT_TRUE(checker.exceedsMaxCost(252.0f, 26.0f, 5.0f));  // outside relief
  EXPECT_TRUE(checker.exceedsMaxCost(253.0f, 5.0f, 5.0f));  // lethal, even in relief

  // Unknown follows traverse unknown in both overloads
  EXPECT_FALSE(checker.inCollision(70.0f, 70.0f, 0.0f, true));
  EXPECT_TRUE(checker.inCollision(70.0f, 70.0f, 0.0f, false));
  EXPECT_FALSE(checker.inCollision(70u * 100u + 70u, true));
  EXPECT_TRUE(checker.inCollision(70u * 100u + 70u, false));

  // With a footprint, only the center cost is limited, not the footprint's
  geometry_msgs::msg::Point a, b, c, d;
  a.x = -0.15; a.y = -0.15; b.x = 0.15; b.y = -0.15;
  c.x = 0.15; c.y = 0.15; d.x = -0.15; d.y = 0.15;
  checker.setFootprint({a, b, c, d}, false, 0.0);
  EXPECT_FALSE(checker.inCollision(47.0f, 50.0f, 0.0f, false));
  EXPECT_TRUE(checker.inCollision(50.0f, 50.0f, 0.0f, false));
}

TEST(collision_footprint, test_pose_cell_and_bounds)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testA");
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  *costmap_ros->getCostmap() = nav2_costmap_2d::Costmap2D(100, 100, 0.05, 0, 0, 0);
  costmap_ros->getCostmap()->setCost(16, 50, 254);

  nav2_smac_planner::GridCollisionChecker checker(costmap_ros, 72, node);
  checker.setFootprint(nav2_costmap_2d::Footprint(), true, 0.0);

  // Cell i spans [i, i+1) in continuous map coordinates
  EXPECT_FALSE(checker.inCollision(15.9f, 50.0f, 0.0f, false));
  EXPECT_TRUE(checker.inCollision(16.0f, 50.0f, 0.0f, false));
  EXPECT_TRUE(checker.inCollision(16.9f, 50.0f, 0.0f, false));

  // Poses must be within the map, excluding its border
  EXPECT_FALSE(checker.inCollision(3.0f, 50.0f, 0.0f, false));
  EXPECT_TRUE(checker.inCollision(2.9f, 50.0f, 0.0f, false));
  EXPECT_FALSE(checker.inCollision(96.9f, 50.0f, 0.0f, false));
  EXPECT_TRUE(checker.inCollision(97.0f, 50.0f, 0.0f, false));
  EXPECT_TRUE(checker.inCollision(50.0f, 97.0f, 0.0f, false));
  EXPECT_TRUE(checker.inCollision(50u * 100u + 2u, false));
  EXPECT_FALSE(checker.inCollision(50u * 100u + 3u, false));
}

TEST(collision_footprint, test_clearance_cost)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testClearance");
  nav2_costmap_2d::Costmap2D costmap(200, 200, 0.05, 0.0, 0.0, 0);
  // Across the border between two tiles of the distance map
  for (unsigned int y = 0; y < 200; ++y) {
    costmap.setCost(130, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  *costmap_ros->getCostmap() = costmap;

  nav2_costmap_2d::Footprint footprint;
  for (const auto & [x, y] : std::vector<std::pair<double, double>>{
    {0.5, 0.25}, {0.5, -0.25}, {-0.5, -0.25}, {-0.5, 0.25}})
  {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    footprint.push_back(p);
  }
  nav2_smac_planner::GridCollisionChecker checker(costmap_ros, 72, node);
  checker.setFootprint(footprint, false, 0.0);
  const auto cost = [&](float x, float bin) {
      EXPECT_FALSE(checker.inCollision(x, 100.5f, bin, false));
      return checker.getCost();
    };

  // Off by default
  nav2_smac_planner::SearchInfo info;
  checker.setClearanceCost(info);
  EXPECT_EQ(cost(118.5f, 0.0f), 0.0f);

  // Facing the wall, the front is at cell 128.5: 2 cells away, half of the desired clearance.
  // The penalty is in meters, from the penalty at the desired clearance to twice that at contact
  info.desired_clearance = 0.2f;
  info.desired_clearance_penalty = 10.0f;
  info.cost_penalty = 2.0f;
  for (const bool quadratic : {false, true}) {
    info.use_quadratic_cost_penalty = quadratic;
    checker.setClearanceCost(info);
    const float normalized = cost(118.5f, 0.0f) / 252.0f;
    EXPECT_NEAR(2.0f * normalized * (quadratic ? normalized : 1.0f), 15.0f, 0.01);
    // None from the desired clearance on
    EXPECT_EQ(cost(114.5f, 0.0f), 0.0f);
    EXPECT_EQ(cost(100.5f, 0.0f), 0.0f);
    // Parallel to the wall from the same center there is more room
    EXPECT_EQ(cost(118.5f, 18.0f), 0.0f);
    // The last heading bin wraps around
    EXPECT_NEAR(cost(118.5f, 71.9f), cost(118.5f, 0.0f), 0.001);
  }

  // A corner pointing at the wall is found from any center, despite the rounding to cells
  const float corner_x = 0.5f * std::cos(7 * M_PI / 36) + 0.25f * std::sin(7 * M_PI / 36);
  for (float x = 114.0f; x < 118.0f; x += 0.05f) {
    const bool under = std::floor(x + corner_x / 0.05f) > 126.0f;
    EXPECT_EQ(cost(x, 65.0f) > 0.0f, under) << "center " << x;
  }

  // The lowest cost over the headings is a lower bound, and is not trivial near the wall
  for (unsigned int x = 90; x < 124; ++x) {
    const float bound = checker.getMinClearanceCost(x, 100);
    for (float bin = 0.0f; bin < 72.0f; ++bin) {
      if (!checker.inCollision(x + 0.5f, 100.5f, bin, false)) {
        EXPECT_LE(bound, checker.getCost() + 0.001f) << "cell " << x << " heading " << bin;
      }
    }
  }
  EXPECT_GT(checker.getMinClearanceCost(122, 100), 200.0f);
  EXPECT_EQ(checker.getMinClearanceCost(100, 100), 0.0f);
  checker.setClearanceCost(nav2_smac_planner::SearchInfo());
  EXPECT_EQ(checker.getMinClearanceCost(122, 100), 0.0f);

  // Follows the costmap from one plan to the next
  costmap_ros->getCostmap()->resetMap(0, 0, 200, 200);
  checker.setClearanceCost(info);
  EXPECT_EQ(cost(118.5f, 0.0f), 0.0f);
}

TEST(collision_footprint, test_clearance_in_obstacle_heuristic)
{
  auto node = std::make_shared<nav2::LifecycleNode>("testClearanceHeuristic");
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
  costmap_ros->on_configure(rclcpp_lifecycle::State());
  // An aisle that leaves 0.1m on both sides of the footprint
  nav2_costmap_2d::Costmap2D costmap(200, 100, 0.05, 0.0, 0.0, 0);
  for (unsigned int x = 0; x < 200; ++x) {
    for (unsigned int i = 0; i < 4; ++i) {
      costmap.setCost(x, 43 - i, nav2_costmap_2d::LETHAL_OBSTACLE);
      costmap.setCost(x, 57 + i, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }
  *costmap_ros->getCostmap() = costmap;
  nav2_costmap_2d::Footprint footprint;
  for (const auto & [x, y] : std::vector<std::pair<double, double>>{
    {0.5, 0.25}, {0.5, -0.25}, {-0.5, -0.25}, {-0.5, 0.25}})
  {
    geometry_msgs::msg::Point p;
    p.x = x;
    p.y = y;
    footprint.push_back(p);
  }
  nav2_smac_planner::GridCollisionChecker checker(costmap_ros, 72, node);
  checker.setFootprint(footprint, false, 0.0);

  nav2_smac_planner::SearchInfo info;
  info.cost_penalty = 2.0f;
  const auto heuristic = [&](const bool downsample) {
      checker.setClearanceCost(info);
      nav2_smac_planner::ObstacleHeuristic obstacle_heuristic;
      obstacle_heuristic.resetObstacleHeuristic(&checker, 20, 50, 180, 50, downsample, false);
      return obstacle_heuristic.getObstacleHeuristic(
        nav2_smac_planner::Coordinates(20.0f, 50.0f, 0.0f), info.cost_penalty, false, downsample);
    };

  for (const bool downsample : {false, true}) {
    info.desired_clearance = 0.0f;
    const float distance = heuristic(downsample);
    EXPECT_NEAR(distance, 160.0f, 5.0f);
    // At half of the desired clearance, a meter costs 1.5 times the penalty more
    info.desired_clearance = 0.2f;
    info.desired_clearance_penalty = 10.0f;
    EXPECT_NEAR(heuristic(downsample) / distance, 16.0f, 1.0f);
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);

  rclcpp::init(0, nullptr);

  int result = RUN_ALL_TESTS();

  rclcpp::shutdown();

  return result;
}
