#ifndef NAV2_FREE_GOAL_PLANNER__FREE_GOAL_PLANNER_HPP_
#define NAV2_FREE_GOAL_PLANNER__FREE_GOAL_PLANNER_HPP_

#include <memory>
#include <string>
#include <cmath>

#include "nav2_core/behavior.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "tf2_ros/buffer.h"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace nav2_free_goal_planner
{

class FindNearbyFreeGoal : public nav2_core::Behavior
{
public:
  FindNearbyFreeGoal() = default;
  ~FindNearbyFreeGoal() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    const std::shared_ptr<tf2_ros::Buffer> & tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> & costmap_ros) override;

  void cleanup() override {}
  void activate() override {}
  void deactivate() override {}

  nav2_core::GoalCheckerOptions getGoalCheckerOptions() override
  { return nav2_core::GoalCheckerOptions(); }

  nav2_core::BehaviorStatus onRun(const geometry_msgs::msg::PoseStamped & goal) override;

  nav2_core::BehaviorStatus onCycleUpdate() override
  { return nav2_core::BehaviorStatus::SUCCEEDED; }

protected:
  bool isFree(double wx, double wy);
  geometry_msgs::msg::PoseStamped findNearbyFreeGoal(
    const geometry_msgs::msg::PoseStamped & goal);

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  nav2_costmap_2d::Costmap2D * costmap_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
};

}  // namespace nav2_free_goal_planner

#endif
