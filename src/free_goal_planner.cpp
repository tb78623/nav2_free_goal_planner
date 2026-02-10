#include "nav2_free_goal_planner/free_goal_planner.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav2_free_goal_planner
{

void FindNearbyFreeGoal::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> collision_checker,
    std::shared_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> footprint_checker)
{
  node_ = parent;
  collision_checker_ = collision_checker;
  costmap_ = collision_checker->getCostmap();

  RCLCPP_INFO(node_.lock()->get_logger(),
              "[FindNearbyFreeGoal] Behavior configured.");
}

bool FindNearbyFreeGoal::isFree(double wx, double wy)
{
  unsigned int mx, my;
  if (!costmap_->worldToMap(wx, wy, mx, my))
    return false;

  return costmap_->getCost(mx, my) == nav2_costmap_2d::FREE_SPACE;
}

geometry_msgs::msg::PoseStamped
FindNearbyFreeGoal::findNearbyFreeGoal(const geometry_msgs::msg::PoseStamped & goal)
{
  double gx = goal.pose.position.x;
  double gy = goal.pose.position.y;

  if (isFree(gx, gy))
    return goal;

  const double search_radius = 0.7;
  const double dr = 0.05;
  const double dtheta = 0.15;

  for (double r = dr; r <= search_radius; r += dr) {
    for (double th = 0; th < 2 * M_PI; th += dtheta) {

      double nx = gx + r * cos(th);
      double ny = gy + r * sin(th);

      if (isFree(nx, ny)) {
        auto ng = goal;
        ng.pose.position.x = nx;
        ng.pose.position.y = ny;
        return ng;
      }
    }
  }

  RCLCPP_WARN(node_.lock()->get_logger(),
              "No free goal found nearby. Using original.");
  return goal;
}

nav2_core::BehaviorReturnCode
FindNearbyFreeGoal::onRun(
    const geometry_msgs::msg::PoseStamped & goal,
    nav2_core::GoalInfo & goal_info)
{
  auto free_goal = findNearbyFreeGoal(goal);
  goal_info.goal = free_goal;

  RCLCPP_INFO(node_.lock()->get_logger(),
    "[FindNearbyFreeGoal] Adjusted goal to (%.2f, %.2f)",
    free_goal.pose.position.x,
    free_goal.pose.position.y);

  return nav2_core::BehaviorReturnCode::SUCCEEDED;
}

}  // namespace nav2_free_goal_planner

PLUGINLIB_EXPORT_CLASS(
  nav2_free_goal_planner::FindNearbyFreeGoal,
  nav2_core::Behavior
)
