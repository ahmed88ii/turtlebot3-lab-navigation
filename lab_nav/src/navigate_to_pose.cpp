#include "navigation_manager.hpp"

#include <memory>

namespace lab_nav
{

void NavigationManager::send_current_goal()
{
  if (current_goal_index_ >= waypoints_.size()) {
    RCLCPP_INFO(get_logger(), "Mission completed successfully");
    mission_completed_ = true;
    rclcpp::shutdown();
    return;
  }

  const auto & waypoint = waypoints_[current_goal_index_];
  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = now();
  goal.pose.pose = to_pose(waypoint);
  goal.behavior_tree = "";

  RCLCPP_INFO(
    get_logger(), "Sending goal %zu: x=%.3f, y=%.3f, yaw=%.3f",
    current_goal_index_ + 1, waypoint.x, waypoint.y, waypoint.yaw);
  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.goal_response_callback = [this](const GoalHandle::SharedPtr & goal_handle) {
    if (!goal_handle) {
      RCLCPP_ERROR(get_logger(), "Goal rejected by Nav2");
      handle_failure();
      return;
    }
    RCLCPP_INFO(get_logger(), "Goal accepted by Nav2");
  };
  options.feedback_callback = [this](
    GoalHandle::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> feedback)
  {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000, "Distance remaining: %.2f meters",
      static_cast<double>(feedback->distance_remaining));
  };
  options.result_callback = [this](const GoalHandle::WrappedResult & result) {
    handle_result(result);
  };
  client_->async_send_goal(goal, options);
}

}  // namespace lab_nav
