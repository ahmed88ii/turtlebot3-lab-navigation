#include "navigation_manager.hpp"

#include <chrono>
#include <memory>

namespace lab_nav
{
namespace
{
using namespace std::chrono_literals;
using ResultCode = rclcpp_action::ResultCode;
constexpr auto server_timeout = 30s;
}

NavigationManager::NavigationManager()
: Node("navigation_manager"),
  waypoints_(parse_waypoints(declare_parameter("waypoints", default_waypoint_values()))),
  client_(rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose"))
{
}

bool NavigationManager::run()
{
  if (!client_->wait_for_action_server(server_timeout)) {
    RCLCPP_ERROR(get_logger(), "Nav2 action server unavailable after waiting up to 30 s");
    return false;
  }

  for (std::size_t i = 0; i < waypoints_.size(); ++i) {
    const auto number = i + 1;
    auto result = send_waypoint(waypoints_[i], number);
    if (result == ResultCode::ABORTED && rclcpp::ok()) {
      RCLCPP_WARN(get_logger(), "Goal %zu aborted. Retrying once.", number);
      result = send_waypoint(waypoints_[i], number);
    }
    if (result != ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(
        get_logger(), "Mission stopped at goal %zu (action result %d)",
        number, static_cast<int>(result));
      return false;
    }
    RCLCPP_INFO(get_logger(), "Goal %zu reached successfully", number);
  }

  RCLCPP_INFO(get_logger(), "Mission completed");
  return true;
}

ResultCode NavigationManager::send_waypoint(const Waypoint & waypoint, std::size_t number)
{
  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = now();
  goal.pose.pose = to_pose(waypoint);

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
  options.feedback_callback =
    [this, number](GoalHandle::SharedPtr, const std::shared_ptr<const NavigateToPose::Feedback> feedback)
    {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000, "Goal %zu: %.2f m remaining",
        number, static_cast<double>(feedback->distance_remaining));
    };

  RCLCPP_INFO(
    get_logger(), "Sending goal %zu (%.2f, %.2f, %.2f)",
    number, waypoint.x, waypoint.y, waypoint.yaw);
  auto pending_goal = client_->async_send_goal(goal, options);
  if (rclcpp::spin_until_future_complete(get_node_base_interface(), pending_goal) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    return ResultCode::UNKNOWN;
  }
  auto handle = pending_goal.get();
  if (!handle) {
    RCLCPP_ERROR(get_logger(), "Nav2 rejected goal %zu", number);
    return ResultCode::UNKNOWN;
  }

  auto pending_result = client_->async_get_result(handle);
  if (rclcpp::spin_until_future_complete(get_node_base_interface(), pending_result) !=
    rclcpp::FutureReturnCode::SUCCESS)
  {
    return ResultCode::UNKNOWN;
  }
  return pending_result.get().code;
}

}  // namespace lab_nav
