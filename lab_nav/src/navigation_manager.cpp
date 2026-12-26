#include "navigation_manager.hpp"

#include <chrono>

namespace lab_nav
{
namespace
{
using namespace std::chrono_literals;
using ResultCode = rclcpp_action::ResultCode;
constexpr int max_retries = 1;
}

NavigationManager::NavigationManager()
: Node("navigation_manager"),
  waypoints_(parse_waypoints(declare_parameter("waypoints", default_waypoint_values()))),
  client_(rclcpp_action::create_client<NavigateToPose>(this, "/navigate_to_pose"))
{
  RCLCPP_INFO(get_logger(), "Navigation manager started. Waiting for Nav2...");
  startup_timer_ = create_wall_timer(1s, [this]() {
    if (!client_->action_server_is_ready()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "Waiting for /navigate_to_pose...");
      return;
    }

    startup_timer_->cancel();
    send_current_goal();
  });
}

bool NavigationManager::mission_completed() const
{
  return mission_completed_;
}

void NavigationManager::handle_result(const GoalHandle::WrappedResult & result)
{
  switch (result.code) {
    case ResultCode::SUCCEEDED:
      RCLCPP_INFO(get_logger(), "Goal %zu reached successfully", current_goal_index_ + 1);
      retry_count_ = 0;
      ++current_goal_index_;
      send_current_goal();
      break;
    case ResultCode::ABORTED:
      RCLCPP_ERROR(get_logger(), "Goal %zu was aborted", current_goal_index_ + 1);
      handle_failure();
      break;
    case ResultCode::CANCELED:
      RCLCPP_WARN(get_logger(), "Goal canceled. Mission stopped.");
      rclcpp::shutdown();
      break;
    default:
      RCLCPP_ERROR(get_logger(), "Unknown result. Mission stopped.");
      rclcpp::shutdown();
      break;
  }
}

void NavigationManager::handle_failure()
{
  if (retry_count_ < max_retries) {
    ++retry_count_;
    RCLCPP_WARN(
      get_logger(), "Retrying goal %zu (%d/%d)",
      current_goal_index_ + 1, retry_count_, max_retries);
    send_current_goal();
    return;
  }

  RCLCPP_ERROR(get_logger(), "Mission failed after maximum retries");
  rclcpp::shutdown();
}

}  // namespace lab_nav
