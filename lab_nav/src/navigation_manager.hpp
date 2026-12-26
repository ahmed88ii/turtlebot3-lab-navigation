#pragma once

#include <cstddef>
#include <vector>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "waypoints.hpp"

namespace lab_nav
{

class NavigationManager : public rclcpp::Node
{
public:
  NavigationManager();
  bool mission_completed() const;

private:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  void send_current_goal();
  void handle_result(const GoalHandle::WrappedResult & result);
  void handle_failure();

  std::vector<Waypoint> waypoints_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  std::size_t current_goal_index_{0};
  int retry_count_{0};
  bool mission_completed_{false};
};

}  // namespace lab_nav
