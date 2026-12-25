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
  bool run();

private:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  rclcpp_action::ResultCode send_waypoint(const Waypoint & waypoint, std::size_t number);

  std::vector<Waypoint> waypoints_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
};

}  // namespace lab_nav
