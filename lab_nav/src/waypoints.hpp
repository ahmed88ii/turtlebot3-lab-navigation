#pragma once

#include <vector>

#include "geometry_msgs/msg/pose.hpp"

namespace lab_nav
{

struct Waypoint
{
  double x;
  double y;
  double yaw;
};

std::vector<double> default_waypoint_values();
std::vector<Waypoint> parse_waypoints(const std::vector<double> & values);
geometry_msgs::msg::Pose to_pose(const Waypoint & waypoint);

}  // namespace lab_nav
