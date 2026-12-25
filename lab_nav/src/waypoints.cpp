#include "waypoints.hpp"

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace lab_nav
{

std::vector<double> default_waypoint_values()
{
  return {
    -1.95, 1.48,  3.14,
    -0.36, 1.38,  0.00,
    -0.95, 0.73, -1.57,
    -2.05, 0.90,  1.57,
  };
}

std::vector<Waypoint> parse_waypoints(const std::vector<double> & values)
{
  if (values.empty() || values.size() % 3 != 0) {
    throw std::invalid_argument("waypoints must contain one or more x, y, yaw triples");
  }

  std::vector<Waypoint> waypoints;
  waypoints.reserve(values.size() / 3);
  for (std::size_t i = 0; i < values.size(); i += 3) {
    if (!std::isfinite(values[i]) || !std::isfinite(values[i + 1]) ||
      !std::isfinite(values[i + 2]))
    {
      throw std::invalid_argument("waypoint coordinates and yaw must be finite");
    }
    waypoints.push_back({values[i], values[i + 1], values[i + 2]});
  }
  return waypoints;
}

geometry_msgs::msg::Pose to_pose(const Waypoint & waypoint)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = waypoint.x;
  pose.position.y = waypoint.y;
  pose.orientation.z = std::sin(waypoint.yaw / 2.0);
  pose.orientation.w = std::cos(waypoint.yaw / 2.0);
  return pose;
}

}  // namespace lab_nav
