cmake_minimum_required(VERSION 3.8)
project(lab_nav)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

add_executable(navigation_manager
  src/main.cpp
  src/navigate_to_pose.cpp
  src/navigation_manager.cpp
  src/waypoints.cpp
)
target_compile_features(navigation_manager PRIVATE cxx_std_17)
ament_target_dependencies(navigation_manager
  geometry_msgs nav2_msgs rclcpp rclcpp_action
)

install(TARGETS navigation_manager DESTINATION lib/${PROJECT_NAME})
ament_package()
