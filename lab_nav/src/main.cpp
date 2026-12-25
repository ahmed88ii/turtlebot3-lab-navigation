#include <cstdlib>
#include <exception>
#include <memory>

#include "navigation_manager.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = EXIT_FAILURE;
  try {
    auto node = std::make_shared<lab_nav::NavigationManager>();
    exit_code = node->run() ? EXIT_SUCCESS : EXIT_FAILURE;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("navigation_manager"), "%s", error.what());
  }
  rclcpp::shutdown();
  return exit_code;
}
