#include "scan_matcher/scan_matcher_component.hpp"
#include <rclcpp/rclcpp.hpp>

/**
 * @brief Entry point for the standalone ScanMatcher ROS 2 node
 * @param argc Number of command-line arguments
 * @param argv Array of command-line argument strings
 * @return Exit status code
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<simple_slam::ScanMatcher>());
  rclcpp::shutdown();
  return 0;
}