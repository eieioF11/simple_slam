#include "pose_graph_optimizer/pose_graph_optimizer_component.hpp"
#include <rclcpp/rclcpp.hpp>

/**
 * @brief Entry point for the standalone PoseGraphOptimizer ROS 2 node
 * @param argc Number of command-line arguments
 * @param argv Array of command-line argument strings
 * @return Exit status code
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<simple_slam::PoseGraphOptimizer>());
  rclcpp::shutdown();
  return 0;
}