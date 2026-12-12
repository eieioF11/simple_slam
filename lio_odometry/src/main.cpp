#include "lio_odometry/lio_odometry_component.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<simple_slam::LioOdometry>());
  rclcpp::shutdown();
  return 0;
}