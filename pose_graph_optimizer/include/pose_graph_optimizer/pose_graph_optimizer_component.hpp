#pragma once

#include <chrono>
#include <exception>
#include <map>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/pose_graph_optimizer_core.hpp"
#include "simple_slam/core/ros_cloud_utils.hpp"

namespace simple_slam {

  class PoseGraphOptimizer : public ext_rclcpp::ExtensionNode {
  public:
    PoseGraphOptimizer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : ext_rclcpp::ExtensionNode("pose_graph_optimizer", options) {
      RCLCPP_INFO(this->get_logger(), "Starting Lightweight Eigen3 2D Pose Graph Optimizer...");

      map_frame_id_  = param<std::string>("pose_graph_optimizer.map_frame_id", "map");
      odom_frame_id_ = param<std::string>("pose_graph_optimizer.odom_frame_id", "odom");

      pose_graph_config_t cfg;
      cfg.max_iterations          = param<int>("pose_graph_optimizer.max_iterations", 15);
      cfg.convergence_eps         = param<double>("pose_graph_optimizer.convergence_eps", 1e-4);
      cfg.lm_damping              = param<double>("pose_graph_optimizer.lm_damping", 1e-4);
      cfg.odom_sigma_xy           = param<double>("pose_graph_optimizer.odom_sigma_xy", 0.05);
      cfg.odom_sigma_yaw          = param<double>("pose_graph_optimizer.odom_sigma_yaw", 0.03);
      cfg.invalid_odom_sigma      = param<double>("pose_graph_optimizer.invalid_odom_sigma", 2.0);
      cfg.loop_sigma_xy           = param<double>("pose_graph_optimizer.loop_sigma_xy", 0.03);
      cfg.loop_sigma_yaw          = param<double>("pose_graph_optimizer.loop_sigma_yaw", 0.02);
      cfg.loop_huber_delta        = param<double>("pose_graph_optimizer.loop_huber_delta", 2.0);
      cfg.periodic_optimize_every = param<int>("pose_graph_optimizer.periodic_optimize_every", 0);

      core_ = std::make_unique<PoseGraphCore>(cfg);

      odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
          "scan_matcher/keyframe_odom", rclcpp::QoS(10), std::bind(&PoseGraphOptimizer::odomCallback, this, std::placeholders::_1));

      loop_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
          "loop_closure/constraint", rclcpp::QoS(10), std::bind(&PoseGraphOptimizer::loopClosureCallback, this, std::placeholders::_1));

      path_pub_ = this->create_publisher<nav_msgs::msg::Path>("optimized_path", rclcpp::QoS(1));

      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      tf_timer_       = this->create_wall_timer(std::chrono::milliseconds(50), [this]() { publishMapToOdomTf(); });
    }

  private:
    std::string map_frame_id_;
    std::string odom_frame_id_;
    std::unique_ptr<PoseGraphCore> core_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr tf_timer_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr loop_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

    void publishMapToOdomTf() {
      Pose2D map_to_odom = core_->getMapToOdom();

      geometry_msgs::msg::TransformStamped t;
      t.header.stamp    = this->now();
      t.header.frame_id = map_frame_id_;
      t.child_frame_id  = odom_frame_id_;
      pose2DToTransformMsg(map_to_odom, t.transform);
      tf_broadcaster_->sendTransform(t);
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
      int kf_id = -1;
      try {
        kf_id = std::stoi(msg->child_frame_id);
      } catch (const std::exception&) {
        return;
      }

      Pose2D pose             = poseMsgToPose2D(msg->pose.pose);
      bool is_odom_valid      = (msg->pose.covariance[0] < 100.0);
      pose_graph_result_t res = core_->addOdometry(kf_id, pose, is_odom_valid);

      if (res.updated) {
        publishOptimizedPath(msg->header.stamp, res.optimized_poses);
      }
    }

    void loopClosureCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
      int loop_target_id = -1;
      int current_id     = -1;
      try {
        loop_target_id = std::stoi(msg->header.frame_id);
        current_id     = std::stoi(msg->child_frame_id);
      } catch (const std::exception&) {
        return;
      }

      Pose2D rel_pose         = poseMsgToPose2D(msg->pose.pose);
      pose_graph_result_t res = core_->addLoopClosure(loop_target_id, current_id, rel_pose);

      if (res.ignored_missing_node) {
        RCLCPP_WARN(this->get_logger(), "Loop closure node not found in graph. Ignored.");
        return;
      }
      if (res.updated) {
        RCLCPP_INFO(this->get_logger(), "2D Loop Closure Optimized: %d -> %d (iters=%d, cost=%.4f)", current_id, loop_target_id, res.iterations,
                    res.final_cost);
        publishOptimizedPath(msg->header.stamp, res.optimized_poses);
      }
    }

    void publishOptimizedPath(const rclcpp::Time& stamp, const std::map<int, Pose2D>& sorted_poses) {
      nav_msgs::msg::Path path_msg;
      path_msg.header.stamp    = stamp;
      path_msg.header.frame_id = map_frame_id_;

      path_msg.poses.reserve(sorted_poses.size());
      for (const auto& [id, pose] : sorted_poses) {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header          = path_msg.header;
        pose_stamped.header.frame_id = std::to_string(id);
        pose2DToPoseMsg(pose, pose_stamped.pose);
        path_msg.poses.push_back(pose_stamped);
      }
      path_pub_->publish(path_msg);
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::PoseGraphOptimizer)
