#pragma once

#include <exception>
#include <memory>
#include <string>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/loop_closure_core.hpp"
#include "simple_slam/core/ros_cloud_utils.hpp"

namespace simple_slam {

  class LoopClosure : public ext_rclcpp::ExtensionNode {
  public:
    LoopClosure(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : ext_rclcpp::ExtensionNode("loop_closure", options) {
      RCLCPP_INFO(this->get_logger(), "Starting Lightweight 2D Loop Closure Node...");

      loop_closure_config_t cfg;
      cfg.search_radius        = param<double>("loop_closure.search_radius", 3.0);
      cfg.skip_recent_frames   = param<int>("loop_closure.skip_recent_frames", 25);
      cfg.min_loop_interval    = param<int>("loop_closure.min_loop_interval", 15);
      cfg.fitness_score_thresh = param<double>("loop_closure.fitness_score_thresh", 0.15);
      cfg.min_inlier_ratio     = param<double>("loop_closure.min_inlier_ratio", 0.45);
      cfg.voxel_size           = param<double>("loop_closure.voxel_size", 0.05);

      cfg.target_submap_radius = param<int>("loop_closure.target_submap_radius", 4);
      cfg.source_submap_past   = param<int>("loop_closure.source_submap_past", 2);

      cfg.enable_coarse_search = param<bool>("loop_closure.coarse.enable", true);
      cfg.coarse_grid_res      = param<double>("loop_closure.coarse.grid_resolution", 0.10);
      cfg.coarse_search_xy     = param<double>("loop_closure.coarse.search_xy", 1.5);
      cfg.coarse_search_yaw    = param<double>("loop_closure.coarse.search_yaw", 0.60);
      cfg.coarse_xy_step       = param<double>("loop_closure.coarse.xy_step", 0.15);
      cfg.coarse_yaw_step      = param<double>("loop_closure.coarse.yaw_step", 0.087);
      cfg.min_coarse_score     = param<double>("loop_closure.coarse.min_score", 0.30);

      cfg.icp_max_iterations = param<int>("loop_closure.icp.max_iterations", 30);
      cfg.fine_max_corr      = param<double>("loop_closure.icp.max_correspondence_distance", 0.60);
      cfg.inlier_dist        = param<double>("loop_closure.inlier_dist", 0.25);

      fitness_score_thresh_ = cfg.fitness_score_thresh;
      core_                 = std::make_unique<LoopClosureCore>(cfg);

      loop_constraint_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("loop_closure/constraint", rclcpp::QoS(10));

      odom_sub_.subscribe(this, "scan_matcher/keyframe_odom");
      cloud_sub_.subscribe(this, "scan_matcher/out_points");

      sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(30), odom_sub_, cloud_sub_);
      sync_->registerCallback(std::bind(&LoopClosure::syncCallback, this, std::placeholders::_1, std::placeholders::_2));
    }

  private:
    double fitness_score_thresh_ = 0.15;
    std::unique_ptr<LoopClosureCore> core_;

    using SyncPolicy = message_filters::sync_policies::ExactTime<nav_msgs::msg::Odometry, sensor_msgs::msg::PointCloud2>;
    message_filters::Subscriber<nav_msgs::msg::Odometry> odom_sub_;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> cloud_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr loop_constraint_pub_;

    void syncCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg, const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg) {
      int kf_id = -1;
      try {
        kf_id = std::stoi(odom_msg->child_frame_id);
      } catch (const std::exception&) {
        return;
      }

      Pose2D current_pose        = poseMsgToPose2D(odom_msg->pose.pose);
      PointCloud2D current_cloud = rosMsgToPointCloud2D(*cloud_msg);

      loop_closure_result_t res = core_->addKeyframeAndDetect(kf_id, current_pose, current_cloud);

      switch (res.status) {
        case LoopClosureStatus::REJECTED_SCORE:
          RCLCPP_DEBUG(this->get_logger(), "Loop %d -> %d rejected: rmse=%.3f (thresh=%.3f), inlier=%.2f, coarse=%.2f", res.current_id,
                       res.target_id, res.inlier_rmse, fitness_score_thresh_, res.inlier_ratio, res.coarse_score);
          break;
        case LoopClosureStatus::DETECTED:
          RCLCPP_INFO(this->get_logger(), "2D Loop Closure Detected! %d -> %d (rmse=%.3f, inlier=%.2f)", res.current_id, res.target_id,
                      res.inlier_rmse, res.inlier_ratio);
          publishLoopConstraint(res.target_id, res.current_id, res.relative_pose, odom_msg->header.stamp);
          break;
        case LoopClosureStatus::NONE:
        default:
          break;
      }
    }

    void publishLoopConstraint(int target_id, int current_id, const Pose2D& relative_pose, const rclcpp::Time& stamp) {
      nav_msgs::msg::Odometry constraint_msg;
      constraint_msg.header.stamp    = stamp;
      constraint_msg.header.frame_id = std::to_string(target_id);
      constraint_msg.child_frame_id  = std::to_string(current_id);
      pose2DToPoseMsg(relative_pose, constraint_msg.pose.pose);
      loop_constraint_pub_->publish(constraint_msg);
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::LoopClosure)
