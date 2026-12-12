#pragma once

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "extension_node/extension_node.hpp"

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>

#define USE_SMALL_GICP
#include <small_gicp/pcl/pcl_registration.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <string>
#include <vector>

namespace simple_slam {

  struct KeyFrame {
    int id;
    Eigen::Matrix4d pose;
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
  };

  class LoopClosure : public ext_rclcpp::ExtensionNode {
  public:
    LoopClosure(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : ext_rclcpp::ExtensionNode("loop_closure", options) {
      RCLCPP_INFO(this->get_logger(), "Starting Loop Closure Node...");

      search_radius_                  = param<double>("loop_closure.search_radius", 15.0);
      skip_recent_frames_             = param<int>("loop_closure.skip_recent_frames", 50);
      fitness_score_thresh_           = param<double>("loop_closure.fitness_score_thresh", 0.65);
      voxel_size_                     = param<double>("loop_closure.voxel_size", 0.3);
      GICP_MAX_ITERATIONS             = param<int>("loop_closure.gicp.max_iterations", 50);
      SGICP_NUM_THREADS               = param<int>("loop_closure.sgicp.num_threads", 4);
      SGICP_CORRESPONDENCE_RANDOMNESS = param<int>("loop_closure.sgicp.correspondence_randomness", 20);
      SGICP_VOXEL_RESOLUTION          = param<double>("loop_closure.sgicp.voxel_resolution", 1.0);
      SGICP_REGISTRATION_TYPE         = param<std::string>("loop_closure.sgicp.registration_type", "GICP");

      loop_constraint_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("loop_closure/constraint", rclcpp::QoS(10));

      odom_sub_.subscribe(this, "scan_matcher/keyframe_odom");
      cloud_sub_.subscribe(this, "scan_matcher/out_points");

      sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(50), odom_sub_, cloud_sub_);
      sync_->registerCallback(std::bind(&LoopClosure::syncCallback, this, std::placeholders::_1, std::placeholders::_2));
    }

  private:
    double search_radius_;
    int skip_recent_frames_;
    double fitness_score_thresh_;
    double voxel_size_;
    int GICP_MAX_ITERATIONS;
    int SGICP_NUM_THREADS;
    int SGICP_CORRESPONDENCE_RANDOMNESS;
    double SGICP_VOXEL_RESOLUTION;
    std::string SGICP_REGISTRATION_TYPE;

    std::vector<KeyFrame> keyframes_;
    std::mutex mtx_;

    int last_matched_current_id_ = -1;

    using SyncPolicy = message_filters::sync_policies::ExactTime<nav_msgs::msg::Odometry, sensor_msgs::msg::PointCloud2>;
    message_filters::Subscriber<nav_msgs::msg::Odometry> odom_sub_;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> cloud_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr loop_constraint_pub_;

    void syncCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg, const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg) {
      std::lock_guard<std::mutex> lock(mtx_);

      int kf_id = -1;
      try {
        kf_id = std::stoi(odom_msg->child_frame_id);
      } catch (const std::exception& e) {
        return;
      }

      Eigen::Matrix4d current_pose   = Eigen::Matrix4d::Identity();
      current_pose.block<3, 3>(0, 0) = Eigen::Quaterniond(odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x,
                                                          odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z)
                                           .toRotationMatrix();
      current_pose(0, 3)             = odom_msg->pose.pose.position.x;
      current_pose(1, 3)             = odom_msg->pose.pose.position.y;
      current_pose(2, 3)             = odom_msg->pose.pose.position.z;

      pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::fromROSMsg(*cloud_msg, *current_cloud);

      pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
      voxel_filter.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
      voxel_filter.setInputCloud(current_cloud);
      voxel_filter.filter(*downsampled_cloud);

      KeyFrame kf;
      kf.id    = kf_id;
      kf.pose  = current_pose;
      kf.cloud = downsampled_cloud;
      keyframes_.push_back(kf);

      if (keyframes_.size() < static_cast<size_t>(skip_recent_frames_ + 1)) {
        return;
      }

      int loop_candidate_id       = -1;
      double min_dist             = search_radius_;
      Eigen::Vector3d current_pos = current_pose.block<3, 1>(0, 3);

      for (size_t i = 0; i < keyframes_.size() - static_cast<size_t>(skip_recent_frames_); ++i) {
        Eigen::Vector3d past_pos = keyframes_[i].pose.block<3, 1>(0, 3);
        double dist_2d           = (current_pos.head<2>() - past_pos.head<2>()).norm();

        if (dist_2d < min_dist) {
          min_dist          = dist_2d;
          loop_candidate_id = keyframes_[i].id;
        }
      }

      if (loop_candidate_id != -1) {
        verifyLoopClosure(loop_candidate_id, kf, odom_msg->header.stamp);
      }
    }

    void verifyLoopClosure(int target_id, const KeyFrame& current_kf, const rclcpp::Time& stamp) {
      if (last_matched_current_id_ != -1 && current_kf.id - last_matched_current_id_ < 20) {
        return;
      }

      auto target_it = std::find_if(keyframes_.begin(), keyframes_.end(), [target_id](const KeyFrame& k) { return k.id == target_id; });
      if (target_it == keyframes_.end()) return;

      int target_idx = std::distance(keyframes_.begin(), target_it);
      int t_start    = std::max(0, target_idx - 5);
      int t_end      = std::min(static_cast<int>(keyframes_.size()) - 1, target_idx + 5);

      pcl::PointCloud<pcl::PointXYZ>::Ptr target_world(new pcl::PointCloud<pcl::PointXYZ>);
      for (int i = t_start; i <= t_end; ++i) {
        *target_world += *keyframes_[i].cloud;
      }
      pcl::PointCloud<pcl::PointXYZ>::Ptr target_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::transformPointCloud(*target_world, *target_cloud, target_it->pose.inverse().cast<float>());

      int cur_idx = static_cast<int>(keyframes_.size()) - 1;
      int s_start = std::max(0, cur_idx - 2);
      pcl::PointCloud<pcl::PointXYZ>::Ptr source_world(new pcl::PointCloud<pcl::PointXYZ>);
      for (int i = s_start; i <= cur_idx; ++i) {
        *source_world += *keyframes_[i].cloud;
      }
      pcl::PointCloud<pcl::PointXYZ>::Ptr source_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::transformPointCloud(*source_world, *source_cloud, current_kf.pose.inverse().cast<float>());

      Eigen::Matrix4d initial_guess   = Eigen::Matrix4d::Identity();
      initial_guess.block<3, 3>(0, 0) = target_it->pose.block<3, 3>(0, 0).transpose() * current_kf.pose.block<3, 3>(0, 0);

      pcl::PointCloud<pcl::PointXYZ> aligned_cloud;
      Eigen::Matrix4d relative_pose = initial_guess;

#ifdef USE_SMALL_GICP
      small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> coarse;
      coarse.setInputTarget(target_cloud);
      coarse.setInputSource(source_cloud);
      coarse.setMaximumIterations(GICP_MAX_ITERATIONS);
      coarse.setNumThreads(SGICP_NUM_THREADS);
      coarse.setCorrespondenceRandomness(SGICP_CORRESPONDENCE_RANDOMNESS);
      coarse.setMaxCorrespondenceDistance(search_radius_);
      coarse.setRegistrationType("GICP");
      coarse.align(aligned_cloud, initial_guess.cast<float>());

      small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> fine;
      fine.setInputTarget(target_cloud);
      fine.setInputSource(source_cloud);
      fine.setMaximumIterations(GICP_MAX_ITERATIONS);
      fine.setNumThreads(SGICP_NUM_THREADS);
      fine.setCorrespondenceRandomness(SGICP_CORRESPONDENCE_RANDOMNESS);
      fine.setMaxCorrespondenceDistance(2.0);
      fine.setRegistrationType("GICP");
      fine.align(aligned_cloud, coarse.getFinalTransformation());
      relative_pose = fine.getFinalTransformation().cast<double>();
#else
      pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
      gicp.setInputTarget(target_cloud);
      gicp.setInputSource(source_cloud);
      gicp.setMaximumIterations(GICP_MAX_ITERATIONS);
      gicp.setMaxCorrespondenceDistance(search_radius_);
      gicp.align(aligned_cloud, initial_guess.cast<float>());
      relative_pose = gicp.getFinalTransformation().cast<double>();
#endif

      pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
      kdtree.setInputCloud(target_cloud);
      int inlier_count              = 0;
      double sq_dist_sum            = 0.0;
      const double inlier_thresh_sq = 1.0 * 1.0;

      std::vector<int> idx(1);
      std::vector<float> sq_dist(1);
      for (const auto& pt : aligned_cloud.points) {
        if (kdtree.nearestKSearch(pt, 1, idx, sq_dist) > 0 && sq_dist[0] < inlier_thresh_sq) {
          inlier_count++;
          sq_dist_sum += sq_dist[0];
        }
      }

      double inlier_ratio = aligned_cloud.empty() ? 0.0 : static_cast<double>(inlier_count) / aligned_cloud.size();
      double inlier_rmse  = (inlier_count > 0) ? std::sqrt(sq_dist_sum / inlier_count) : 999.0;

      if (inlier_ratio < 0.30 || inlier_rmse > fitness_score_thresh_) {
        RCLCPP_INFO(this->get_logger(), "Loop %d -> %d rejected: rmse=%.3f (thresh=%.3f), inlier=%.2f", current_kf.id, target_id, inlier_rmse,
                    fitness_score_thresh_, inlier_ratio);
        return;
      }

      if (std::abs(relative_pose(2, 3)) > 3.0) {
        RCLCPP_WARN(this->get_logger(), "Rejected Loop Closure: Large Z diff (%f m)", relative_pose(2, 3));
        return;
      }

      RCLCPP_INFO(this->get_logger(), "Loop Closure Detected! %d -> %d (rmse=%.3f, inlier=%.2f)", current_kf.id, target_id, inlier_rmse,
                  inlier_ratio);

      publishLoopConstraint(target_id, current_kf.id, relative_pose, stamp);
      last_matched_current_id_ = current_kf.id;
    }

    void publishLoopConstraint(int target_id, int current_id, const Eigen::Matrix4d& relative_pose, const rclcpp::Time& stamp) {
      nav_msgs::msg::Odometry constraint_msg;
      constraint_msg.header.stamp    = stamp;
      constraint_msg.header.frame_id = std::to_string(target_id);
      constraint_msg.child_frame_id  = std::to_string(current_id);

      constraint_msg.pose.pose.position.x = relative_pose(0, 3);
      constraint_msg.pose.pose.position.y = relative_pose(1, 3);
      constraint_msg.pose.pose.position.z = relative_pose(2, 3);

      Eigen::Matrix3d R = relative_pose.block<3, 3>(0, 0);
      Eigen::Quaterniond q(R);
      constraint_msg.pose.pose.orientation.x = q.x();
      constraint_msg.pose.pose.orientation.y = q.y();
      constraint_msg.pose.pose.orientation.z = q.z();
      constraint_msg.pose.pose.orientation.w = q.w();

      loop_constraint_pub_->publish(constraint_msg);
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::LoopClosure)