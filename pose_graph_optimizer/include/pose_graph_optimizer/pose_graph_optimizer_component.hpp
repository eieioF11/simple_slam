#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/pose_graph_optimizer_core.hpp"

namespace simple_slam {

  class PoseGraphOptimizer : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct PoseGraphOptimizer node, configure GTSAM parameters, and initialize ROS 2 interfaces
     * @param options ROS 2 node configuration options
     */
    PoseGraphOptimizer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : ext_rclcpp::ExtensionNode("pose_graph_optimizer", options) {
      pose_graph_config_t cfg;
      cfg.use_imu                   = param<bool>("pose_graph_optimizer.use_imu", false);
      cfg.relinearize_threshold     = param<double>("pose_graph_optimizer.isam2.relinearizeThreshold", 0.1);
      cfg.relinearize_skip          = param<int>("pose_graph_optimizer.isam2.relinearizeSkip", 1);
      cfg.isam2_update_num          = param<int>("pose_graph_optimizer.isam2.update_num", 3);
      cfg.enable_gravity_prior      = param<bool>("pose_graph_optimizer.enable_gravity_prior", true);
      cfg.gravity_prior_sigma       = param<double>("pose_graph_optimizer.gravity_prior_sigma", 0.04);
      cfg.enable_dynamic_covariance = param<bool>("pose_graph_optimizer.enable_dynamic_covariance", true);

      if (cfg.use_imu) {
        RCLCPP_INFO(this->get_logger(), "Starting GTSAM Pose Graph Optimizer WITH IMU (Tightly-coupled)...");
        cfg.imu_acc_scale  = param<double>("pose_graph_optimizer.imu_acc_scale", 1.0);
        cfg.imu_gyro_scale = param<double>("pose_graph_optimizer.imu_gyro_scale", 1.0);

        std::vector<double> ext = param<std::vector<double>>("pose_graph_optimizer.T_lidar_imu", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
        if (ext.size() == 7) {
          cfg.body_P_sensor = gtsam::Pose3(gtsam::Rot3::Quaternion(ext[6], ext[3], ext[4], ext[5]), gtsam::Point3(ext[0], ext[1], ext[2]));
        } else {
          RCLCPP_WARN(this->get_logger(), "Invalid T_lidar_imu size (expected 7 for [x,y,z,qx,qy,qz,qw]). Using identity.");
          cfg.body_P_sensor = gtsam::Pose3();
        }
      } else {
        RCLCPP_INFO(this->get_logger(), "Starting GTSAM Pose Graph Optimizer WITHOUT IMU (LiOdometry Only)...");
      }

      core_ = std::make_unique<PoseGraphCore>(cfg);

      if (cfg.use_imu) {
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>("imu", rclcpp::QoS(500),
                                                                    std::bind(&PoseGraphOptimizer::imuCallback, this, std::placeholders::_1));
      }

      odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("scan_matcher/keyframe_odom", rclcpp::QoS(10),
                                                                     std::bind(&PoseGraphOptimizer::odomCallback, this, std::placeholders::_1));

      loop_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
          "loop_closure/constraint", rclcpp::QoS(10), std::bind(&PoseGraphOptimizer::loopClosureCallback, this, std::placeholders::_1));

      path_pub_  = this->create_publisher<nav_msgs::msg::Path>("optimized_path", rclcpp::QoS(1));
      graph_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("factor_graph_markers", rclcpp::QoS(1));

      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      tf_timer_       = this->create_wall_timer(std::chrono::milliseconds(50), [this]() { publishMapToOdomTf(); });
    }

  private:
    std::unique_ptr<PoseGraphCore> core_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr tf_timer_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr loop_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr graph_pub_;

    /**
     * @brief Convert a ROS 2 time stamp message to seconds
     * @param stamp ROS 2 time stamp
     * @return Time value in seconds
     */
    static double toSec(const builtin_interfaces::msg::Time& stamp) {
      return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
    }

    /**
     * @brief Convert a ROS geometry_msgs Pose into a GTSAM Pose3
     * @param p ROS pose message
     * @return Equivalent GTSAM Pose3
     */
    static gtsam::Pose3 toGtsamPose(const geometry_msgs::msg::Pose& p) {
      return gtsam::Pose3(gtsam::Rot3::Quaternion(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z),
                          gtsam::Point3(p.position.x, p.position.y, p.position.z));
    }

    /**
     * @brief Broadcast the current map-to-odom TF transform from the pose graph core
     */
    void publishMapToOdomTf() {
      gtsam::Pose3 map_to_odom = core_->getMapToOdom();

      geometry_msgs::msg::TransformStamped t;
      t.header.stamp            = this->now();
      t.header.frame_id         = "map";
      t.child_frame_id          = "odom";
      t.transform.translation.x = map_to_odom.x();
      t.transform.translation.y = map_to_odom.y();
      t.transform.translation.z = map_to_odom.z();

      auto q                 = map_to_odom.rotation().toQuaternion();
      t.transform.rotation.x = q.x();
      t.transform.rotation.y = q.y();
      t.transform.rotation.z = q.z();
      t.transform.rotation.w = q.w();

      tf_broadcaster_->sendTransform(t);
    }

    /**
     * @brief Handle incoming IMU messages and push measurements to the pose graph core
     * @param msg Incoming IMU sensor message
     */
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
      if (!core_->useImu()) return;

      pose_graph_imu_data_t imu;
      imu.timestamp = toSec(msg->header.stamp);
      imu.acc       = Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
      imu.gyro      = Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
      core_->pushImu(imu);
    }

    /**
     * @brief Add a new keyframe odometry factor to the pose graph and publish updated outputs
     * @param msg Keyframe odometry message
     */
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
      int kf_id = -1;
      try {
        kf_id = std::stoi(msg->child_frame_id);
      } catch (const std::exception&) {
        return;
      }

      double timestamp        = toSec(msg->header.stamp);
      gtsam::Pose3 pose       = toGtsamPose(msg->pose.pose);
      bool is_odom_valid      = (msg->pose.covariance[0] < 100.0);
      bool is_degenerate      = (msg->pose.covariance[1] > 0.5);
      pose_graph_result_t res = core_->addOdometry(kf_id, timestamp, pose, is_odom_valid, is_degenerate);

      if (res.gravity_aligned) {
        RCLCPP_INFO(this->get_logger(), "Gravity Alignment Applied: Roll=%.3f, Pitch=%.3f", res.init_roll, res.init_pitch);
      }
      if (res.imu_gap_warnings > 0) {
        RCLCPP_WARN(this->get_logger(), "Large IMU gap detected (%f s). Truncating to prevent explosion.", res.last_imu_gap);
      }
      if (res.updated) {
        publishMapToOdomTf();
        publishOptimizedPath(msg->header.stamp, res.optimized_poses);
      }
    }

    /**
     * @brief Add a loop closure constraint factor to the pose graph and publish updated outputs
     * @param msg Loop closure constraint odometry message
     */
    void loopClosureCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
      int loop_target_id = -1;
      int current_id     = -1;
      try {
        loop_target_id = std::stoi(msg->header.frame_id);
        current_id     = std::stoi(msg->child_frame_id);
      } catch (const std::exception&) {
        return;
      }

      gtsam::Pose3 rel_pose   = toGtsamPose(msg->pose.pose);
      double inlier_rmse      = (msg->pose.covariance[0] > 0.0) ? msg->pose.covariance[0] : -1.0;
      double inlier_ratio     = (msg->pose.covariance[1] > 0.0) ? msg->pose.covariance[1] : -1.0;
      pose_graph_result_t res = core_->addLoopClosure(loop_target_id, current_id, rel_pose, inlier_rmse, inlier_ratio);

      if (res.ignored_missing_node) {
        RCLCPP_WARN(this->get_logger(), "Loop closure node not found in graph. Ignored.");
        return;
      }
      if (res.updated) {
        RCLCPP_INFO(this->get_logger(), "Loop Closure Added: %d -> %d (rmse=%.3f, inlier=%.2f)", current_id, loop_target_id, inlier_rmse,
                    inlier_ratio);
        publishMapToOdomTf();
        publishOptimizedPath(msg->header.stamp, res.optimized_poses);
      }
    }

    /**
     * @brief Publish the sorted set of optimized keyframe poses as a nav_msgs::msg::Path message
     * @param stamp Timestamp to attach to the published path
     * @param sorted_poses Map of keyframe IDs to optimized GTSAM Pose3 values
     */
    void publishOptimizedPath(const rclcpp::Time& stamp, const std::map<int, gtsam::Pose3>& sorted_poses) {
      nav_msgs::msg::Path path_msg;
      path_msg.header.stamp    = stamp;
      path_msg.header.frame_id = "map";

      path_msg.poses.reserve(sorted_poses.size());
      for (const auto& [id, pose] : sorted_poses) {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header          = path_msg.header;
        pose_stamped.header.frame_id = std::to_string(id);

        pose_stamped.pose.position.x = pose.x();
        pose_stamped.pose.position.y = pose.y();
        pose_stamped.pose.position.z = pose.z();

        auto q                          = pose.rotation().toQuaternion();
        pose_stamped.pose.orientation.w = q.w();
        pose_stamped.pose.orientation.x = q.x();
        pose_stamped.pose.orientation.y = q.y();
        pose_stamped.pose.orientation.z = q.z();

        path_msg.poses.push_back(pose_stamped);
      }
      path_pub_->publish(path_msg);
    }
  };
} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::PoseGraphOptimizer)