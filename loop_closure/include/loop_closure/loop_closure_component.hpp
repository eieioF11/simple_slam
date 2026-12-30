#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/loop_closure_core.hpp"

namespace simple_slam {

  class LoopClosure : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct LoopClosure node, load parameters, initialize subscriptions, and start the worker thread
     * @param options ROS 2 node configuration options
     */
    LoopClosure(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : ext_rclcpp::ExtensionNode("loop_closure", options) {
      RCLCPP_INFO(this->get_logger(), "Starting Loop Closure Node...");

      loop_closure_config_t cfg;
      cfg.search_radius               = param<double>("loop_closure.search_radius", 15.0);
      cfg.skip_recent_frames          = param<int>("loop_closure.skip_recent_frames", 50);
      cfg.fitness_score_thresh        = param<double>("loop_closure.fitness_score_thresh", 0.65);
      cfg.voxel_size                  = param<double>("loop_closure.voxel_size", 0.3);
      cfg.gicp_max_iterations         = param<int>("loop_closure.gicp.max_iterations", 50);
      cfg.sgicp_num_threads           = param<int>("loop_closure.sgicp.num_threads", 4);
      cfg.sgicp_correspondence_random = param<int>("loop_closure.sgicp.correspondence_randomness", 20);
      cfg.sgicp_voxel_resolution      = param<double>("loop_closure.sgicp.voxel_resolution", 1.0);
      cfg.sgicp_reg_type              = param<std::string>("loop_closure.sgicp.registration_type", "GICP");

      fitness_score_thresh_ = cfg.fitness_score_thresh;
      core_                 = std::make_unique<LoopClosureCore>(cfg);

      loop_constraint_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("loop_closure/constraint", rclcpp::QoS(10));

      path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
          "optimized_path", rclcpp::QoS(10), std::bind(&LoopClosure::pathCallback, this, std::placeholders::_1));

      odom_sub_.subscribe(this, "scan_matcher/keyframe_odom");
      cloud_sub_.subscribe(this, "scan_matcher/out_points");

      sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(50), odom_sub_, cloud_sub_);
      sync_->registerCallback(std::bind(&LoopClosure::syncCallback, this, std::placeholders::_1, std::placeholders::_2));

      worker_thread_ = std::thread(&LoopClosure::workerLoop, this);
    }

    /**
     * @brief Stop and join the background loop-closure worker thread upon destruction
     */
    ~LoopClosure() override {
      {
        std::lock_guard<std::mutex> lock(queue_mtx_);
        stop_worker_ = true;
      }
      queue_cv_.notify_all();
      if (worker_thread_.joinable()) {
        worker_thread_.join();
      }
    }

  private:
    struct PendingKeyframe {
      int kf_id;
      rclcpp::Time stamp;
      Eigen::Matrix4d pose;
      pcl::PointCloud<pcl::PointXYZ>::Ptr cloud;
    };

    double fitness_score_thresh_;
    std::unique_ptr<LoopClosureCore> core_;

    using SyncPolicy = message_filters::sync_policies::ExactTime<nav_msgs::msg::Odometry, sensor_msgs::msg::PointCloud2>;
    message_filters::Subscriber<nav_msgs::msg::Odometry> odom_sub_;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> cloud_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr loop_constraint_pub_;

    std::mutex queue_mtx_;
    std::condition_variable queue_cv_;
    std::deque<PendingKeyframe> pending_queue_;
    bool stop_worker_ = false;
    std::thread worker_thread_;

    /**
     * @brief Convert a ROS geometry_msgs Pose into a 4x4 Eigen homogeneous transformation matrix
     * @param p ROS pose message
     * @return 4x4 homogeneous transformation matrix
     */
    static Eigen::Matrix4d toEigenPose(const geometry_msgs::msg::Pose& p) {
      Eigen::Matrix4d pose   = Eigen::Matrix4d::Identity();
      pose.block<3, 3>(0, 0) = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z).normalized().toRotationMatrix();
      pose(0, 3)             = p.position.x;
      pose(1, 3)             = p.position.y;
      pose(2, 3)             = p.position.z;
      return pose;
    }

    /**
     * @brief Update cached keyframe poses from the latest optimized trajectory path
     * @param path_msg Optimized path message from the pose graph optimizer
     */
    void pathCallback(const nav_msgs::msg::Path::SharedPtr path_msg) {
      std::vector<std::pair<int, Eigen::Matrix4d>> optimized_poses;
      optimized_poses.reserve(path_msg->poses.size());
      for (const auto& ps : path_msg->poses) {
        int id = -1;
        try {
          id = std::stoi(ps.header.frame_id);
        } catch (const std::exception&) {
          continue;
        }
        optimized_poses.emplace_back(id, toEigenPose(ps.pose));
      }
      core_->updateOptimizedPoses(optimized_poses);
    }

    /**
     * @brief Enqueue synchronized keyframe odometry and point cloud pairs for background loop detection
     * @param odom_msg Keyframe odometry message
     * @param cloud_msg Synchronized keyframe point cloud message
     */
    void syncCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg, const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg) {
      int kf_id = -1;
      try {
        kf_id = std::stoi(odom_msg->child_frame_id);
      } catch (const std::exception&) {
        return;
      }

      // Ignore invalid/fallback odometry frames for loop closure
      if (odom_msg->pose.covariance[0] >= 100.0) {
        return;
      }

      Eigen::Matrix4d current_pose = toEigenPose(odom_msg->pose.pose);
      pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::fromROSMsg(*cloud_msg, *current_cloud);

      {
        std::lock_guard<std::mutex> lock(queue_mtx_);
        if (pending_queue_.size() >= 100) {
          pending_queue_.pop_front();
        }
        pending_queue_.push_back({kf_id, rclcpp::Time(odom_msg->header.stamp), current_pose, std::move(current_cloud)});
      }
      queue_cv_.notify_one();
    }

    /**
     * @brief Background worker loop that consumes queued keyframes and runs loop closure detection
     */
    void workerLoop() {
      while (true) {
        PendingKeyframe item;
        {
          std::unique_lock<std::mutex> lock(queue_mtx_);
          queue_cv_.wait(lock, [this]() { return stop_worker_ || !pending_queue_.empty(); });
          if (stop_worker_) break;
          item = std::move(pending_queue_.front());
          pending_queue_.pop_front();
        }

        loop_closure_result_t res = core_->addKeyframeAndDetect(item.kf_id, item.pose, item.cloud);
        switch (res.status) {
          case LoopClosureStatus::REJECTED_SCORE:
            RCLCPP_INFO(this->get_logger(), "Loop %d -> %d rejected: rmse=%.3f (thresh=%.3f), inlier=%.2f", res.current_id, res.target_id,
                        res.inlier_rmse, fitness_score_thresh_, res.inlier_ratio);
            break;
          case LoopClosureStatus::REJECTED_Z:
            RCLCPP_WARN(this->get_logger(), "Rejected Loop Closure: Large Z diff (%f m)", res.relative_pose(2, 3));
            break;
          case LoopClosureStatus::DETECTED:
            RCLCPP_INFO(this->get_logger(), "Loop Closure Detected! %d -> %d (rmse=%.3f, inlier=%.2f)", res.current_id, res.target_id,
                        res.inlier_rmse, res.inlier_ratio);
            publishLoopConstraint(res.target_id, res.current_id, res.relative_pose, res.inlier_rmse, res.inlier_ratio, item.stamp);
            break;
          case LoopClosureStatus::NONE:
          default:
            break;
        }
      }
    }

    /**
     * @brief Publish a detected loop closure relative pose constraint to the pose graph optimizer
     * @param target_id Keyframe ID of the matched historical target frame
     * @param current_id Keyframe ID of the current query frame
     * @param relative_pose Estimated relative transformation from target to current keyframe
     * @param inlier_rmse Registration inlier root-mean-square error
     * @param inlier_ratio Fraction of correspondences classified as inliers
     * @param stamp Timestamp of the current keyframe
     */
    void publishLoopConstraint(int target_id, int current_id, const Eigen::Matrix4d& relative_pose, double inlier_rmse, double inlier_ratio,
                               const rclcpp::Time& stamp) {
      nav_msgs::msg::Odometry constraint_msg;
      constraint_msg.header.stamp    = stamp;
      constraint_msg.header.frame_id = std::to_string(target_id);
      constraint_msg.child_frame_id  = std::to_string(current_id);

      constraint_msg.pose.pose.position.x = relative_pose(0, 3);
      constraint_msg.pose.pose.position.y = relative_pose(1, 3);
      constraint_msg.pose.pose.position.z = relative_pose(2, 3);

      Eigen::Quaterniond q(relative_pose.block<3, 3>(0, 0));
      q.normalize();
      constraint_msg.pose.pose.orientation.x = q.x();
      constraint_msg.pose.pose.orientation.y = q.y();
      constraint_msg.pose.pose.orientation.z = q.z();
      constraint_msg.pose.pose.orientation.w = q.w();

      // Encode registration quality for PoseGraphOptimizer dynamic loop covariance scaling
      constraint_msg.pose.covariance[0] = inlier_rmse;
      constraint_msg.pose.covariance[1] = inlier_ratio;

      loop_constraint_pub_->publish(constraint_msg);
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::LoopClosure)
