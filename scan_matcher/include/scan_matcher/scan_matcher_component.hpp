#pragma once

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/ros_cloud_utils.hpp"
#include "simple_slam/core/scan_matcher_core.hpp"

using namespace std::chrono_literals;

namespace simple_slam {

  class ScanMatcher : public ext_rclcpp::ExtensionNode {
  public:
    ScanMatcher(const rclcpp::NodeOptions& options) : ScanMatcher("", options) {}
    ScanMatcher(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("scan_matcher", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "Starting Lightweight 2D Scan Matcher (LiDAR + IMU)...");

      odom_frame_id_             = param<std::string>("scan_matcher.odom_frame_id", "odom");
      base_frame_id_             = param<std::string>("scan_matcher.base_frame_id", "base_link");
      double local_map_pub_rate  = param<double>("scan_matcher.local_map.publish_rate", 2.0);
      use_scan_tf_               = param<bool>("scan_matcher.use_scan_tf", true);

      scan_matcher_config_t cfg;
      cfg.voxel_grid_size   = param<double>("scan_matcher.voxel_grid.size", 0.05);
      cfg.ror_radius        = param<double>("scan_matcher.radius_outlier_removal.radius", 0.15);
      cfg.ror_min_neighbors = param<int>("scan_matcher.radius_outlier_removal.min_neighbors", 2);
      cfg.min_range         = param<double>("scan_matcher.min_range", 0.15);
      cfg.max_range         = param<double>("scan_matcher.max_range", 20.0);

      cfg.use_imu                  = param<bool>("scan_matcher.imu.enable", true);
      cfg.enable_deskew            = param<bool>("scan_matcher.imu.enable_deskew", true);
      cfg.auto_calibrate_gyro_bias = param<bool>("scan_matcher.imu.auto_calibrate_bias", true);
      cfg.init_imu_samples         = param<int>("scan_matcher.imu.init_samples", 50);
      cfg.imu_gyro_scale           = param<double>("scan_matcher.imu.gyro_scale", 1.0);
      cfg.imu_timeout_sec          = param<double>("scan_matcher.imu.timeout_sec", 0.5);
      cfg.max_imu_yaw_rate         = param<double>("scan_matcher.imu.max_yaw_rate", 6.0);

      std::vector<double> imu_quat = param<std::vector<double>>("scan_matcher.imu.q_base_imu", {0.0, 0.0, 0.0, 1.0});
      if (imu_quat.size() == 4) {
        Eigen::Quaterniond q(imu_quat[3], imu_quat[0], imu_quat[1], imu_quat[2]);
        if (q.norm() > 1e-6) {
          cfg.R_base_imu = q.normalized().toRotationMatrix();
        }
      }

      cfg.kf_min_trans          = param<double>("scan_matcher.keyframe.min_trans", 0.20);
      cfg.kf_min_rot            = param<double>("scan_matcher.keyframe.min_rot", 0.15);
      cfg.local_map_window_size = static_cast<size_t>(param<int>("scan_matcher.local_map.window_size", 15));
      cfg.local_map_voxel_size  = param<double>("scan_matcher.local_map.voxel_size", 0.05);

      cfg.stop_velocity_trans = param<double>("scan_matcher.stop_velocity.trans", 0.015);
      cfg.stop_velocity_rot   = param<double>("scan_matcher.stop_velocity.rot", 0.01);

      cfg.icp_max_iterations      = param<int>("scan_matcher.icp.max_iterations", 25);
      cfg.icp_max_corr_dist       = param<double>("scan_matcher.icp.max_correspondence_distance", 0.50);
      cfg.icp_trans_epsilon       = param<double>("scan_matcher.icp.trans_epsilon", 1e-4);
      cfg.icp_rot_epsilon         = param<double>("scan_matcher.icp.rot_epsilon", 1e-4);
      cfg.icp_huber_delta         = param<double>("scan_matcher.icp.huber_delta", 0.15);
      cfg.icp_lm_damping          = param<double>("scan_matcher.icp.lm_damping", 1e-3);
      cfg.icp_max_line_seg_dist   = param<double>("scan_matcher.icp.max_line_seg_dist", 0.35);
      cfg.icp_use_point_to_line   = param<bool>("scan_matcher.icp.use_point_to_line", true);
      cfg.icp_min_correspondences = param<int>("scan_matcher.icp.min_correspondences", 12);

      cfg.enable_correlative_fallback = param<bool>("scan_matcher.fallback.enable", true);
      cfg.fallback_rmse_thresh        = param<double>("scan_matcher.fallback.rmse_thresh", 0.18);
      cfg.max_valid_rmse              = param<double>("scan_matcher.max_valid_rmse", 0.35);
      cfg.min_valid_inlier_ratio      = param<double>("scan_matcher.min_valid_inlier_ratio", 0.30);

      use_imu_ = cfg.use_imu;
      core_    = std::make_unique<ScanMatcherCore>(cfg);

      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      if (use_scan_tf_) {
        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
      }

      out_cloud_pub_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_matcher/out_points", rclcpp::QoS(10));
      map_pub_           = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_matcher/local_map", rclcpp::QoS(1));
      keyframe_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("scan_matcher/keyframe_odom", rclcpp::QoS(10));

      scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
          "in_scan", rclcpp::SensorDataQoS(), std::bind(&ScanMatcher::scanCallback, this, std::placeholders::_1));

      if (use_imu_) {
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "imu", rclcpp::SensorDataQoS(), std::bind(&ScanMatcher::imuCallback, this, std::placeholders::_1));
      }

      if (local_map_pub_rate > 0.0) {
        auto period = std::chrono::duration<double>(1.0 / local_map_pub_rate);
        timer_      = this->create_wall_timer(std::chrono::duration_cast<std::chrono::milliseconds>(period), [this]() {
          PointCloud2D local_map = core_->getLocalMap();
          if (!local_map.empty()) {
            map_pub_->publish(pointCloud2DToRosMsg(local_map, odom_frame_id_, this->now()));
          }
        });
      }

      RCLCPP_INFO(this->get_logger(), "2D Scan Matcher ready (odom=%s, base=%s, imu=%s, PL-ICP=%s)", odom_frame_id_.c_str(),
                  base_frame_id_.c_str(), use_imu_ ? "ON" : "OFF", cfg.icp_use_point_to_line ? "ON" : "OFF");
    }

  private:
    std::string odom_frame_id_;
    std::string base_frame_id_;
    bool use_imu_     = true;
    bool use_scan_tf_ = true;
    int log_count_    = 0;

    bool cached_laser_tf_valid_ = false;
    std::string cached_laser_frame_;
    Pose2D cached_base_to_laser_ = Pose2D::identity();

    std::unique_ptr<ScanMatcherCore> core_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr out_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr keyframe_odom_pub_;

    static double toSec(const builtin_interfaces::msg::Time& stamp) {
      return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
    }

    Pose2D lookupLaserToBase(const std::string& laser_frame) {
      if (!use_scan_tf_ || !tf_buffer_ || laser_frame.empty() || laser_frame == base_frame_id_) {
        return Pose2D::identity();
      }
      if (cached_laser_tf_valid_ && cached_laser_frame_ == laser_frame) {
        return cached_base_to_laser_;
      }
      try {
        auto tf = tf_buffer_->lookupTransform(base_frame_id_, laser_frame, tf2::TimePointZero);
        const auto& tr = tf.transform.translation;
        const auto& q  = tf.transform.rotation;
        cached_base_to_laser_  = Pose2D(tr.x, tr.y, Pose2D::quatToYaw(q.x, q.y, q.z, q.w));
        cached_laser_frame_    = laser_frame;
        cached_laser_tf_valid_ = true;
        RCLCPP_INFO(this->get_logger(), "Resolved static laser TF (%s -> %s): x=%.3f y=%.3f yaw=%.3f", base_frame_id_.c_str(),
                    laser_frame.c_str(), cached_base_to_laser_.x, cached_base_to_laser_.y, cached_base_to_laser_.theta);
        return cached_base_to_laser_;
      } catch (const tf2::TransformException&) {
        return Pose2D::identity();
      }
    }

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
      ImuData2D imu;
      imu.timestamp = toSec(msg->header.stamp);
      imu.gyro      = Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
      core_->pushImu(imu);
    }

    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
      if (msg->ranges.empty()) return;

      const Pose2D T_base_laser = lookupLaserToBase(msg->header.frame_id);
      const float c_bl          = static_cast<float>(std::cos(T_base_laser.theta));
      const float s_bl          = static_cast<float>(std::sin(T_base_laser.theta));
      const float tx_bl         = static_cast<float>(T_base_laser.x);
      const float ty_bl         = static_cast<float>(T_base_laser.y);

      const float time_inc = (std::isfinite(msg->time_increment) && std::abs(msg->time_increment) < 0.05f)
                                 ? msg->time_increment
                                 : ((msg->ranges.size() > 1 && msg->scan_time > 0.0f && msg->scan_time < 0.5f)
                                        ? (msg->scan_time / static_cast<float>(msg->ranges.size() - 1))
                                        : 0.0f);

      std::vector<ScanPoint2D> raw_scan;
      raw_scan.reserve(msg->ranges.size());

      float angle = msg->angle_min;
      for (size_t i = 0; i < msg->ranges.size(); ++i, angle += msg->angle_increment) {
        const float r = msg->ranges[i];
        if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) continue;

        const float lx = r * std::cos(angle);
        const float ly = r * std::sin(angle);
        ScanPoint2D sp;
        sp.x        = c_bl * lx - s_bl * ly + tx_bl;
        sp.y        = s_bl * lx + c_bl * ly + ty_bl;
        sp.rel_time = static_cast<float>(i) * time_inc;
        raw_scan.push_back(sp);
      }

      const double stamp_sec    = toSec(msg->header.stamp);
      scan_matcher_result_t res = core_->processScan(stamp_sec, raw_scan);
      if (!res.success) return;

      if (res.is_init) {
        RCLCPP_INFO(this->get_logger(), "Initialized 2D local map with %d points.", res.inlier_count);
      } else if (++log_count_ % 20 == 0) {
        RCLCPP_INFO(this->get_logger(), "Pose=(%.2f, %.2f, %.2f rad) rmse=%.3f inlier=%.2f imu=%s%s", res.pose.x, res.pose.y, res.pose.theta,
                    res.rmse, res.inlier_ratio, res.used_imu ? "yes" : "fallback", res.used_fallback ? " [correlative]" : "");
      }

      publishTf(msg->header.stamp, res.pose);

      if (!res.world_cloud.empty()) {
        out_cloud_pub_->publish(pointCloud2DToRosMsg(res.world_cloud, odom_frame_id_, msg->header.stamp));
      }

      if (res.is_keyframe) {
        publishKeyframeOdom(msg->header.stamp, res.keyframe_id, res.pose, res.is_valid);
      }
    }

    void publishTf(const rclcpp::Time& stamp, const Pose2D& pose) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp    = stamp;
      t.header.frame_id = odom_frame_id_;
      t.child_frame_id  = base_frame_id_;
      pose2DToTransformMsg(pose, t.transform);
      tf_broadcaster_->sendTransform(t);
    }

    void publishKeyframeOdom(const rclcpp::Time& stamp, int kf_id, const Pose2D& pose, bool is_valid) {
      nav_msgs::msg::Odometry odom_msg;
      odom_msg.header.stamp       = stamp;
      odom_msg.header.frame_id    = odom_frame_id_;
      odom_msg.child_frame_id     = std::to_string(kf_id);
      pose2DToPoseMsg(pose, odom_msg.pose.pose);
      odom_msg.pose.covariance[0] = is_valid ? 0.0 : 9999.0;
      keyframe_odom_pub_->publish(odom_msg);
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::ScanMatcher)
