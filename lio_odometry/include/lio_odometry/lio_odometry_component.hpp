#pragma once

#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <pcl_conversions/pcl_conversions.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/lio_odometry_core.hpp"

using namespace std::chrono_literals;

namespace simple_slam {

  class LioOdometry : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct LioOdometry node with ROS 2 node options
     * @param options ROS 2 node configuration options
     */
    LioOdometry(const rclcpp::NodeOptions& options) : LioOdometry("", options) {}

    /**
     * @brief Construct LioOdometry node, load parameters, and initialize publishers, subscribers, and timers
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node configuration options
     */
    LioOdometry(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("lio_odometry", name_space, options) {
      odom_frame_id_     = param<std::string>("lio.odom_frame_id", "odom");
      base_frame_id_     = param<std::string>("lio.base_frame_id", "base_link");
      min_range_         = param<double>("lio.min_range", 0.5);
      max_range_         = param<double>("lio.max_range", 50.0);
      stamp_is_scan_end_ = param<bool>("lio.stamp_is_scan_end", false);
      crop_box_enable_   = param<bool>("lio.crop_box.enable", false);
      crop_min_x_        = param<double>("lio.crop_box.min_x", -0.6);
      crop_max_x_        = param<double>("lio.crop_box.max_x", 0.6);
      crop_min_y_        = param<double>("lio.crop_box.min_y", -0.5);
      crop_max_y_        = param<double>("lio.crop_box.max_y", 0.5);
      crop_min_z_        = param<double>("lio.crop_box.min_z", -0.6);
      crop_max_z_        = param<double>("lio.crop_box.max_z", 0.3);
      double pub_rate    = param<double>("lio.local_map.publish_rate", 1.0);
      if (pub_rate <= 0.0) {
        pub_rate = 1.0;
      }

      lio_config_t cfg;
      std::string factor_type_str = param<std::string>("lio.factor_type", "point_to_plane");
      cfg.factor_type             = (factor_type_str == "vgicp" || factor_type_str == "VGICP") ? FactorType::VGICP : FactorType::POINT_TO_PLANE;

      cfg.voxel_size            = param<double>("lio.voxel_size", 0.25);
      cfg.local_map_voxel_size  = param<double>("lio.local_map_voxel_size", 0.25);
      cfg.vgicp_voxel_size      = param<double>("lio.vgicp.voxel_size", 0.5);
      cfg.vgicp_num_neighbors   = param<int>("lio.vgicp.num_neighbors", 10);
      cfg.vgicp_lru_horizon      = param<int>("lio.vgicp.lru_horizon", 100);
      cfg.vgicp_lru_clear_cycle  = param<int>("lio.vgicp.lru_clear_cycle", 10);
      cfg.vgicp_search_offsets   = param<int>("lio.vgicp.search_offsets", 7);
      cfg.vgicp_min_voxel_points = param<int>("lio.vgicp.min_voxel_points", 3);

      cfg.max_correspondences   = param<int>("lio.max_correspondences", 400);
      cfg.min_correspondences   = param<int>("lio.min_correspondences", 20);
      cfg.num_threads           = param<int>("lio.num_threads", 4);
      cfg.opt_outer_iterations  = param<int>("lio.opt_outer_iterations", 4);
      cfg.max_plane_dist        = param<double>("lio.max_plane_dist", 1.0);
      cfg.plane_fit_thresh      = param<double>("lio.plane_fit_thresh", 0.15);
      cfg.enable_deskew         = param<bool>("lio.enable_deskew", true);
      cfg.use_aggregated_factor = param<bool>("lio.use_aggregated_factor", true);

      cfg.kf_min_trans          = param<double>("lio.keyframe.min_trans", 0.5);
      cfg.kf_min_rot            = param<double>("lio.keyframe.min_rot", 0.3);
      cfg.map_update_min_trans  = param<double>("lio.local_map.update_min_trans", 0.3);
      cfg.map_update_min_rot    = param<double>("lio.local_map.update_min_rot", 0.15);
      cfg.local_map_window_size = static_cast<size_t>(param<int>("lio.local_map.window_size", 20));

      cfg.imu_acc_scale                = param<double>("lio.imu_acc_scale", 1.0);
      cfg.imu_gyro_scale               = param<double>("lio.imu_gyro_scale", 1.0);
      cfg.imu_time_offset              = param<double>("lio.imu_time_offset", 0.0);
      cfg.auto_gravity_scale           = param<bool>("lio.auto_gravity_scale", true);
      cfg.use_imu_orientation_attitude = param<bool>("lio.use_imu_orientation_attitude", false);
      cfg.gravity_norm                 = param<double>("lio.gravity", 9.81);
      cfg.init_imu_samples             = param<int>("lio.init_imu_samples", 50);

      cfg.acc_noise         = param<double>("lio.imu.acc_noise", 0.15);
      cfg.gyro_noise        = param<double>("lio.imu.gyro_noise", 0.02);
      cfg.acc_bias_rw       = param<double>("lio.imu.acc_bias_rw", 0.005);
      cfg.gyro_bias_rw      = param<double>("lio.imu.gyro_bias_rw", 0.0005);
      cfg.lidar_pt_sigma    = param<double>("lio.lidar_point_sigma", 0.02);
      cfg.vgicp_sigma       = param<double>("lio.vgicp.sigma", 0.5);
      cfg.range_sigma_slope = param<double>("lio.range_sigma_slope", 0.02);

      cfg.max_acc_bias               = param<double>("lio.max_acc_bias", 3.0);
      cfg.max_gyro_bias              = param<double>("lio.max_gyro_bias", 0.5);
      cfg.max_pose_jump_trans        = param<double>("lio.max_pose_jump_trans", 1.5);
      cfg.max_pose_jump_rot          = param<double>("lio.max_pose_jump_rot", 0.8);
      cfg.max_velocity               = param<double>("lio.max_velocity", 30.0);
      cfg.enable_zupt                = param<bool>("lio.enable_zupt", true);
      cfg.enable_degeneracy_handling = param<bool>("lio.enable_degeneracy_handling", true);
      cfg.degeneracy_thresh_trans    = param<double>("lio.degeneracy_thresh_trans", 200.0);
      cfg.degeneracy_thresh_rot      = param<double>("lio.degeneracy_thresh_rot", 400.0);
      cfg.enable_gravity_attitude    = param<bool>("lio.enable_gravity_attitude", true);
      cfg.gravity_attitude_sigma     = param<double>("lio.gravity_attitude_sigma", 0.08);
      cfg.gravity_align_acc_thresh   = param<double>("lio.gravity_align_acc_thresh", 0.60);
      cfg.near_range_thresh          = param<double>("lio.near_range_thresh", 12.0);
      cfg.near_sample_ratio          = param<double>("lio.near_sample_ratio", 0.60);
      cfg.init_max_acc_std           = param<double>("lio.init_max_acc_std", 0.35);
      cfg.init_max_gyro_norm         = param<double>("lio.init_max_gyro_norm", 0.10);
      cfg.init_max_wait_scans        = param<int>("lio.init_max_wait_scans", 25);

      std::vector<double> ext = param<std::vector<double>>("lio.T_lidar_imu", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
      if (ext.size() == 7) {
        cfg.T_lidar_imu = gtsam::Pose3(gtsam::Rot3::Quaternion(ext[6], ext[3], ext[4], ext[5]), gtsam::Point3(ext[0], ext[1], ext[2]));
      } else {
        RCLCPP_WARN(this->get_logger(), "Invalid T_lidar_imu size. Using identity.");
      }

      // Optional extrinsic T_base_lidar: LiDAR pose expressed in base_link frame [x,y,z,qx,qy,qz,qw]
      // Defaults to identity for backward compatibility; when set, odom->base_link TF reflects base_link accurately.
      std::vector<double> bl_ext = param<std::vector<double>>("lio.T_base_lidar", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
      if (bl_ext.size() == 7) {
        T_base_lidar_ = gtsam::Pose3(gtsam::Rot3::Quaternion(bl_ext[6], bl_ext[3], bl_ext[4], bl_ext[5]),
                                     gtsam::Point3(bl_ext[0], bl_ext[1], bl_ext[2]));
      } else {
        RCLCPP_WARN(this->get_logger(), "Invalid T_base_lidar size. Using identity.");
        T_base_lidar_ = gtsam::Pose3();
      }
      T_lidar_base_ = T_base_lidar_.inverse();

      RCLCPP_INFO(this->get_logger(), "Starting Tightly-Coupled LIO Odometry Node (factor_type: %s)...",
                  cfg.factor_type == FactorType::VGICP ? "VGICP" : "PointToPlane");

      core_ = std::make_unique<LioCore>(cfg);

      tf_broadcaster_    = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      out_cloud_pub_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_matcher/out_points", rclcpp::QoS(10));
      map_pub_           = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_matcher/local_map", rclcpp::QoS(1));
      keyframe_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("scan_matcher/keyframe_odom", rclcpp::QoS(10));

      imu_sub_   = this->create_subscription<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS(),
                                                                    std::bind(&LioOdometry::imuCallback, this, std::placeholders::_1));
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("in_points", rclcpp::SensorDataQoS(),
                                                                            std::bind(&LioOdometry::cloudCallback, this, std::placeholders::_1));

      timer_ = this->create_wall_timer(1s * (1.0 / pub_rate), [this]() {
        if (map_pub_->get_subscription_count() == 0) return;
        auto local_map = core_->getLocalMap();
        if (local_map && !local_map->empty()) {
          sensor_msgs::msg::PointCloud2 map_msg;
          pcl::toROSMsg(*local_map, map_msg);
          map_msg.header.frame_id = odom_frame_id_;
          map_msg.header.stamp    = this->now();
          map_pub_->publish(map_msg);
        }
      });
    }

  private:
    std::string odom_frame_id_, base_frame_id_;
    double min_range_, max_range_;
    bool stamp_is_scan_end_;
    bool crop_box_enable_ = false;
    double crop_min_x_ = -0.6, crop_max_x_ = 0.6;
    double crop_min_y_ = -0.5, crop_max_y_ = 0.5;
    double crop_min_z_ = -0.6, crop_max_z_ = 0.3;
    int keyframe_id_counter_ = 0;
    int log_count_           = 0;
    gtsam::Pose3 T_base_lidar_;
    gtsam::Pose3 T_lidar_base_;

    std::unique_ptr<LioCore> core_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr out_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr keyframe_odom_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    /**
     * @brief Convert a ROS 2 time stamp message to seconds
     * @param stamp ROS 2 time stamp
     * @return Time value in seconds
     */
    static double toSec(const builtin_interfaces::msg::Time& stamp) {
      return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
    }

    /**
     * @brief Convert a timestamp in seconds to an rclcpp::Time object
     * @param sec Time value in seconds
     * @return Corresponding rclcpp::Time instance
     */
    static rclcpp::Time fromSec(double sec) { return rclcpp::Time(static_cast<int64_t>(sec * 1e9)); }

    /**
     * @brief Handle incoming IMU messages and feed them into the LIO core
     * @param msg Incoming IMU sensor message
     */
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
      imu_data_t imu;
      imu.timestamp = toSec(msg->header.stamp);
      imu.acc       = Eigen::Vector3d(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
      imu.gyro      = Eigen::Vector3d(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
      if (msg->orientation_covariance[0] >= 0.0) {
        Eigen::Quaterniond q(msg->orientation.w, msg->orientation.x, msg->orientation.y, msg->orientation.z);
        if (q.coeffs().allFinite() && q.norm() > 0.5) {
          imu.has_orientation = true;
          imu.orientation     = q.normalized();
        }
      }
      core_->pushImu(imu);
      handleOutputs(core_->process());
    }

    /**
     * @brief Handle incoming LiDAR point cloud messages and trigger LIO processing
     * @param msg Incoming PointCloud2 message
     */
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      double scan_duration = 0.0;
      auto raw_pts         = parsePointCloud(msg, scan_duration);
      if (raw_pts.empty()) return;

      double msg_time   = toSec(msg->header.stamp);
      double start_time = stamp_is_scan_end_ ? (msg_time - scan_duration) : msg_time;
      double end_time   = stamp_is_scan_end_ ? msg_time : (msg_time + scan_duration);

      core_->pushScan(msg_time, start_time, end_time, std::move(raw_pts));
      handleOutputs(core_->process());
    }

    /**
     * @brief Log status diagnostics and publish all processed LIO outputs
     * @param outputs Vector of LIO output results produced by the core
     */
    void handleOutputs(const std::vector<lio_output_t>& outputs) {
      for (const auto& out : outputs) {
        if (!out.warning_msg.empty()) {
          RCLCPP_WARN(this->get_logger(), "%s", out.warning_msg.c_str());
        }
        if (out.is_init) {
          RCLCPP_INFO(this->get_logger(), "Tightly-Coupled LIO Initialized! Roll=%.3f, Pitch=%.3f, |acc|=%.3f, acc_scale=%.5f", out.init_roll,
                      out.init_pitch, out.init_acc, out.calibrated_acc_scale);
        } else if (++log_count_ % 10 == 0) {
          auto ypr = out.pose.rotation().ypr();
          RCLCPP_INFO(this->get_logger(), "Pos=(%.2f, %.2f, %.2f), YPR=(%.2f, %.2f, %.2f), |v|=%.2f, imu_dt=%.3f, corresp=%d%s%s%s", out.pose.x(),
                      out.pose.y(), out.pose.z(), ypr(0), ypr(1), ypr(2), out.velocity.norm(), out.imu_dt, out.corresp_count,
                      out.is_degenerate ? " [DEG]" : "", out.is_stationary ? " [ZUPT]" : "", out.used_fallback ? " [FALLBACK]" : "");
        }
        publishOutputs(fromSec(out.stamp), out);
      }
    }

    /**
     * @brief Parse a PointCloud2 message into range-filtered points with relative per-point timestamps
     * @param msg Incoming PointCloud2 message
     * @param scan_duration Output parameter populated with the computed scan duration in seconds
     * @return Vector of parsed points with relative timestamps
     */
    std::vector<point_with_time_t> parsePointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr& msg, double& scan_duration) const {
      int x_off = -1, y_off = -1, z_off = -1, t_off = -1;
      uint8_t t_type = 0;
      std::string t_name;

      for (const auto& f : msg->fields) {
        if (f.name == "x")
          x_off = f.offset;
        else if (f.name == "y")
          y_off = f.offset;
        else if (f.name == "z")
          z_off = f.offset;
        else if (f.name == "time" || f.name == "t" || f.name == "offset_time" || f.name == "timestamp") {
          t_off  = f.offset;
          t_type = f.datatype;
          t_name = f.name;
        }
      }

      if (x_off < 0 || y_off < 0 || z_off < 0) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "PointCloud2 missing x/y/z fields; ignoring scan.");
        scan_duration = 0.0;
        return {};
      }

      const size_t num_pts = msg->width * msg->height;
      std::vector<point_with_time_t> pts;
      pts.reserve(num_pts);

      double min_t        = 1e18;
      double max_t        = -1e18;
      const double min_r2 = min_range_ * min_range_;
      const double max_r2 = max_range_ * max_range_;

      for (size_t i = 0; i < num_pts; ++i) {
        const uint8_t* ptr = &msg->data[i * msg->point_step];
        float x, y, z;
        std::memcpy(&x, ptr + x_off, sizeof(float));
        std::memcpy(&y, ptr + y_off, sizeof(float));
        std::memcpy(&z, ptr + z_off, sizeof(float));

        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
        float r2 = x * x + y * y + z * z;
        if (r2 < min_r2 || r2 > max_r2) continue;
        if (crop_box_enable_ && x >= crop_min_x_ && x <= crop_max_x_ && y >= crop_min_y_ && y <= crop_max_y_ &&
            z >= crop_min_z_ && z <= crop_max_z_) {
          continue;
        }

        double t_val = 0.0;
        if (t_off >= 0) {
          if (t_type == sensor_msgs::msg::PointField::FLOAT32) {
            float v;
            std::memcpy(&v, ptr + t_off, sizeof(float));
            t_val = v;
          } else if (t_type == sensor_msgs::msg::PointField::FLOAT64) {
            double v;
            std::memcpy(&v, ptr + t_off, sizeof(double));
            t_val = v;
          } else if (t_type == sensor_msgs::msg::PointField::UINT32) {
            uint32_t v;
            std::memcpy(&v, ptr + t_off, sizeof(uint32_t));
            t_val = static_cast<double>(v);
          }

          if (t_name == "offset_time" || t_val > 1e12) {
            t_val *= 1e-9;
          } else if (t_name == "t" && t_val > 1e5) {
            t_val *= 1e-9;
          }
        }

        if (t_val < min_t) min_t = t_val;
        if (t_val > max_t) max_t = t_val;
        pts.push_back({Eigen::Vector3f(x, y, z), t_val});
      }

      const bool has_valid_point_time = (t_off >= 0 && max_t > min_t && (max_t - min_t) < 0.5);
      scan_duration                   = has_valid_point_time ? (max_t - min_t) : 0.0;
      for (auto& pt : pts) {
        pt.rel_time = has_valid_point_time ? (pt.rel_time - min_t) : 0.0;
      }
      return pts;
    }

    /**
     * @brief Broadcast odom-to-base TF and publish aligned cloud and keyframe odometry
     * @param stamp Timestamp to attach to published messages and transforms
     * @param out LIO output state and world-frame point cloud to publish
     */
    void publishOutputs(const rclcpp::Time& stamp, const lio_output_t& out) {
      const gtsam::Pose3 base_pose = out.pose * T_lidar_base_;
      auto q                       = base_pose.rotation().toQuaternion();

      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp            = stamp;
      tf_msg.header.frame_id         = odom_frame_id_;
      tf_msg.child_frame_id          = base_frame_id_;
      tf_msg.transform.translation.x = base_pose.x();
      tf_msg.transform.translation.y = base_pose.y();
      tf_msg.transform.translation.z = base_pose.z();
      tf_msg.transform.rotation.x    = q.x();
      tf_msg.transform.rotation.y    = q.y();
      tf_msg.transform.rotation.z    = q.z();
      tf_msg.transform.rotation.w    = q.w();
      tf_broadcaster_->sendTransform(tf_msg);

      sensor_msgs::msg::PointCloud2 out_msg;
      pcl::toROSMsg(*out.world_cloud, out_msg);
      out_msg.header.frame_id = odom_frame_id_;
      out_msg.header.stamp    = stamp;
      out_cloud_pub_->publish(out_msg);

      if (out.is_keyframe) {
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp            = stamp;
        odom_msg.header.frame_id         = odom_frame_id_;
        odom_msg.child_frame_id          = std::to_string(keyframe_id_counter_++);
        odom_msg.pose.pose.position.x    = base_pose.x();
        odom_msg.pose.pose.position.y    = base_pose.y();
        odom_msg.pose.pose.position.z    = base_pose.z();
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();
        odom_msg.pose.covariance[0]      = out.is_valid ? 0.0 : 9999.0;
        odom_msg.pose.covariance[1]      = out.is_degenerate ? 1.0 : 0.0;
        keyframe_odom_pub_->publish(odom_msg);
      }
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::LioOdometry)