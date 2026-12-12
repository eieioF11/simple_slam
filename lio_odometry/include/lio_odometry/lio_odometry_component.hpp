#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <Eigen/Dense>
#include <omp.h>

#include "extension_node/extension_node.hpp"

using namespace std::chrono_literals;
using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::V;
using gtsam::symbol_shorthand::X;

namespace simple_slam {

  class PointToPlaneFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
  public:
    PointToPlaneFactor(gtsam::Key pose_key,
                       const gtsam::Point3& source_point,
                       const gtsam::Point3& target_point,
                       const gtsam::Vector3& normal,
                       const gtsam::SharedNoiseModel& noise_model)
        : NoiseModelFactor1<gtsam::Pose3>(noise_model, pose_key),
          p_(source_point),
          q_(target_point),
          n_(normal.normalized()) {}

    gtsam::Vector evaluateError(const gtsam::Pose3& pose, gtsam::Matrix* H = nullptr) const override {
      gtsam::Matrix36 H_pose;
      gtsam::Point3 p_world = pose.transformFrom(p_, H ? &H_pose : nullptr);
      double error          = n_.dot(p_world - q_);

      if (H) {
        *H = n_.transpose() * H_pose;
      }
      return (gtsam::Vector(1) << error).finished();
    }

  private:
    gtsam::Point3 p_;
    gtsam::Point3 q_;
    gtsam::Vector3 n_;
  };

  struct PointWithTime {
    Eigen::Vector3f p;
    double rel_time;
  };

  struct BufferedScan {
    sensor_msgs::msg::PointCloud2::SharedPtr msg;
    std::vector<PointWithTime> pts;
    double start_time;
    double end_time;
  };

  struct PlaneCorrespondence {
    bool valid = false;
    gtsam::Point3 p_body;
    gtsam::Point3 q_world;
    gtsam::Vector3 normal;
  };

  class LioOdometry : public ext_rclcpp::ExtensionNode {
  public:
    LioOdometry(const rclcpp::NodeOptions& options) : LioOdometry("", options) {}
    LioOdometry(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("lio_odometry", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "Starting Tightly-Coupled LIO Odometry Node...");

      odom_frame_id_ = param<std::string>("lio.odom_frame_id", "odom");
      base_frame_id_ = param<std::string>("lio.base_frame_id", "base_link");

      voxel_size_           = param<double>("lio.voxel_size", 0.25);
      local_map_voxel_size_ = param<double>("lio.local_map_voxel_size", 0.25);
      min_range_            = param<double>("lio.min_range", 0.5);
      max_range_            = param<double>("lio.max_range", 50.0);
      max_correspondences_  = param<int>("lio.max_correspondences", 400);
      num_threads_          = param<int>("lio.num_threads", 4);
      opt_outer_iterations_ = param<int>("lio.opt_outer_iterations", 4);
      max_plane_dist_       = param<double>("lio.max_plane_dist", 1.0);
      plane_fit_thresh_     = param<double>("lio.plane_fit_thresh", 0.15);
      stamp_is_scan_end_    = param<bool>("lio.stamp_is_scan_end", false);
      enable_deskew_        = param<bool>("lio.enable_deskew", true);

      kf_min_trans_          = param<double>("lio.keyframe.min_trans", 0.5);
      kf_min_rot_            = param<double>("lio.keyframe.min_rot", 0.3);
      local_map_window_size_ = param<int>("lio.local_map.window_size", 20);
      local_map_pub_rate_    = param<double>("lio.local_map.publish_rate", 1.0);

      imu_acc_scale_    = param<double>("lio.imu_acc_scale", 1.0);
      gravity_norm_     = param<double>("lio.gravity", 9.81);
      init_imu_samples_ = param<int>("lio.init_imu_samples", 50);

      double acc_noise      = param<double>("lio.imu.acc_noise", 0.15);
      double gyro_noise     = param<double>("lio.imu.gyro_noise", 0.02);
      double acc_bias_rw    = param<double>("lio.imu.acc_bias_rw", 0.005);
      double gyro_bias_rw   = param<double>("lio.imu.gyro_bias_rw", 0.0005);
      double lidar_pt_sigma = param<double>("lio.lidar_point_sigma", 0.02);

      std::vector<double> ext = param<std::vector<double>>("lio.T_lidar_imu", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0});
      if (ext.size() == 7) {
        T_lidar_imu_ = gtsam::Pose3(
            gtsam::Rot3::Quaternion(ext[6], ext[3], ext[4], ext[5]),
            gtsam::Point3(ext[0], ext[1], ext[2]));
      } else {
        RCLCPP_WARN(this->get_logger(), "Invalid T_lidar_imu size. Using identity.");
        T_lidar_imu_ = gtsam::Pose3();
      }

      auto imu_params                     = gtsam::PreintegratedCombinedMeasurements::Params::MakeSharedU(gravity_norm_);
      imu_params->accelerometerCovariance = gtsam::I_3x3 * (acc_noise * acc_noise);
      imu_params->gyroscopeCovariance     = gtsam::I_3x3 * (gyro_noise * gyro_noise);
      imu_params->integrationCovariance   = gtsam::I_3x3 * 1e-4;
      imu_params->biasAccCovariance       = gtsam::I_3x3 * (acc_bias_rw * acc_bias_rw);
      imu_params->biasOmegaCovariance     = gtsam::I_3x3 * (gyro_bias_rw * gyro_bias_rw);
      imu_params->biasAccOmegaInt         = gtsam::I_6x6 * 1e-5;
      imu_params->setBodyPSensor(T_lidar_imu_);

      prev_bias_         = gtsam::imuBias::ConstantBias();
      imu_preintegrated_ = std::make_shared<gtsam::PreintegratedCombinedMeasurements>(imu_params, prev_bias_);

      prior_pose_noise_ = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5).finished());
      prior_vel_noise_  = gtsam::noiseModel::Isotropic::Sigma(3, 0.05);
      prior_bias_noise_ = gtsam::noiseModel::Isotropic::Sigma(6, 1e-3);

      auto base_pt_noise  = gtsam::noiseModel::Isotropic::Sigma(1, lidar_pt_sigma);
      lidar_robust_noise_ = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Huber::Create(0.1), base_pt_noise);

      tf_broadcaster_    = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      out_cloud_pub_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_matcher/out_points", rclcpp::QoS(10));
      map_pub_           = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_matcher/local_map", rclcpp::QoS(1));
      keyframe_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("scan_matcher/keyframe_odom", rclcpp::QoS(10));

      imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
          "imu", rclcpp::SensorDataQoS(), std::bind(&LioOdometry::imuCallback, this, std::placeholders::_1));
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          "in_points", rclcpp::SensorDataQoS(), std::bind(&LioOdometry::cloudCallback, this, std::placeholders::_1));

      timer_ = this->create_wall_timer(1s * (1.0 / local_map_pub_rate_), [this]() {
        std::lock_guard<std::mutex> lock(map_mtx_);
        if (local_map_ && !local_map_->empty()) {
          sensor_msgs::msg::PointCloud2 map_msg;
          pcl::toROSMsg(*local_map_, map_msg);
          map_msg.header.frame_id = odom_frame_id_;
          map_msg.header.stamp    = this->now();
          map_pub_->publish(map_msg);
        }
      });
    }

  private:
    std::string odom_frame_id_, base_frame_id_;
    double voxel_size_, local_map_voxel_size_;
    double min_range_, max_range_;
    int max_correspondences_, num_threads_, opt_outer_iterations_;
    double max_plane_dist_, plane_fit_thresh_;
    bool stamp_is_scan_end_, enable_deskew_;
    double kf_min_trans_, kf_min_rot_, local_map_pub_rate_;
    size_t local_map_window_size_;
    double imu_acc_scale_, gravity_norm_;
    int init_imu_samples_;

    gtsam::Pose3 T_lidar_imu_;
    gtsam::NavState prev_state_;
    gtsam::imuBias::ConstantBias prev_bias_;
    gtsam::Pose3 last_keyframe_pose_;
    std::shared_ptr<gtsam::PreintegratedCombinedMeasurements> imu_preintegrated_;

    gtsam::SharedNoiseModel prior_pose_noise_, prior_vel_noise_, prior_bias_noise_, lidar_robust_noise_;

    bool initialized_        = false;
    double last_scan_time_   = -1.0;
    int keyframe_id_counter_ = 0;
    int frame_count_         = 0;

    std::mutex data_mtx_;
    std::mutex proc_mtx_;
    std::deque<sensor_msgs::msg::Imu::SharedPtr> imu_buffer_;
    std::deque<BufferedScan> scan_buffer_;
    sensor_msgs::msg::Imu::SharedPtr last_imu_;

    std::mutex map_mtx_;
    std::deque<pcl::PointCloud<pcl::PointXYZ>::Ptr> recent_keyframes_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr local_map_{new pcl::PointCloud<pcl::PointXYZ>()};
    pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kdtree_{new pcl::KdTreeFLANN<pcl::PointXYZ>()};

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr out_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr keyframe_odom_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    static double toSec(const builtin_interfaces::msg::Time& stamp) {
      return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
    }

    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
      {
        std::lock_guard<std::mutex> lock(data_mtx_);
        imu_buffer_.push_back(msg);
        if (imu_buffer_.size() > 2000) {
          imu_buffer_.pop_front();
        }
      }
      processBufferedScans();
    }

    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
      double scan_duration = 0.1;
      auto raw_pts         = parsePointCloud(msg, scan_duration);
      if (raw_pts.empty()) return;

      double msg_time   = toSec(msg->header.stamp);
      double start_time = stamp_is_scan_end_ ? (msg_time - scan_duration) : msg_time;
      double end_time   = stamp_is_scan_end_ ? msg_time : (msg_time + scan_duration);

      {
        std::lock_guard<std::mutex> lock(data_mtx_);
        scan_buffer_.push_back({msg, std::move(raw_pts), start_time, end_time});
        if (scan_buffer_.size() > 5) {
          scan_buffer_.pop_front();
        }
      }
      processBufferedScans();
    }

    std::vector<PointWithTime> parsePointCloud(const sensor_msgs::msg::PointCloud2::SharedPtr& msg, double& scan_duration) {
      int x_off = -1, y_off = -1, z_off = -1, t_off = -1;
      uint8_t t_type = 0;
      std::string t_name;

      for (const auto& f : msg->fields) {
        if (f.name == "x") x_off = f.offset;
        else if (f.name == "y") y_off = f.offset;
        else if (f.name == "z") z_off = f.offset;
        else if (f.name == "time" || f.name == "t" || f.name == "offset_time" || f.name == "timestamp") {
          t_off  = f.offset;
          t_type = f.datatype;
          t_name = f.name;
        }
      }

      const size_t num_pts = msg->width * msg->height;
      std::vector<PointWithTime> pts;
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

      scan_duration = (t_off >= 0 && max_t > min_t && (max_t - min_t) < 0.5) ? (max_t - min_t) : 0.1;
      for (auto& pt : pts) {
        pt.rel_time = (t_off >= 0 && max_t > min_t) ? (pt.rel_time - min_t) : 0.0;
      }
      return pts;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr deskewAndDownsample(
        const std::vector<PointWithTime>& raw_pts,
        double scan_start_time,
        const std::vector<sensor_msgs::msg::Imu::SharedPtr>& scan_imus) {
      pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
      cloud->points.resize(raw_pts.size());

      std::vector<double> imu_times;
      std::vector<Eigen::Quaterniond> imu_rots;
      Eigen::Matrix3d R_li = T_lidar_imu_.rotation().matrix();
      Eigen::Vector3d bg   = prev_bias_.gyroscope();

      if (enable_deskew_ && scan_imus.size() >= 2) {
        Eigen::Quaterniond q_cur = Eigen::Quaterniond::Identity();
        imu_times.push_back(toSec(scan_imus.front()->header.stamp));
        imu_rots.push_back(q_cur);

        for (size_t i = 1; i < scan_imus.size(); ++i) {
          double t0 = toSec(scan_imus[i - 1]->header.stamp);
          double t1 = toSec(scan_imus[i]->header.stamp);
          double dt = t1 - t0;
          if (dt <= 0.0 || dt > 0.1) continue;

          Eigen::Vector3d w0(scan_imus[i - 1]->angular_velocity.x,
                             scan_imus[i - 1]->angular_velocity.y,
                             scan_imus[i - 1]->angular_velocity.z);
          Eigen::Vector3d w1(scan_imus[i]->angular_velocity.x,
                             scan_imus[i]->angular_velocity.y,
                             scan_imus[i]->angular_velocity.z);
          Eigen::Vector3d w_lidar = R_li * (0.5 * (w0 + w1) - bg);
          Eigen::Vector3d dtheta  = w_lidar * dt;
          double angle            = dtheta.norm();
          if (angle > 1e-8) {
            q_cur = q_cur * Eigen::Quaterniond(Eigen::AngleAxisd(angle, dtheta / angle));
            q_cur.normalize();
          }
          imu_times.push_back(t1);
          imu_rots.push_back(q_cur);
        }
      }

      Eigen::Quaterniond q_end_inv = imu_rots.empty() ? Eigen::Quaterniond::Identity() : imu_rots.back().inverse();

#pragma omp parallel for num_threads(num_threads_)
      for (size_t i = 0; i < raw_pts.size(); ++i) {
        Eigen::Vector3d p = raw_pts[i].p.cast<double>();
        if (!imu_rots.empty()) {
          double pt_time = scan_start_time + raw_pts[i].rel_time;
          pt_time        = std::clamp(pt_time, imu_times.front(), imu_times.back());

          auto it     = std::upper_bound(imu_times.begin(), imu_times.end(), pt_time);
          size_t idx1 = std::min<size_t>(std::distance(imu_times.begin(), it), imu_times.size() - 1);
          size_t idx0 = (idx1 > 0) ? idx1 - 1 : 0;

          double alpha            = (idx1 > idx0) ? (pt_time - imu_times[idx0]) / (imu_times[idx1] - imu_times[idx0]) : 0.0;
          Eigen::Quaterniond q_pt = imu_rots[idx0].slerp(alpha, imu_rots[idx1]);
          p                       = (q_end_inv * q_pt) * p;
        }
        cloud->points[i] = pcl::PointXYZ(static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
      }

      cloud->width    = cloud->points.size();
      cloud->height   = 1;
      cloud->is_dense = true;

      pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      vg.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
      vg.setInputCloud(cloud);
      vg.filter(*downsampled);

      return downsampled;
    }

    bool findNearestPlane(const gtsam::Point3& p_world, gtsam::Point3& q_out, gtsam::Vector3& normal_out) const {
      pcl::PointXYZ search_pt(p_world.x(), p_world.y(), p_world.z());
      std::vector<int> idx(5);
      std::vector<float> sq_dist(5);

      if (kdtree_->nearestKSearch(search_pt, 5, idx, sq_dist) < 5) return false;
      if (sq_dist[4] > max_plane_dist_ * max_plane_dist_) return false;

      Eigen::Matrix<double, 5, 3> pts;
      Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
      for (int i = 0; i < 5; ++i) {
        const auto& pt = local_map_->points[idx[i]];
        pts.row(i) << pt.x, pt.y, pt.z;
        centroid += pts.row(i).transpose();
      }
      centroid /= 5.0;

      Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
      for (int i = 0; i < 5; ++i) {
        Eigen::Vector3d d = pts.row(i).transpose() - centroid;
        cov += d * d.transpose();
      }

      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig;
      eig.computeDirect(cov);
      Eigen::Vector3d evals = eig.eigenvalues();
      if (evals(1) < 1e-6 || evals(0) > 0.1 * evals(1)) return false;

      Eigen::Vector3d normal = eig.eigenvectors().col(0).normalized();
      for (int i = 0; i < 5; ++i) {
        if (std::abs(normal.dot(pts.row(i).transpose() - centroid)) > plane_fit_thresh_) return false;
      }

      q_out      = centroid;
      normal_out = normal;
      return true;
    }

    void processBufferedScans() {
      std::unique_lock<std::mutex> proc_lock(proc_mtx_, std::try_to_lock);
      if (!proc_lock.owns_lock()) return;

      while (true) {
        BufferedScan scan;
        std::vector<sensor_msgs::msg::Imu::SharedPtr> imus_for_preint;
        std::vector<sensor_msgs::msg::Imu::SharedPtr> scan_imus;

        {
          std::lock_guard<std::mutex> lock(data_mtx_);
          if (scan_buffer_.empty() || imu_buffer_.empty()) return;

          double latest_imu_t = toSec(imu_buffer_.back()->header.stamp);
          if (latest_imu_t < scan_buffer_.front().end_time) return;

          if (!initialized_) {
            if (static_cast<int>(imu_buffer_.size()) < init_imu_samples_) return;
            scan = std::move(scan_buffer_.front());
            scan_buffer_.pop_front();

            Eigen::Vector3d mean_acc  = Eigen::Vector3d::Zero();
            Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero();
            int count                 = 0;
            for (const auto& imu : imu_buffer_) {
              mean_acc += Eigen::Vector3d(imu->linear_acceleration.x, imu->linear_acceleration.y, imu->linear_acceleration.z) * imu_acc_scale_;
              mean_gyro += Eigen::Vector3d(imu->angular_velocity.x, imu->angular_velocity.y, imu->angular_velocity.z);
              if (++count >= init_imu_samples_) break;
            }
            mean_acc /= count;
            mean_gyro /= count;

            Eigen::Matrix3d R_li      = T_lidar_imu_.rotation().matrix();
            Eigen::Vector3d acc_lidar = R_li * mean_acc;
            double roll               = std::atan2(acc_lidar.y(), acc_lidar.z());
            double pitch              = std::atan2(-acc_lidar.x(), std::sqrt(acc_lidar.y() * acc_lidar.y() + acc_lidar.z() * acc_lidar.z()));
            gtsam::Pose3 init_pose(gtsam::Rot3::Ypr(0.0, pitch, roll), gtsam::Point3(0, 0, 0));

            Eigen::Vector3d g_expected_imu = R_li.transpose() * (init_pose.rotation().matrix().transpose() * Eigen::Vector3d(0, 0, gravity_norm_));
            Eigen::Vector3d init_acc_bias  = mean_acc - g_expected_imu;

            prev_state_         = gtsam::NavState(init_pose, gtsam::Vector3::Zero());
            prev_bias_          = gtsam::imuBias::ConstantBias(init_acc_bias, mean_gyro);
            last_keyframe_pose_ = init_pose;
            imu_preintegrated_->resetIntegrationAndSetBias(prev_bias_);

            while (!imu_buffer_.empty() && toSec(imu_buffer_.front()->header.stamp) <= scan.end_time) {
              last_imu_ = imu_buffer_.front();
              imu_buffer_.pop_front();
            }
            last_scan_time_ = scan.end_time;

            auto init_cloud = deskewAndDownsample(scan.pts, scan.start_time, {});
            pcl::PointCloud<pcl::PointXYZ>::Ptr world_cloud(new pcl::PointCloud<pcl::PointXYZ>());
            pcl::transformPointCloud(*init_cloud, *world_cloud, init_pose.matrix().cast<float>());

            updateLocalMap(world_cloud);
            publishOutputs(scan.msg->header.stamp, init_pose, world_cloud, true, true);

            initialized_ = true;
            frame_count_ = 1;
            RCLCPP_INFO(this->get_logger(),
                        "Tightly-Coupled LIO Initialized! Roll=%.3f, Pitch=%.3f, |acc|=%.3f",
                        roll, pitch, mean_acc.norm());
            continue;
          }

          scan = std::move(scan_buffer_.front());
          scan_buffer_.pop_front();

          if (last_imu_) {
            scan_imus.push_back(last_imu_);
          }

          while (!imu_buffer_.empty()) {
            auto imu = imu_buffer_.front();
            double t = toSec(imu->header.stamp);
            if (t > scan.end_time) {
              scan_imus.push_back(imu);
              break;
            }
            imus_for_preint.push_back(imu);
            if (t >= scan.start_time) {
              scan_imus.push_back(imu);
            }
            last_imu_ = imu;
            imu_buffer_.pop_front();
          }
        }

        double prev_t = last_scan_time_;
        for (const auto& imu : imus_for_preint) {
          double t  = toSec(imu->header.stamp);
          double dt = t - prev_t;
          if (dt > 0.0 && dt < 0.2) {
            gtsam::Vector3 acc(imu->linear_acceleration.x * imu_acc_scale_,
                               imu->linear_acceleration.y * imu_acc_scale_,
                               imu->linear_acceleration.z * imu_acc_scale_);
            gtsam::Vector3 gyro(imu->angular_velocity.x, imu->angular_velocity.y, imu->angular_velocity.z);
            imu_preintegrated_->integrateMeasurement(acc, gyro, dt);
          }
          if (t > prev_t) prev_t = t;
        }
        if (last_imu_ && scan.end_time > prev_t && (scan.end_time - prev_t) < 0.1) {
          double dt = scan.end_time - prev_t;
          gtsam::Vector3 acc(last_imu_->linear_acceleration.x * imu_acc_scale_,
                             last_imu_->linear_acceleration.y * imu_acc_scale_,
                             last_imu_->linear_acceleration.z * imu_acc_scale_);
          gtsam::Vector3 gyro(last_imu_->angular_velocity.x, last_imu_->angular_velocity.y, last_imu_->angular_velocity.z);
          imu_preintegrated_->integrateMeasurement(acc, gyro, dt);
          prev_t = scan.end_time;
        }
        last_scan_time_ = prev_t;

        auto scan_cloud = deskewAndDownsample(scan.pts, scan.start_time, scan_imus);

        std::vector<gtsam::Point3> opt_points;
        size_t step = std::max<size_t>(1, scan_cloud->size() / static_cast<size_t>(max_correspondences_));
        opt_points.reserve(std::min<size_t>(scan_cloud->size(), static_cast<size_t>(max_correspondences_)));
        for (size_t i = 0; i < scan_cloud->size(); i += step) {
          const auto& pt = scan_cloud->points[i];
          opt_points.emplace_back(pt.x, pt.y, pt.z);
        }

        gtsam::NavState cur_state            = imu_preintegrated_->predict(prev_state_, prev_bias_);
        gtsam::imuBias::ConstantBias cur_bias = prev_bias_;
        double imu_dt                        = imu_preintegrated_->deltaTij();
        bool imu_ok                          = (imu_dt > 1e-4);
        int valid_corresp_count              = 0;

        for (int iter = 0; iter < opt_outer_iterations_; ++iter) {
          std::vector<PlaneCorrespondence> corresps(opt_points.size());
          {
            std::lock_guard<std::mutex> lock(map_mtx_);
#pragma omp parallel for num_threads(num_threads_)
            for (size_t i = 0; i < opt_points.size(); ++i) {
              gtsam::Point3 p_w = cur_state.pose().transformFrom(opt_points[i]);
              gtsam::Point3 q_w;
              gtsam::Vector3 n_w;
              if (findNearestPlane(p_w, q_w, n_w)) {
                corresps[i] = {true, opt_points[i], q_w, n_w};
              }
            }
          }

          gtsam::NonlinearFactorGraph graph;
          gtsam::Values initial;

          graph.add(gtsam::PriorFactor<gtsam::Pose3>(X(0), prev_state_.pose(), prior_pose_noise_));
          graph.add(gtsam::PriorFactor<gtsam::Vector3>(V(0), prev_state_.v(), prior_vel_noise_));
          graph.add(gtsam::PriorFactor<gtsam::imuBias::ConstantBias>(B(0), prev_bias_, prior_bias_noise_));

          if (imu_ok) {
            graph.add(gtsam::CombinedImuFactor(X(0), V(0), X(1), V(1), B(0), B(1), *imu_preintegrated_));
          } else {
            auto weak_pose_noise = gtsam::noiseModel::Isotropic::Sigma(6, 1.0);
            graph.add(gtsam::BetweenFactor<gtsam::Pose3>(X(0), X(1), gtsam::Pose3(), weak_pose_noise));
            graph.add(gtsam::BetweenFactor<gtsam::Vector3>(V(0), V(1), gtsam::Vector3::Zero(), prior_vel_noise_));
            graph.add(gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>(B(0), B(1), gtsam::imuBias::ConstantBias(), prior_bias_noise_));
          }

          valid_corresp_count = 0;
          for (const auto& c : corresps) {
            if (c.valid) {
              graph.add(PointToPlaneFactor(X(1), c.p_body, c.q_world, c.normal, lidar_robust_noise_));
              valid_corresp_count++;
            }
          }

          initial.insert(X(0), prev_state_.pose());
          initial.insert(V(0), prev_state_.v());
          initial.insert(B(0), prev_bias_);
          initial.insert(X(1), cur_state.pose());
          initial.insert(V(1), cur_state.v());
          initial.insert(B(1), cur_bias);

          gtsam::LevenbergMarquardtParams lm_params;
          lm_params.maxIterations = 4;
          gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, lm_params);
          gtsam::Values result = optimizer.optimize();

          gtsam::Pose3 next_pose = result.at<gtsam::Pose3>(X(1));
          gtsam::Pose3 delta     = cur_state.pose().between(next_pose);

          cur_state = gtsam::NavState(next_pose, result.at<gtsam::Vector3>(V(1)));
          cur_bias  = result.at<gtsam::imuBias::ConstantBias>(B(1));

          if (delta.translation().norm() < 1e-3 && delta.rotation().axisAngle().second < 1e-3) {
            break;
          }
        }

        prev_state_ = cur_state;
        prev_bias_  = cur_bias;
        imu_preintegrated_->resetIntegrationAndSetBias(prev_bias_);

        frame_count_++;
        if (frame_count_ % 10 == 0) {
          auto ypr = cur_state.pose().rotation().ypr();
          RCLCPP_INFO(this->get_logger(),
                      "Pos=(%.2f, %.2f, %.2f), YPR=(%.2f, %.2f, %.2f), |v|=%.2f, imu_dt=%.3f, corresp=%d",
                      cur_state.pose().x(), cur_state.pose().y(), cur_state.pose().z(),
                      ypr(0), ypr(1), ypr(2), cur_state.v().norm(), imu_dt, valid_corresp_count);
        }

        bool match_success = (valid_corresp_count >= 20);

        pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::transformPointCloud(*scan_cloud, *aligned_cloud, cur_state.pose().matrix().cast<float>());

        gtsam::Pose3 kf_delta = last_keyframe_pose_.between(cur_state.pose());
        bool is_keyframe      = (kf_delta.translation().norm() > kf_min_trans_ ||
                                 kf_delta.rotation().axisAngle().second > kf_min_rot_);

        if (frame_count_ <= 5) {
          updateLocalMap(aligned_cloud);
        } else if (is_keyframe) {
          if (match_success) {
            updateLocalMap(aligned_cloud);
          }
          last_keyframe_pose_ = cur_state.pose();
        }

        publishOutputs(scan.msg->header.stamp, cur_state.pose(), aligned_cloud, is_keyframe, match_success);
      }
    }

    void updateLocalMap(const pcl::PointCloud<pcl::PointXYZ>::Ptr& world_cloud) {
      std::lock_guard<std::mutex> lock(map_mtx_);
      recent_keyframes_.push_back(world_cloud);
      if (recent_keyframes_.size() > local_map_window_size_) {
        recent_keyframes_.pop_front();
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr merged(new pcl::PointCloud<pcl::PointXYZ>());
      for (const auto& kf : recent_keyframes_) {
        *merged += *kf;
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      vg.setLeafSize(local_map_voxel_size_, local_map_voxel_size_, local_map_voxel_size_);
      vg.setInputCloud(merged);
      vg.filter(*filtered);

      local_map_ = filtered;
      kdtree_->setInputCloud(local_map_);
    }

    void publishOutputs(const rclcpp::Time& stamp,
                        const gtsam::Pose3& pose,
                        const pcl::PointCloud<pcl::PointXYZ>::Ptr& world_cloud,
                        bool is_keyframe,
                        bool is_valid) {
      auto q = pose.rotation().toQuaternion();

      geometry_msgs::msg::TransformStamped tf_msg;
      tf_msg.header.stamp            = stamp;
      tf_msg.header.frame_id         = odom_frame_id_;
      tf_msg.child_frame_id          = base_frame_id_;
      tf_msg.transform.translation.x = pose.x();
      tf_msg.transform.translation.y = pose.y();
      tf_msg.transform.translation.z = pose.z();
      tf_msg.transform.rotation.x    = q.x();
      tf_msg.transform.rotation.y    = q.y();
      tf_msg.transform.rotation.z    = q.z();
      tf_msg.transform.rotation.w    = q.w();
      tf_broadcaster_->sendTransform(tf_msg);

      sensor_msgs::msg::PointCloud2 out_msg;
      pcl::toROSMsg(*world_cloud, out_msg);
      out_msg.header.frame_id = odom_frame_id_;
      out_msg.header.stamp    = stamp;
      out_cloud_pub_->publish(out_msg);

      if (is_keyframe) {
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp            = stamp;
        odom_msg.header.frame_id         = odom_frame_id_;
        odom_msg.child_frame_id          = std::to_string(keyframe_id_counter_++);
        odom_msg.pose.pose.position.x    = pose.x();
        odom_msg.pose.pose.position.y    = pose.y();
        odom_msg.pose.pose.position.z    = pose.z();
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();
        odom_msg.pose.covariance[0]      = is_valid ? 0.0 : 9999.0;
        keyframe_odom_pub_->publish(odom_msg);
      }
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::LioOdometry)