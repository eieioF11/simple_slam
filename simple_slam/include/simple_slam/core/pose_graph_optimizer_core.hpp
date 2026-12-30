#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <exception>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

#include <Eigen/Dense>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace simple_slam {

  using gtsam::symbol_shorthand::B;
  using gtsam::symbol_shorthand::V;
  using gtsam::symbol_shorthand::X;

  struct pose_graph_imu_data_t {
    double timestamp     = 0.0;
    Eigen::Vector3d acc  = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
  };

  struct pose_graph_config_t {
    bool use_imu = false;

    double relinearize_threshold = 0.1;
    int relinearize_skip         = 1;
    int isam2_update_num         = 3;

    // Roll/Pitch gravity prior (anchors global map levelness without constraining yaw or XYZ)
    bool enable_gravity_prior      = true;
    double gravity_prior_sigma     = 0.04; // [rad] (~2.3 deg)
    bool enable_dynamic_covariance = true;

    double imu_acc_scale       = 1.0;
    double imu_gyro_scale      = 1.0;
    double gravity_norm        = 9.81;
    double acc_noise           = 0.1;
    double gyro_noise          = 0.1;
    double integration_cov     = 1e-4;
    int init_imu_samples       = 50;
    double imu_gap_thresh      = 0.5;
    double imu_gap_fallback_dt = 0.01;
    gtsam::Pose3 body_P_sensor = gtsam::Pose3();

    double prior_vel_sigma  = 1e-2;
    double prior_bias_sigma = 1e-3;
    double bias_rw_sigma    = 1e-4;
    double zero_vel_sigma   = 0.1;
  };

  struct pose_graph_result_t {
    bool updated              = false;
    bool ignored_missing_node = false;
    bool gravity_aligned      = false;
    double init_roll          = 0.0;
    double init_pitch         = 0.0;
    int imu_gap_warnings      = 0;
    double last_imu_gap       = 0.0;
    gtsam::Pose3 map_to_odom  = gtsam::Pose3();
    std::map<int, gtsam::Pose3> optimized_poses;
  };

  class PoseGraphCore {
  public:
    /**
     * @brief Construct the iSAM2 pose graph optimizer core with the given configuration
     * @param config Pose graph optimization, noise model, and optional IMU configuration parameters
     */
    explicit PoseGraphCore(const pose_graph_config_t& config) : cfg_(config) {
      gtsam::ISAM2Params parameters;
      parameters.relinearizeThreshold = cfg_.relinearize_threshold;
      parameters.relinearizeSkip      = cfg_.relinearize_skip;
      isam2_                          = std::make_unique<gtsam::ISAM2>(parameters);

      prior_noise_        = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4).finished());
      odom_noise_         = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 2e-2, 2e-2, 2e-2, 5e-2, 5e-2, 1e-1).finished());
      auto base_loop      = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 2e-2, 2e-2, 2e-2, 2e-2, 2e-2, 2e-2).finished());
      loop_noise_         = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::DCS::Create(1.0), base_loop);
      invalid_odom_noise_ = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 10.0, 10.0, 10.0, 10.0, 10.0, 10.0).finished());

      auto base_grav = gtsam::noiseModel::Isotropic::Sigma(2, std::max(1e-3, cfg_.gravity_prior_sigma));
      gravity_noise_ = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(0.15), base_grav);

      if (cfg_.use_imu) {
        prior_vel_noise_  = gtsam::noiseModel::Isotropic::Sigma(3, cfg_.prior_vel_sigma);
        prior_bias_noise_ = gtsam::noiseModel::Isotropic::Sigma(6, cfg_.prior_bias_sigma);
        bias_rw_noise_    = gtsam::noiseModel::Isotropic::Sigma(6, cfg_.bias_rw_sigma);
        zero_vel_noise_   = gtsam::noiseModel::Isotropic::Sigma(3, cfg_.zero_vel_sigma);

        auto preint_params                     = gtsam::PreintegrationParams::MakeSharedU(cfg_.gravity_norm);
        preint_params->accelerometerCovariance = gtsam::Matrix33::Identity() * std::pow(cfg_.acc_noise, 2);
        preint_params->gyroscopeCovariance     = gtsam::Matrix33::Identity() * std::pow(cfg_.gyro_noise, 2);
        preint_params->integrationCovariance   = gtsam::Matrix33::Identity() * std::pow(cfg_.integration_cov, 2);
        preint_params->setBodyPSensor(cfg_.body_P_sensor);

        prev_bias_         = gtsam::imuBias::ConstantBias();
        imu_preintegrated_ = std::make_shared<gtsam::PreintegratedImuMeasurements>(preint_params, prev_bias_);
      }
    }

    /**
     * @brief Check whether IMU factor integration is enabled in the pose graph
     * @return True if IMU integration is enabled, false otherwise
     */
    bool useImu() const { return cfg_.use_imu; }

    /**
     * @brief Buffer an incoming IMU measurement after applying configured scale factors
     * @param imu Raw IMU measurement containing timestamp, acceleration, and angular velocity
     */
    void pushImu(const pose_graph_imu_data_t& imu) {
      if (!cfg_.use_imu) return;
      std::lock_guard<std::mutex> lock(mtx_);
      pose_graph_imu_data_t scaled = imu;
      scaled.acc *= cfg_.imu_acc_scale;
      scaled.gyro *= cfg_.imu_gyro_scale;
      imu_buffer_.push_back(scaled);
      if (imu_buffer_.size() > 2000) {
        imu_buffer_.pop_front();
      }
    }

    /**
     * @brief Add a new keyframe odometry factor (and optional IMU/attitude factors) and optimize the graph
     * @param kf_id Unique identifier of the keyframe node
     * @param timestamp Timestamp of the keyframe in seconds
     * @param raw_pose Raw odometry pose of the keyframe
     * @param is_odom_valid True if the incoming odometry estimate is valid, false to use a loose fallback noise model
     * @param is_degenerate True if the scan match for this keyframe was geometrically degenerate
     * @return Pose graph optimization result containing updated map-to-odom transform and optimized poses
     */
    pose_graph_result_t addOdometry(int kf_id, double timestamp, const gtsam::Pose3& raw_pose, bool is_odom_valid, bool is_degenerate = false) {
      std::lock_guard<std::mutex> lock(mtx_);
      pose_graph_result_t result;

      if (!raw_pose.matrix().allFinite() || current_estimate_.exists(X(kf_id))) {
        return result;
      }

      gtsam::Pose3 current_pose = raw_pose;

      if (last_kf_id_ == -1) {
        if (cfg_.use_imu) {
          Eigen::Vector3d mean_acc = Eigen::Vector3d::Zero();
          int imu_count            = 0;
          for (const auto& imu : imu_buffer_) {
            mean_acc += imu.acc;
            if (++imu_count >= cfg_.init_imu_samples) break;
          }

          if (imu_count > 0) {
            mean_acc /= imu_count;
            Eigen::Vector3d acc_body = cfg_.body_P_sensor.rotation() * mean_acc;

            double roll  = std::atan2(acc_body.y(), acc_body.z());
            double pitch = std::atan2(-acc_body.x(), std::sqrt(acc_body.y() * acc_body.y() + acc_body.z() * acc_body.z()));
            double yaw   = current_pose.rotation().yaw();

            current_pose           = gtsam::Pose3(gtsam::Rot3::Ypr(yaw, pitch, roll), current_pose.translation());
            result.gravity_aligned = true;
            result.init_roll       = roll;
            result.init_pitch      = pitch;
          }

          while (!imu_buffer_.empty()) {
            if (imu_buffer_.front().timestamp <= timestamp) {
              last_imu_time_ = imu_buffer_.front().timestamp;
              imu_buffer_.pop_front();
            } else {
              break;
            }
          }
          if (last_imu_time_ < 0.0) {
            last_imu_time_ = timestamp;
          }
        }

        graph_.add(gtsam::PriorFactor<gtsam::Pose3>(X(kf_id), current_pose, prior_noise_));
        initial_estimate_.insert(X(kf_id), current_pose);

        if (cfg_.use_imu) {
          graph_.add(gtsam::PriorFactor<gtsam::Vector3>(V(kf_id), prev_velocity_, prior_vel_noise_));
          graph_.add(gtsam::PriorFactor<gtsam::imuBias::ConstantBias>(B(kf_id), prev_bias_, prior_bias_noise_));
          initial_estimate_.insert(V(kf_id), prev_velocity_);
          initial_estimate_.insert(B(kf_id), prev_bias_);
          imu_preintegrated_->resetIntegrationAndSetBias(prev_bias_);
        }
      } else {
        bool imu_valid = false;

        if (cfg_.use_imu) {
          while (!imu_buffer_.empty()) {
            const auto& imu = imu_buffer_.front();
            if (imu.timestamp > timestamp) {
              break;
            }

            double dt = imu.timestamp - last_imu_time_;
            if (dt > cfg_.imu_gap_thresh) {
              result.imu_gap_warnings++;
              result.last_imu_gap = dt;
              dt                  = cfg_.imu_gap_fallback_dt;
            }

            if (dt > 0.0) {
              imu_preintegrated_->integrateMeasurement(imu.acc, imu.gyro, dt);
              last_imu_time_ = imu.timestamp;
            }
            imu_buffer_.pop_front();
          }

          if (imu_preintegrated_->deltaTij() > 1e-4) {
            imu_valid = true;
          } else {
            last_imu_time_ = timestamp;
          }
        }

        gtsam::Pose3 relative_pose = last_pose_.between(current_pose);
        auto current_odom_noise    = makeOdomNoise(relative_pose, is_odom_valid, is_degenerate);
        graph_.add(gtsam::BetweenFactor<gtsam::Pose3>(X(last_kf_id_), X(kf_id), relative_pose, current_odom_noise));

        // Soft roll/pitch attitude prior derived from gravity-aligned LIO pose (keeps map level across loops)
        if (cfg_.enable_gravity_prior && cfg_.gravity_prior_sigma > 0.0 && !cfg_.use_imu && is_odom_valid && !is_degenerate) {
          gtsam::Point3 b_up = current_pose.rotation().unrotate(gtsam::Point3(0.0, 0.0, 1.0));
          graph_.add(gtsam::Pose3AttitudeFactor(X(kf_id), gtsam::Unit3(0.0, 0.0, 1.0), gravity_noise_, gtsam::Unit3(b_up)));
        }

        gtsam::Pose3 optimized_prev_pose = current_estimate_.exists(X(last_kf_id_)) ? current_estimate_.at<gtsam::Pose3>(X(last_kf_id_)) : last_pose_;

        if (imu_valid) {
          graph_.add(gtsam::ImuFactor(X(last_kf_id_), V(last_kf_id_), X(kf_id), V(kf_id), B(last_kf_id_), *imu_preintegrated_));
          graph_.add(gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>(B(last_kf_id_), B(kf_id), gtsam::imuBias::ConstantBias(), bias_rw_noise_));

          gtsam::NavState prev_state(optimized_prev_pose, prev_velocity_);
          gtsam::NavState prop_state = imu_preintegrated_->predict(prev_state, prev_bias_);

          initial_estimate_.insert(X(kf_id), prop_state.pose());
          initial_estimate_.insert(V(kf_id), prop_state.velocity());
          initial_estimate_.insert(B(kf_id), prev_bias_);
        } else {
          initial_estimate_.insert(X(kf_id), optimized_prev_pose * relative_pose);

          if (cfg_.use_imu) {
            initial_estimate_.insert(V(kf_id), prev_velocity_);
            initial_estimate_.insert(B(kf_id), prev_bias_);

            graph_.add(gtsam::BetweenFactor<gtsam::Vector3>(V(last_kf_id_), V(kf_id), gtsam::Vector3::Zero(), zero_vel_noise_));
            graph_.add(gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>(B(last_kf_id_), B(kf_id), gtsam::imuBias::ConstantBias(), bias_rw_noise_));
          }
        }
      }

      // Normal sequential odometry append only needs 1 extra iSAM2 update (saves CPU)
      if (!updateIsam2Locked(1)) {
        return result;
      }

      last_kf_id_ = kf_id;
      last_pose_  = current_pose;

      if (cfg_.use_imu && current_estimate_.exists(V(kf_id)) && current_estimate_.exists(B(kf_id))) {
        prev_velocity_ = current_estimate_.at<gtsam::Vector3>(V(kf_id));
        prev_bias_     = current_estimate_.at<gtsam::imuBias::ConstantBias>(B(kf_id));
        imu_preintegrated_->resetIntegrationAndSetBias(prev_bias_);
      }

      if (current_estimate_.exists(X(kf_id))) {
        map_to_odom_transform_ = current_estimate_.at<gtsam::Pose3>(X(kf_id)) * current_pose.inverse();
      }

      result.updated         = true;
      result.map_to_odom     = map_to_odom_transform_;
      result.optimized_poses = collectOptimizedPosesLocked();
      return result;
    }

    /**
     * @brief Add a robust loop closure constraint between two existing keyframes and re-optimize the graph
     * @param target_id Keyframe ID of the historical target node
     * @param current_id Keyframe ID of the current node
     * @param relative_pose Estimated relative transformation from target_id to current_id
     * @param inlier_rmse Optional registration inlier RMSE in meters used for dynamic noise scaling
     * @param inlier_ratio Optional registration inlier ratio in [0, 1] used for dynamic noise scaling
     * @return Pose graph optimization result containing updated map-to-odom transform and optimized poses
     */
    pose_graph_result_t addLoopClosure(int target_id, int current_id, const gtsam::Pose3& relative_pose, double inlier_rmse = -1.0,
                                       double inlier_ratio = -1.0) {
      std::lock_guard<std::mutex> lock(mtx_);
      pose_graph_result_t result;

      if (target_id >= current_id || !relative_pose.matrix().allFinite()) {
        return result;
      }

      if (!current_estimate_.exists(X(current_id)) || !current_estimate_.exists(X(target_id))) {
        result.ignored_missing_node = true;
        return result;
      }

      auto current_loop_noise = makeLoopNoise(inlier_rmse, inlier_ratio);
      graph_.add(gtsam::BetweenFactor<gtsam::Pose3>(X(target_id), X(current_id), relative_pose, current_loop_noise));

      const int loop_updates = std::clamp(cfg_.isam2_update_num, 1, 10);
      if (!updateIsam2Locked(loop_updates)) {
        return result;
      }

      if (last_kf_id_ != -1 && current_estimate_.exists(X(last_kf_id_))) {
        map_to_odom_transform_ = current_estimate_.at<gtsam::Pose3>(X(last_kf_id_)) * last_pose_.inverse();
      }

      result.updated         = true;
      result.map_to_odom     = map_to_odom_transform_;
      result.optimized_poses = collectOptimizedPosesLocked();
      return result;
    }

    /**
     * @brief Retrieve the latest map-to-odom correction transform in a thread-safe manner
     * @return Current map-to-odom Pose3 transform
     */
    gtsam::Pose3 getMapToOdom() const {
      std::lock_guard<std::mutex> lock(mtx_);
      return map_to_odom_transform_;
    }

  private:
    pose_graph_config_t cfg_;
    std::unique_ptr<gtsam::ISAM2> isam2_;
    gtsam::NonlinearFactorGraph graph_;
    gtsam::Values initial_estimate_;
    gtsam::Values current_estimate_;

    mutable std::mutex mtx_;
    int last_kf_id_ = -1;

    gtsam::Pose3 last_pose_;
    gtsam::Pose3 map_to_odom_transform_;
    gtsam::Vector3 prev_velocity_ = gtsam::Vector3::Zero();
    gtsam::imuBias::ConstantBias prev_bias_;
    std::shared_ptr<gtsam::PreintegratedImuMeasurements> imu_preintegrated_;
    double last_imu_time_ = -1.0;
    std::deque<pose_graph_imu_data_t> imu_buffer_;

    gtsam::noiseModel::Diagonal::shared_ptr prior_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr odom_noise_;
    gtsam::noiseModel::Base::shared_ptr loop_noise_;
    gtsam::noiseModel::Base::shared_ptr gravity_noise_;
    gtsam::noiseModel::Diagonal::shared_ptr invalid_odom_noise_;
    gtsam::noiseModel::Isotropic::shared_ptr prior_vel_noise_;
    gtsam::noiseModel::Isotropic::shared_ptr prior_bias_noise_;
    gtsam::noiseModel::Isotropic::shared_ptr bias_rw_noise_;
    gtsam::noiseModel::Isotropic::shared_ptr zero_vel_noise_;

    /**
     * @brief Construct the odometry factor noise model based on validity, motion magnitude, and degeneracy
     * @param relative_pose Relative motion between consecutive keyframes
     * @param is_odom_valid Whether the odometry estimate is valid
     * @param is_degenerate Whether the odometry scan match was degenerate
     * @return Shared noise model for the odometry BetweenFactor
     */
    gtsam::SharedNoiseModel makeOdomNoise(const gtsam::Pose3& relative_pose, bool is_odom_valid, bool is_degenerate) const {
      if (!is_odom_valid) {
        return invalid_odom_noise_;
      }
      if (!cfg_.enable_dynamic_covariance) {
        return odom_noise_;
      }
      const double dist      = relative_pose.translation().norm();
      const double rot       = relative_pose.rotation().axisAngle().second;
      const double deg_scale = is_degenerate ? 3.0 : 1.0;

      const double rot_s = std::clamp(0.008 + 0.02 * rot + 0.003 * dist, 0.008, 0.08) * deg_scale;
      const double xy_s  = std::clamp(0.015 + 0.03 * dist + 0.02 * rot, 0.015, 0.25) * deg_scale;
      const double z_s   = std::clamp(0.015 + 0.03 * dist + 0.02 * rot, 0.015, 0.25) * deg_scale;
      return gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << rot_s, rot_s, rot_s, xy_s, xy_s, z_s).finished());
    }

    /**
     * @brief Construct a robust loop closure noise model dynamically scaled by registration quality
     * @param inlier_rmse Registration inlier RMSE in meters (<= 0 disables dynamic scaling)
     * @param inlier_ratio Fraction of aligned points classified as inliers
     * @return Shared robust noise model for the loop closure BetweenFactor
     */
    gtsam::SharedNoiseModel makeLoopNoise(double inlier_rmse, double inlier_ratio) const {
      if (!cfg_.enable_dynamic_covariance || inlier_rmse <= 0.0) {
        return loop_noise_;
      }
      const double rmse_scale  = std::clamp(inlier_rmse / 0.15, 0.6, 4.0);
      const double ratio_scale = (inlier_ratio > 0.05) ? std::clamp(0.6 / inlier_ratio, 0.8, 2.5) : 1.0;
      const double scale       = std::clamp(rmse_scale * std::sqrt(ratio_scale), 0.6, 5.0);
      const double sig         = 0.02 * scale;
      auto base                = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << sig, sig, sig, sig, sig, sig).finished());
      return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::DCS::Create(1.0), base);
    }

    /**
     * @brief Commit pending factors and values to iSAM2 and update the current estimate (caller must hold mtx_)
     * @param extra_updates Number of additional iSAM2 refinement iterations to run after insertion
     * @return True if iSAM2 update succeeded, false if an exception occurred
     */
    bool updateIsam2Locked(int extra_updates) {
      try {
        isam2_->update(graph_, initial_estimate_);
        for (int i = 0; i < extra_updates; ++i) {
          isam2_->update();
        }
        graph_.resize(0);
        initial_estimate_.clear();
        current_estimate_ = isam2_->calculateEstimate();
        return true;
      } catch (const std::exception&) {
        graph_.resize(0);
        initial_estimate_.clear();
        return false;
      }
    }

    /**
     * @brief Extract all optimized keyframe Pose3 estimates ordered by keyframe ID (caller must hold mtx_)
     * @return Map from keyframe ID to optimized Pose3
     */
    std::map<int, gtsam::Pose3> collectOptimizedPosesLocked() const {
      std::map<int, gtsam::Pose3> sorted_poses;
      for (const auto& key_value : current_estimate_) {
        gtsam::Symbol sym(key_value.key);
        if (sym.chr() == 'x') {
          sorted_poses[static_cast<int>(sym.index())] = current_estimate_.at<gtsam::Pose3>(sym);
        }
      }
      return sorted_poses;
    }
  };

} // namespace simple_slam
