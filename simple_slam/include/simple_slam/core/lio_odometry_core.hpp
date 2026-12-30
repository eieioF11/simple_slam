#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <omp.h>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <small_gicp/ann/gaussian_voxelmap.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/util/downsampling_omp.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>

namespace simple_slam {

  using gtsam::symbol_shorthand::B;
  using gtsam::symbol_shorthand::V;
  using gtsam::symbol_shorthand::X;

  enum class FactorType { POINT_TO_PLANE, VGICP };

  struct imu_data_t {
    double timestamp              = 0.0;
    Eigen::Vector3d acc           = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro          = Eigen::Vector3d::Zero();
    bool has_orientation          = false;
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity(); // world <- imu (optional fused attitude)
  };

  struct point_with_time_t {
    Eigen::Vector3f p;
    double rel_time = 0.0;
  };

  struct lio_config_t {
    FactorType factor_type = FactorType::POINT_TO_PLANE;

    double voxel_size           = 0.25;
    double local_map_voxel_size = 0.25;
    double vgicp_voxel_size     = 0.5;
    int vgicp_num_neighbors     = 10;
    int vgicp_lru_horizon       = 100;
    int vgicp_lru_clear_cycle   = 10;
    int vgicp_search_offsets    = 7;
    int vgicp_min_voxel_points  = 3; // Prefer target voxels with >= N points (filters noise/dynamic ghosts)

    int max_correspondences  = 400;
    int min_correspondences  = 20;
    int num_threads          = 4;
    int opt_outer_iterations = 4;
    double max_plane_dist    = 1.0;
    double plane_fit_thresh  = 0.15;
    bool enable_deskew       = true;
    bool use_aggregated_factor = true; // Aggregate LiDAR residuals into 1x 6x6 Pose3 factor (2-4x faster on RPi5)

    double kf_min_trans          = 0.5;
    double kf_min_rot            = 0.3;
    double map_update_min_trans  = 0.3;
    double map_update_min_rot    = 0.15;
    size_t local_map_window_size = 20;

    double imu_acc_scale            = 1.0;
    double imu_gyro_scale           = 1.0;
    double imu_time_offset          = 0.0;  // [s] added to IMU timestamp (Ethernet LiDAR vs USB-Serial IMU delay)
    bool auto_gravity_scale         = true; // Auto-calibrate fine gravity norm mismatch during stationary init
    bool use_imu_orientation_attitude = false; // Optional: use IMU fused Roll/Pitch quaternion for attitude constraint
    double gravity_norm             = 9.81;
    int init_imu_samples            = 50;

    double acc_noise         = 0.15;
    double gyro_noise        = 0.02;
    double acc_bias_rw       = 0.005;
    double gyro_bias_rw      = 0.0005;
    double lidar_pt_sigma    = 0.02;
    double vgicp_sigma       = 0.5;
    double range_sigma_slope = 0.02; // [1/m] sigma(r) = sigma_0 * (1 + slope * r) to down-weight sparse far VLP-16 rings

    // Stability / robustness guards
    double max_acc_bias            = 3.0;
    double max_gyro_bias           = 0.5;
    double max_pose_jump_trans     = 1.5;
    double max_pose_jump_rot       = 0.8;
    double max_velocity            = 30.0;
    bool enable_zupt               = true;
    bool enable_degeneracy_handling = true;
    double degeneracy_thresh_trans = 200.0; // [1/m^2] (~0.07m single-frame std dev)
    double degeneracy_thresh_rot   = 400.0; // [1/rad^2] (~0.05rad single-frame std dev)

    // Continuous soft gravity attitude constraint & sparse-LiDAR near/far sampling
    bool enable_gravity_attitude    = true;
    double gravity_attitude_sigma   = 0.08; // [rad] (~4.6 deg)
    double gravity_align_acc_thresh = 0.60; // [m/s^2] max | |a| - g | to trust gravity direction
    double near_range_thresh        = 12.0; // [m] near-field boundary for stratified sampling
    double near_sample_ratio        = 0.60; // fraction of correspondences reserved for near-field
    double init_max_acc_std         = 0.35; // [m/s^2] wait for robot to settle before initializing
    double init_max_gyro_norm       = 0.10; // [rad/s]
    int init_max_wait_scans         = 25;   // max scans (~2.5s) to wait for stationary init

    gtsam::Pose3 T_lidar_imu = gtsam::Pose3();
  };

  struct lio_output_t {
    double stamp = 0.0;
    gtsam::Pose3 pose;
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    pcl::PointCloud<pcl::PointXYZ>::Ptr world_cloud;
    bool is_keyframe   = false;
    bool is_valid      = false;
    bool is_init       = false;
    bool is_degenerate = false;
    bool is_stationary = false;
    bool used_fallback = false;
    double imu_dt      = 0.0;
    int corresp_count  = 0;
    double init_roll   = 0.0;
    double init_pitch  = 0.0;
    double init_acc    = 0.0;
    double calibrated_acc_scale = 1.0;
    std::string warning_msg;
  };

  /**
   * @brief Single 6-DoF quadratic Pose3 factor representing pre-aggregated LiDAR normal equations
   *        (H in R^{6x6}, g in R^6) linearized at T0:
   *          E(delta) = 0.5 * || A * Logmap(T0^-1 * T) + b ||^2  with A^T A = H, A^T b = g.
   *        Replaces hundreds of individual point factors per outer iteration for 2-4x faster LM on SBCs (e.g. RPi5).
   */
  class QuadraticPose3Factor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
  public:
    /**
     * @brief Construct a quadratic Pose3 factor from pre-aggregated LiDAR normal equations
     * @param pose_key GTSAM key for the Pose3 variable
     * @param T0 Linearization point pose
     * @param H Aggregated 6x6 Hessian (information) matrix
     * @param g Aggregated 6x1 gradient vector
     */
    QuadraticPose3Factor(gtsam::Key pose_key, const gtsam::Pose3& T0, const Eigen::Matrix<double, 6, 6>& H,
                         const Eigen::Matrix<double, 6, 1>& g)
        : NoiseModelFactor1<gtsam::Pose3>(gtsam::noiseModel::Unit::Create(6), pose_key), T0_(T0) {
      Eigen::Matrix<double, 6, 6> H_sym = 0.5 * (H + H.transpose());
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eig(H_sym);
      const auto& evals = eig.eigenvalues();
      const auto& evecs = eig.eigenvectors();
      A_.setZero();
      b_.setZero();
      const double eps = 1e-9;
      for (int k = 0; k < 6; ++k) {
        if (evals(k) > eps) {
          const double s = std::sqrt(evals(k));
          A_.row(k)      = s * evecs.col(k).transpose();
          b_(k)          = evecs.col(k).dot(g) / s;
        }
      }
    }

    /**
     * @brief Evaluate the whitened quadratic error and optional Jacobian at the given pose
     * @param pose Current Pose3 estimate to evaluate
     * @param H Optional output pointer for the 6x6 Jacobian with respect to pose
     * @return 6D whitened error vector
     */
    gtsam::Vector evaluateError(const gtsam::Pose3& pose, gtsam::Matrix* H = nullptr) const override {
      gtsam::Pose3 T_rel = T0_.between(pose);
      gtsam::Matrix66 H_log;
      gtsam::Vector6 delta = gtsam::Pose3::Logmap(T_rel, H ? gtsam::OptionalJacobian<6, 6>(H_log) : gtsam::OptionalJacobian<6, 6>());
      if (H) {
        *H = A_ * H_log;
      }
      return A_ * delta + b_;
    }

  private:
    gtsam::Pose3 T0_;
    Eigen::Matrix<double, 6, 6> A_;
    Eigen::Matrix<double, 6, 1> b_;
  };

  class PointToPlaneFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
  public:
    /**
     * @brief Construct a point-to-plane residual factor
     * @param pose_key GTSAM key for the Pose3 variable
     * @param source_point Source point in the body/LiDAR frame
     * @param target_point Target point on the reference plane in the world frame
     * @param normal Unit normal vector of the target plane in the world frame
     * @param noise_model Noise model weighting the scalar plane distance residual
     */
    PointToPlaneFactor(gtsam::Key pose_key, const gtsam::Point3& source_point, const gtsam::Point3& target_point, const gtsam::Vector3& normal,
                       const gtsam::SharedNoiseModel& noise_model)
        : NoiseModelFactor1<gtsam::Pose3>(noise_model, pose_key), p_(source_point), q_(target_point), n_(normal.normalized()) {}

    /**
     * @brief Evaluate the signed point-to-plane distance residual and optional Jacobian
     * @param pose Current Pose3 estimate to evaluate
     * @param H Optional output pointer for the 1x6 Jacobian with respect to pose
     * @return 1D vector containing the signed point-to-plane distance error
     */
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

  class VGICPFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
  public:
    /**
     * @brief Construct a VGICP factor using a precomputed inverse Cholesky whitening matrix
     * @param pose_key GTSAM key for the Pose3 variable
     * @param source_point Source point in the body/LiDAR frame
     * @param target_mean Target Gaussian voxel mean in the world frame
     * @param L_inv Precomputed inverse lower-triangular Cholesky factor of the combined covariance
     * @param noise_model Noise model weighting the 3D whitened residual
     */
    VGICPFactor(gtsam::Key pose_key, const gtsam::Point3& source_point, const gtsam::Point3& target_mean, const Eigen::Matrix3d& L_inv,
                const gtsam::SharedNoiseModel& noise_model)
        : NoiseModelFactor1<gtsam::Pose3>(noise_model, pose_key), p_(source_point), q_(target_mean), L_inv_(L_inv), use_precomputed_(true) {}

    /**
     * @brief Construct a VGICP factor computing distribution-to-distribution covariance on the fly
     * @param pose_key GTSAM key for the Pose3 variable
     * @param source_point Source point in the body/LiDAR frame
     * @param source_cov 3x3 covariance matrix of the source point in the body frame
     * @param target_mean Target Gaussian voxel mean in the world frame
     * @param target_cov 3x3 covariance matrix of the target voxel in the world frame
     * @param noise_model Noise model weighting the 3D whitened residual
     */
    VGICPFactor(gtsam::Key pose_key, const gtsam::Point3& source_point, const Eigen::Matrix3d& source_cov, const gtsam::Point3& target_mean,
                const Eigen::Matrix3d& target_cov, const gtsam::SharedNoiseModel& noise_model)
        : NoiseModelFactor1<gtsam::Pose3>(noise_model, pose_key), p_(source_point), cov_p_(source_cov), q_(target_mean), cov_q_(target_cov),
          use_precomputed_(false) {}

    /**
     * @brief Evaluate the whitened 3D VGICP distribution-to-distribution residual and optional Jacobian
     * @param pose Current Pose3 estimate to evaluate
     * @param H Optional output pointer for the 3x6 Jacobian with respect to pose
     * @return 3D whitened residual vector
     */
    gtsam::Vector evaluateError(const gtsam::Pose3& pose, gtsam::Matrix* H = nullptr) const override {
      gtsam::Matrix36 H_pose;
      gtsam::Point3 p_world = pose.transformFrom(p_, H ? &H_pose : nullptr);
      Eigen::Vector3d err   = p_world - q_;

      if (use_precomputed_) {
        if (H) {
          *H = L_inv_ * H_pose;
        }
        return L_inv_ * err;
      }

      Eigen::Matrix3d R   = pose.rotation().matrix();
      Eigen::Matrix3d RCR = cov_q_ + R * cov_p_ * R.transpose() + Eigen::Matrix3d::Identity() * 1e-4;
      Eigen::LLT<Eigen::Matrix3d> llt(RCR);

      if (llt.info() != Eigen::Success) {
        if (H) *H = Eigen::Matrix<double, 3, 6>::Zero();
        return Eigen::Vector3d::Zero();
      }

      Eigen::Matrix3d L_inv = llt.matrixL().solve(Eigen::Matrix3d::Identity());
      if (H) {
        *H = L_inv * H_pose;
      }
      return L_inv * err;
    }

  private:
    gtsam::Point3 p_;
    Eigen::Matrix3d cov_p_ = Eigen::Matrix3d::Zero();
    gtsam::Point3 q_;
    Eigen::Matrix3d cov_q_ = Eigen::Matrix3d::Zero();
    Eigen::Matrix3d L_inv_ = Eigen::Matrix3d::Identity();
    bool use_precomputed_  = false;
  };

  class LioCore {
  public:
    /**
     * @brief Construct the LiDAR-Inertial Odometry core with the given configuration
     * @param config LIO configuration parameters for IMU preintegration, scan matching, and mapping
     */
    explicit LioCore(const lio_config_t& config) : cfg_(config) {
      auto imu_params                     = gtsam::PreintegratedCombinedMeasurements::Params::MakeSharedU(cfg_.gravity_norm);
      imu_params->accelerometerCovariance = gtsam::I_3x3 * (cfg_.acc_noise * cfg_.acc_noise);
      imu_params->gyroscopeCovariance     = gtsam::I_3x3 * (cfg_.gyro_noise * cfg_.gyro_noise);
      imu_params->integrationCovariance   = gtsam::I_3x3 * 1e-4;
      imu_params->biasAccCovariance       = gtsam::I_3x3 * (cfg_.acc_bias_rw * cfg_.acc_bias_rw);
      imu_params->biasOmegaCovariance     = gtsam::I_3x3 * (cfg_.gyro_bias_rw * cfg_.gyro_bias_rw);
      imu_params->biasAccOmegaInt         = gtsam::I_6x6 * 1e-5;
      imu_params->setBodyPSensor(cfg_.T_lidar_imu);

      prev_bias_         = gtsam::imuBias::ConstantBias();
      imu_preintegrated_ = std::make_shared<gtsam::PreintegratedCombinedMeasurements>(imu_params, prev_bias_);

      prior_pose_noise_  = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5).finished());
      prior_vel_noise_   = gtsam::noiseModel::Isotropic::Sigma(3, 0.25);
      prior_bias_noise_  = gtsam::noiseModel::Isotropic::Sigma(6, 1e-3);
      zupt_vel_noise_    = gtsam::noiseModel::Isotropic::Sigma(3, 0.02);
      bias_anchor_noise_ = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 1.5, 1.5, 1.5, 0.2, 0.2, 0.2).finished());

      auto base_pt_noise = gtsam::noiseModel::Isotropic::Sigma(1, cfg_.lidar_pt_sigma);
      p2p_robust_noise_  = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(0.5), base_pt_noise);

      auto base_vgicp_noise = gtsam::noiseModel::Isotropic::Sigma(3, cfg_.vgicp_sigma);
      vgicp_robust_noise_   = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.5), base_vgicp_noise);

      auto base_grav_att   = gtsam::noiseModel::Isotropic::Sigma(2, std::max(1e-2, cfg_.gravity_attitude_sigma));
      gravity_att_noise_   = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(0.15), base_grav_att);

      if (cfg_.factor_type == FactorType::VGICP) {
        voxelmap_                  = std::make_shared<small_gicp::GaussianVoxelMap>(cfg_.vgicp_voxel_size);
        voxelmap_->lru_horizon     = cfg_.vgicp_lru_horizon;
        voxelmap_->lru_clear_cycle = cfg_.vgicp_lru_clear_cycle;
        voxelmap_->set_search_offsets(cfg_.vgicp_search_offsets);
      }
      eff_acc_scale_ = cfg_.imu_acc_scale;
    }

    /**
     * @brief Buffer an incoming IMU measurement after applying time offset and scale factors
     * @param imu Raw IMU measurement containing timestamp, linear acceleration, angular velocity, and optional orientation
     */
    void pushImu(const imu_data_t& imu) {
      std::lock_guard<std::mutex> lock(data_mtx_);
      imu_data_t scaled = imu;
      scaled.timestamp += cfg_.imu_time_offset;
      scaled.acc *= eff_acc_scale_;
      scaled.gyro *= cfg_.imu_gyro_scale;
      imu_buffer_.push_back(scaled);
      if (imu_buffer_.size() > 2000) {
        imu_buffer_.pop_front();
      }
    }

    /**
     * @brief Buffer an incoming LiDAR scan with per-point relative timestamps
     * @param stamp Nominal scan timestamp in seconds
     * @param start_time Timestamp of the earliest point in the scan in seconds
     * @param end_time Timestamp of the latest point in the scan in seconds
     * @param pts Rvalue vector of LiDAR points with relative timestamps
     */
    void pushScan(double stamp, double start_time, double end_time, std::vector<point_with_time_t>&& pts) {
      if (pts.empty()) return;
      std::lock_guard<std::mutex> lock(data_mtx_);
      scan_buffer_.push_back({stamp, start_time, end_time, std::move(pts)});
      if (scan_buffer_.size() > 5) {
        scan_buffer_.pop_front();
      }
    }

    /**
     * @brief Process all buffered LiDAR scans synchronized with available IMU data
     * @return Vector of LIO odometry outputs produced for each processed scan
     */
    std::vector<lio_output_t> process() {
      std::vector<lio_output_t> outputs;
      std::unique_lock<std::mutex> proc_lock(proc_mtx_, std::try_to_lock);
      if (!proc_lock.owns_lock()) return outputs;

      while (true) {
        buffered_scan_t scan;
        std::vector<imu_data_t> imus_for_preint;
        std::vector<imu_data_t> scan_imus;
        imu_data_t next_imu_after_scan;
        bool has_next_imu = false;

        {
          std::lock_guard<std::mutex> lock(data_mtx_);
          if (scan_buffer_.empty() || imu_buffer_.empty()) break;
          if (imu_buffer_.back().timestamp < scan_buffer_.front().end_time) break;

          if (!initialized_) {
            // Collect up to init_imu_samples IMUs ending at/before scan.end_time
            const double target_t = scan_buffer_.front().end_time;
            std::vector<imu_data_t> init_imus;
            for (const auto& imu : imu_buffer_) {
              if (imu.timestamp <= target_t) {
                init_imus.push_back(imu);
              } else {
                break;
              }
            }
            if (static_cast<int>(init_imus.size()) < cfg_.init_imu_samples) {
              if (static_cast<int>(imu_buffer_.size()) < cfg_.init_imu_samples) break;
              // Fallback: scan timestamp predates IMU stream; wait if scan is too old and drop stale scan
              if (scan_buffer_.size() > 1 && scan_buffer_.front().end_time < imu_buffer_.front().timestamp) {
                scan_buffer_.pop_front();
                continue;
              }
              init_imus.assign(imu_buffer_.begin(), imu_buffer_.begin() + cfg_.init_imu_samples);
            } else if (static_cast<int>(init_imus.size()) > cfg_.init_imu_samples) {
              init_imus.erase(init_imus.begin(), init_imus.end() - cfg_.init_imu_samples);
            }

            // Reject all-zero / corrupt IMU stream before initialization
            Eigen::Vector3d acc_mean  = Eigen::Vector3d::Zero();
            Eigen::Vector3d gyro_mean = Eigen::Vector3d::Zero();
            for (const auto& imu : init_imus) {
              acc_mean += imu.acc;
              gyro_mean += imu.gyro;
            }
            acc_mean /= static_cast<double>(init_imus.size());
            gyro_mean /= static_cast<double>(init_imus.size());
            if (acc_mean.norm() < 1e-3 || !acc_mean.allFinite()) {
              scan_buffer_.pop_front();
              continue;
            }

            // Wait for initial landing bounce / motion to settle before locking gravity & initial bias
            double acc_var = 0.0;
            for (const auto& imu : init_imus) {
              acc_var += (imu.acc - acc_mean).squaredNorm();
            }
            const double acc_std = std::sqrt(acc_var / static_cast<double>(init_imus.size()));
            if ((acc_std > cfg_.init_max_acc_std || gyro_mean.norm() > cfg_.init_max_gyro_norm) &&
                init_wait_scans_ < cfg_.init_max_wait_scans) {
              init_wait_scans_++;
              scan_buffer_.pop_front();
              continue;
            }

            scan = std::move(scan_buffer_.front());
            scan_buffer_.pop_front();

            while (!imu_buffer_.empty() && imu_buffer_.front().timestamp <= scan.end_time) {
              last_imu_     = imu_buffer_.front();
              has_last_imu_ = true;
              imu_buffer_.pop_front();
            }

            outputs.push_back(initialize(scan, init_imus));
            continue;
          }

          scan = std::move(scan_buffer_.front());
          scan_buffer_.pop_front();

          // Drop out-of-order scans older than last processed scan
          if (scan.end_time <= last_scan_time_ + 1e-6) {
            continue;
          }

          if (has_last_imu_) {
            scan_imus.push_back(last_imu_);
          }

          while (!imu_buffer_.empty()) {
            const auto& imu = imu_buffer_.front();
            if (imu.timestamp > scan.end_time) {
              scan_imus.push_back(imu);
              next_imu_after_scan = imu;
              has_next_imu        = true;
              break;
            }
            imus_for_preint.push_back(imu);
            if (imu.timestamp >= scan.start_time) {
              scan_imus.push_back(imu);
            }
            last_imu_     = imu;
            has_last_imu_ = true;
            imu_buffer_.pop_front();
          }
        }

        outputs.push_back(processScan(scan, imus_for_preint, scan_imus, has_next_imu ? &next_imu_after_scan : nullptr));
      }
      return outputs;
    }

    /**
     * @brief Retrieve a thread-safe copy of the current local map point cloud
     * @return Shared pointer to the local map point cloud in the world frame
     */
    pcl::PointCloud<pcl::PointXYZ>::Ptr getLocalMap() {
      std::lock_guard<std::mutex> lock(map_mtx_);
      if (cfg_.factor_type == FactorType::VGICP) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
        if (!voxelmap_) return cloud;
        cloud->points.reserve(voxelmap_->flat_voxels.size());
        for (const auto& voxel : voxelmap_->flat_voxels) {
          const Eigen::Vector4d& pt = voxel->second.mean;
          cloud->points.emplace_back(static_cast<float>(pt.x()), static_cast<float>(pt.y()), static_cast<float>(pt.z()));
        }
        cloud->width    = cloud->points.size();
        cloud->height   = 1;
        cloud->is_dense = true;
        return cloud;
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr copy(new pcl::PointCloud<pcl::PointXYZ>(*local_map_));
      return copy;
    }

  private:
    struct buffered_scan_t {
      double stamp;
      double start_time;
      double end_time;
      std::vector<point_with_time_t> pts;
    };

    struct plane_correspondence_t {
      bool valid = false;
      gtsam::Point3 p_body;
      gtsam::Point3 q_world;
      gtsam::Vector3 normal;
    };

    struct vgicp_correspondence_t {
      bool valid              = false;
      size_t voxel_num_points = 0;
      gtsam::Point3 p_body;
      gtsam::Point3 q_world;
      Eigen::Matrix3d L_inv = Eigen::Matrix3d::Identity();
    };

    lio_config_t cfg_;
    gtsam::NavState prev_state_;
    gtsam::imuBias::ConstantBias prev_bias_;
    gtsam::imuBias::ConstantBias init_bias_;
    gtsam::Pose3 last_keyframe_pose_;
    gtsam::Pose3 last_map_update_pose_;
    std::shared_ptr<gtsam::PreintegratedCombinedMeasurements> imu_preintegrated_;

    gtsam::SharedNoiseModel prior_pose_noise_, prior_vel_noise_, prior_bias_noise_;
    gtsam::SharedNoiseModel zupt_vel_noise_, bias_anchor_noise_;
    gtsam::SharedNoiseModel p2p_robust_noise_, vgicp_robust_noise_, gravity_att_noise_;

    bool initialized_      = false;
    bool has_last_imu_     = false;
    double last_scan_time_ = -1.0;
    double eff_acc_scale_  = 1.0;
    int frame_count_       = 0;
    int init_wait_scans_   = 0;

    std::mutex data_mtx_;
    std::mutex proc_mtx_;
    std::deque<imu_data_t> imu_buffer_;
    std::deque<buffered_scan_t> scan_buffer_;
    imu_data_t last_imu_;

    std::mutex map_mtx_;
    std::deque<pcl::PointCloud<pcl::PointXYZ>::Ptr> recent_keyframes_;
    pcl::PointCloud<pcl::PointXYZ>::Ptr local_map_{new pcl::PointCloud<pcl::PointXYZ>()};
    pcl::KdTreeFLANN<pcl::PointXYZ>::Ptr kdtree_{new pcl::KdTreeFLANN<pcl::PointXYZ>()};
    std::shared_ptr<small_gicp::GaussianVoxelMap> voxelmap_;

    /**
     * @brief Compute the 3x3 skew-symmetric cross-product matrix of a 3D vector
     * @param v Input 3D vector
     * @return 3x3 skew-symmetric matrix [v]_x
     */
    static Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
      Eigen::Matrix3d m;
      m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
      return m;
    }

    /**
     * @brief Check whether all pose and velocity entries of a navigation state are finite
     * @param state GTSAM navigation state to validate
     * @return True if both pose matrix and velocity vector contain only finite values, false otherwise
     */
    static bool isNavStateFinite(const gtsam::NavState& state) {
      return state.pose().matrix().allFinite() && state.v().allFinite();
    }

    /**
     * @brief Sanitize and clamp accelerometer and gyroscope biases within configured limits
     * @param bias Candidate IMU constant bias estimate
     * @return Clamped and finite IMU constant bias
     */
    gtsam::imuBias::ConstantBias clampBias(const gtsam::imuBias::ConstantBias& bias) const {
      Eigen::Vector3d ba = bias.accelerometer();
      Eigen::Vector3d bg = bias.gyroscope();
      if (!ba.allFinite()) ba = prev_bias_.accelerometer();
      if (!bg.allFinite()) bg = prev_bias_.gyroscope();
      if (cfg_.max_acc_bias > 0.0 && ba.norm() > cfg_.max_acc_bias) {
        ba *= (cfg_.max_acc_bias / ba.norm());
      }
      if (cfg_.max_gyro_bias > 0.0 && bg.norm() > cfg_.max_gyro_bias) {
        bg *= (cfg_.max_gyro_bias / bg.norm());
      }
      return gtsam::imuBias::ConstantBias(ba, bg);
    }

    /**
     * @brief Spherically interpolate an orientation from a timestamped quaternion sequence
     * @param times Monotonically increasing timestamps corresponding to rots
     * @param rots Sequence of orientation quaternions
     * @param t Query timestamp at which to interpolate
     * @return Interpolated orientation quaternion at time t
     */
    static Eigen::Quaterniond slerpAt(const std::vector<double>& times, const std::vector<Eigen::Quaterniond>& rots, double t) {
      if (rots.empty()) return Eigen::Quaterniond::Identity();
      if (rots.size() == 1 || t <= times.front()) return rots.front();
      if (t >= times.back()) return rots.back();

      auto it     = std::upper_bound(times.begin(), times.end(), t);
      size_t idx1 = std::min<size_t>(static_cast<size_t>(std::distance(times.begin(), it)), times.size() - 1);
      size_t idx0 = (idx1 > 0) ? idx1 - 1 : 0;
      double dt   = times[idx1] - times[idx0];
      double alpha = (dt > 1e-9) ? std::clamp((t - times[idx0]) / dt, 0.0, 1.0) : 0.0;
      return rots[idx0].slerp(alpha, rots[idx1]);
    }

    /**
     * @brief Initialize gravity-aligned attitude, initial IMU biases, and local map from stationary IMU samples and the first scan
     * @param scan First buffered LiDAR scan
     * @param init_imus IMU measurements collected for initialization
     * @return Initialization LIO output containing initial pose, cloud, and calibration diagnostics
     */
    lio_output_t initialize(const buffered_scan_t& scan, const std::vector<imu_data_t>& init_imus) {
      Eigen::Vector3d mean_acc  = Eigen::Vector3d::Zero();
      Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero();
      const int count           = static_cast<int>(init_imus.size());
      for (const auto& imu : init_imus) {
        mean_acc += imu.acc;
        mean_gyro += imu.gyro;
      }
      mean_acc /= static_cast<double>(count);
      mean_gyro /= static_cast<double>(count);

      double acc_var = 0.0;
      for (const auto& imu : init_imus) {
        acc_var += (imu.acc - mean_acc).squaredNorm();
      }
      double acc_std = std::sqrt(acc_var / static_cast<double>(std::max(1, count)));

      std::string warn;
      double acc_norm = mean_acc.norm();
      if (std::abs(acc_norm - cfg_.gravity_norm) > 0.35 * cfg_.gravity_norm) {
        warn += "Abnormal IMU gravity norm (" + std::to_string(acc_norm) + " vs " + std::to_string(cfg_.gravity_norm) +
                "); check lio.imu_acc_scale. ";
      }

      bool moving_at_init = (mean_gyro.norm() > 0.25 || acc_std > 1.5);
      // Auto-calibrate fine accelerometer gravity scale error (e.g. WitMotion 9.80 vs 9.81 m/s^2, within +-15% band)
      // Note: caller (process()) already holds data_mtx_.
      if (cfg_.auto_gravity_scale && !moving_at_init && acc_norm > 0.85 * cfg_.gravity_norm && acc_norm < 1.15 * cfg_.gravity_norm) {
        const double fine_ratio = cfg_.gravity_norm / acc_norm;
        if (std::abs(fine_ratio - 1.0) > 1e-4) {
          eff_acc_scale_ *= fine_ratio;
          for (auto& queued_imu : imu_buffer_) {
            queued_imu.acc *= fine_ratio;
          }
          if (has_last_imu_) {
            last_imu_.acc *= fine_ratio;
          }
          mean_acc *= fine_ratio;
          acc_norm = mean_acc.norm();
        }
      }

      Eigen::Vector3d init_gyro_bias = moving_at_init ? Eigen::Vector3d::Zero() : mean_gyro;
      if (moving_at_init) {
        warn += "IMU appears non-stationary during initialization; using zero initial gyro bias. ";
      }

      Eigen::Matrix3d R_li      = cfg_.T_lidar_imu.rotation().matrix();
      Eigen::Vector3d acc_lidar = R_li * mean_acc;
      double roll               = std::atan2(acc_lidar.y(), acc_lidar.z());
      double pitch              = std::atan2(-acc_lidar.x(), std::sqrt(acc_lidar.y() * acc_lidar.y() + acc_lidar.z() * acc_lidar.z()));
      gtsam::Pose3 init_pose(gtsam::Rot3::Ypr(0.0, pitch, roll), gtsam::Point3(0, 0, 0));

      Eigen::Vector3d g_expected_imu = R_li.transpose() * (init_pose.rotation().matrix().transpose() * Eigen::Vector3d(0, 0, cfg_.gravity_norm));
      Eigen::Vector3d init_acc_bias = moving_at_init ? Eigen::Vector3d(Eigen::Vector3d::Zero()) : Eigen::Vector3d(mean_acc - g_expected_imu);
      const double init_acc_clamp    = std::min(0.5, cfg_.max_acc_bias > 0.0 ? cfg_.max_acc_bias : 0.5);
      if (init_acc_bias.norm() > init_acc_clamp) {
        init_acc_bias *= (init_acc_clamp / init_acc_bias.norm());
      }

      prev_state_           = gtsam::NavState(init_pose, gtsam::Vector3::Zero());
      prev_bias_            = clampBias(gtsam::imuBias::ConstantBias(init_acc_bias, init_gyro_bias));
      init_bias_            = prev_bias_;
      last_keyframe_pose_   = init_pose;
      last_map_update_pose_ = init_pose;
      imu_preintegrated_->resetIntegrationAndSetBias(prev_bias_);

      last_scan_time_ = scan.end_time;

      auto init_cloud = deskewAndDownsample(scan.pts, scan.start_time, scan.end_time, {}, Eigen::Vector3d::Zero());
      pcl::PointCloud<pcl::PointXYZ>::Ptr world_cloud(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::transformPointCloud(*init_cloud, *world_cloud, init_pose.matrix().cast<float>());

      if (cfg_.factor_type == FactorType::VGICP) {
        auto scan_sg = toSmallGicpCloud(init_cloud);
        updateVoxelMap(scan_sg, init_pose);
      } else {
        updateLocalMap(world_cloud);
      }

      initialized_ = true;
      frame_count_ = 1;

      lio_output_t out;
      out.stamp       = scan.end_time;
      out.pose        = init_pose;
      out.world_cloud = world_cloud;
      out.is_keyframe = true;
      out.is_valid    = true;
      out.is_init     = true;
      out.init_roll            = roll;
      out.init_pitch           = pitch;
      out.init_acc             = acc_norm;
      out.calibrated_acc_scale = eff_acc_scale_;
      out.warning_msg          = warn;
      return out;
    }

    /**
     * @brief Run IMU preintegration, scan deskewing, factor-graph optimization, and local map update for a single scan
     * @param scan Buffered LiDAR scan to process
     * @param imus_for_preint IMU measurements spanning the interval since the previous scan
     * @param scan_imus IMU measurements bracketing the scan duration for motion deskewing
     * @param next_imu_after_scan Optional pointer to the first IMU sample after scan.end_time for endpoint interpolation
     * @return LIO odometry output for the processed scan
     */
    lio_output_t processScan(const buffered_scan_t& scan, const std::vector<imu_data_t>& imus_for_preint, const std::vector<imu_data_t>& scan_imus,
                             const imu_data_t* next_imu_after_scan) {
      double prev_t             = last_scan_time_;
      double acc_std_interval   = 0.0;
      Eigen::Vector3d mean_acc  = Eigen::Vector3d::Zero();
      Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero();
      if (!imus_for_preint.empty()) {
        for (const auto& imu : imus_for_preint) {
          mean_acc += imu.acc;
          mean_gyro += imu.gyro;
        }
        mean_acc /= static_cast<double>(imus_for_preint.size());
        mean_gyro /= static_cast<double>(imus_for_preint.size());
        double acc_var = 0.0;
        for (const auto& imu : imus_for_preint) {
          acc_var += (imu.acc - mean_acc).squaredNorm();
        }
        acc_std_interval = std::sqrt(acc_var / static_cast<double>(imus_for_preint.size()));
      }

      // Clip extreme non-physical impact spikes (> 2g above gravity) before preintegration
      const double max_acc_mag = cfg_.gravity_norm + 20.0;
      auto sanitize_acc = [max_acc_mag](const Eigen::Vector3d& a) -> Eigen::Vector3d {
        const double n = a.norm();
        if (!a.allFinite() || n < 1e-6) return Eigen::Vector3d::Zero();
        return (n > max_acc_mag) ? (a * (max_acc_mag / n)) : a;
      };

      for (const auto& imu : imus_for_preint) {
        double dt = imu.timestamp - prev_t;
        if (dt > 0.0 && dt < 0.2) {
          imu_preintegrated_->integrateMeasurement(sanitize_acc(imu.acc), imu.gyro, dt);
        }
        if (imu.timestamp > prev_t) prev_t = imu.timestamp;
      }
      if (has_last_imu_ && scan.end_time > prev_t && (scan.end_time - prev_t) < 0.2) {
        double dt             = scan.end_time - prev_t;
        Eigen::Vector3d acc_i = last_imu_.acc;
        Eigen::Vector3d gyr_i = last_imu_.gyro;
        if (next_imu_after_scan && next_imu_after_scan->timestamp > last_imu_.timestamp + 1e-9) {
          double t_mid = 0.5 * (prev_t + scan.end_time);
          double alpha = std::clamp((t_mid - last_imu_.timestamp) / (next_imu_after_scan->timestamp - last_imu_.timestamp), 0.0, 1.0);
          acc_i        = (1.0 - alpha) * last_imu_.acc + alpha * next_imu_after_scan->acc;
          gyr_i        = (1.0 - alpha) * last_imu_.gyro + alpha * next_imu_after_scan->gyro;
        }
        imu_preintegrated_->integrateMeasurement(sanitize_acc(acc_i), gyr_i, dt);
        prev_t = scan.end_time;
      }
      last_scan_time_ = std::max(prev_t, scan.end_time);

      double imu_dt = imu_preintegrated_->deltaTij();
      bool imu_ok   = (imu_dt > 1e-4 && imu_dt < 1.0);
      if (!imu_ok && imu_dt >= 1.0) {
        imu_preintegrated_->resetIntegrationAndSetBias(prev_bias_);
      }

      // Guard against severe impulsive contact chatter (e.g. legged footstep / off-road shock):
      // when accelerometer std-dev explodes, trust gyro rotation + constant-velocity translation
      // instead of letting non-physical shock impulses corrupt the preintegrated velocity.
      const bool imu_shock = (acc_std_interval > 2.5);
      gtsam::NavState predicted_state;
      if (imu_ok && !imu_shock) {
        predicted_state = imu_preintegrated_->predict(prev_state_, prev_bias_);
      } else if (imu_ok && imu_shock) {
        gtsam::NavState imu_pred = imu_preintegrated_->predict(prev_state_, prev_bias_);
        gtsam::Pose3 cv_pose(imu_pred.pose().rotation(), prev_state_.pose().translation() + prev_state_.v() * imu_dt);
        predicted_state = gtsam::NavState(cv_pose, prev_state_.v());
        imu_ok          = false;
      } else {
        predicted_state = prev_state_;
      }
      if (!isNavStateFinite(predicted_state) || predicted_state.v().norm() > cfg_.max_velocity) {
        Eigen::Vector3d safe_v = prev_state_.v();
        if (!safe_v.allFinite()) safe_v.setZero();
        if (safe_v.norm() > cfg_.max_velocity) safe_v *= (cfg_.max_velocity / safe_v.norm());
        predicted_state = gtsam::NavState(prev_state_.pose(), safe_v);
        imu_ok          = false;
      }

      // Estimate average body velocity for translational deskew
      Eigen::Vector3d avg_v_world = 0.5 * (prev_state_.v() + predicted_state.v());
      Eigen::Vector3d v_end_body  = predicted_state.pose().rotation().matrix().transpose() * avg_v_world;
      auto scan_cloud             = deskewAndDownsample(scan.pts, scan.start_time, scan.end_time, scan_imus, v_end_body);

      // Range-stratified point sampling: guarantee sufficient near-field ground/rock points
      // (critical for sparse 16-ring LiDARs like VLP-16 in forested/sloped outdoor terrain)
      std::vector<size_t> opt_indices;
      const size_t n_pts = scan_cloud->size();
      const size_t max_c = static_cast<size_t>(std::max(1, cfg_.max_correspondences));
      if (n_pts <= max_c) {
        opt_indices.resize(n_pts);
        for (size_t i = 0; i < n_pts; ++i) opt_indices[i] = i;
      } else {
        const float near_sq = static_cast<float>(cfg_.near_range_thresh * cfg_.near_range_thresh);
        std::vector<size_t> near_idx;
        std::vector<size_t> far_idx;
        near_idx.reserve(n_pts / 2);
        far_idx.reserve(n_pts / 2);
        for (size_t i = 0; i < n_pts; ++i) {
          const auto& pt = scan_cloud->points[i];
          const float r2 = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
          if (r2 <= near_sq) {
            near_idx.push_back(i);
          } else {
            far_idx.push_back(i);
          }
        }
        const double ratio    = std::clamp(cfg_.near_sample_ratio, 0.0, 1.0);
        size_t quota_near     = std::min(near_idx.size(), static_cast<size_t>(std::round(static_cast<double>(max_c) * ratio)));
        size_t quota_far      = std::min(far_idx.size(), max_c - quota_near);
        if (quota_near + quota_far < max_c) {
          const size_t rem = max_c - (quota_near + quota_far);
          if (near_idx.size() > quota_near) {
            quota_near = std::min(near_idx.size(), quota_near + rem);
          } else if (far_idx.size() > quota_far) {
            quota_far = std::min(far_idx.size(), quota_far + rem);
          }
        }
        opt_indices.reserve(quota_near + quota_far);
        for (size_t k = 0; k < quota_near; ++k) {
          opt_indices.push_back(near_idx[(k * near_idx.size()) / quota_near]);
        }
        for (size_t k = 0; k < quota_far; ++k) {
          opt_indices.push_back(far_idx[(k * far_idx.size()) / quota_far]);
        }
      }

      std::shared_ptr<small_gicp::PointCloud> scan_sg;
      std::unique_ptr<small_gicp::UnsafeKdTree<small_gicp::PointCloud>> scan_kdtree;
      std::vector<uint8_t> cov_ready;
      if (cfg_.factor_type == FactorType::VGICP && !scan_cloud->empty()) {
        scan_sg     = toSmallGicpPointsOnly(scan_cloud);
        scan_kdtree = std::make_unique<small_gicp::UnsafeKdTree<small_gicp::PointCloud>>(*scan_sg);
        cov_ready.assign(scan_sg->size(), 0);
        estimateCovariancesSubset(*scan_sg, *scan_kdtree, opt_indices, cov_ready);
      }

      // IMU-based stationary pre-check (ZUPT) & gravity direction observation
      bool imu_stationary        = false;
      bool has_gravity_obs       = false;
      Eigen::Vector3d grav_b_up  = Eigen::Vector3d(0.0, 0.0, 1.0);
      if (imu_ok && imus_for_preint.size() >= 3) {
        Eigen::Vector3d mean_acc  = Eigen::Vector3d::Zero();
        Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero();
        for (const auto& imu : imus_for_preint) {
          mean_acc += imu.acc;
          mean_gyro += imu.gyro;
        }
        mean_acc /= static_cast<double>(imus_for_preint.size());
        mean_gyro /= static_cast<double>(imus_for_preint.size());

        double acc_var = 0.0;
        for (const auto& imu : imus_for_preint) {
          acc_var += (imu.acc - mean_acc).squaredNorm();
        }
        const double acc_std          = std::sqrt(acc_var / static_cast<double>(imus_for_preint.size()));
        const Eigen::Vector3d acc_cor = mean_acc - prev_bias_.accelerometer();
        const double gyr_corr         = (mean_gyro - prev_bias_.gyroscope()).norm();
        const double acc_diff         = std::abs(acc_cor.norm() - cfg_.gravity_norm);

        if (cfg_.enable_zupt && prev_state_.v().norm() < 0.20 && gyr_corr < 0.03 && acc_std < 0.25 && acc_diff < 0.45) {
          imu_stationary = true;
        }
        if (cfg_.enable_gravity_attitude) {
          if (cfg_.use_imu_orientation_attitude && has_last_imu_ && last_imu_.has_orientation &&
              last_imu_.orientation.coeffs().allFinite() && last_imu_.orientation.norm() > 0.5) {
            // Extract pure Roll/Pitch gravity direction from IMU's fused quaternion (100% yaw-invariant)
            const Eigen::Quaterniond q_wi   = last_imu_.orientation.normalized();
            const Eigen::Vector3d up_imu    = q_wi.inverse() * Eigen::Vector3d(0.0, 0.0, 1.0);
            const Eigen::Vector3d up_lidar  = cfg_.T_lidar_imu.rotation().matrix() * up_imu;
            if (up_lidar.allFinite() && up_lidar.norm() > 1e-3) {
              grav_b_up       = up_lidar.normalized();
              has_gravity_obs = true;
            }
          } else if (acc_cor.norm() > 1e-3 && acc_diff < cfg_.gravity_align_acc_thresh && acc_std < 0.8) {
            const Eigen::Vector3d acc_lidar = cfg_.T_lidar_imu.rotation().matrix() * acc_cor;
            if (acc_lidar.allFinite() && acc_lidar.norm() > 1e-3) {
              grav_b_up       = acc_lidar.normalized();
              has_gravity_obs = true;
            }
          }
        }
      }

      gtsam::NavState cur_state             = predicted_state;
      gtsam::imuBias::ConstantBias cur_bias = prev_bias_;
      int valid_corresp_count               = 0;
      bool opt_ok                           = !scan_cloud->empty();
      bool is_degenerate                    = false;
      bool is_stationary                    = false;
      std::string warn_msg;

      for (int iter = 0; opt_ok && iter < cfg_.opt_outer_iterations; ++iter) {
        gtsam::NonlinearFactorGraph graph;
        gtsam::Values initial;

        graph.add(gtsam::PriorFactor<gtsam::Pose3>(X(0), prev_state_.pose(), prior_pose_noise_));
        graph.add(gtsam::PriorFactor<gtsam::Vector3>(V(0), prev_state_.v(), prior_vel_noise_));
        graph.add(gtsam::PriorFactor<gtsam::imuBias::ConstantBias>(B(0), prev_bias_, prior_bias_noise_));
        graph.add(gtsam::PriorFactor<gtsam::imuBias::ConstantBias>(B(1), init_bias_, bias_anchor_noise_));

        if (imu_ok) {
          graph.add(gtsam::CombinedImuFactor(X(0), V(0), X(1), V(1), B(0), B(1), *imu_preintegrated_));
        } else {
          // Gyro-rotation + constant-velocity pose prior when IMU accelerometer suffered severe shock
          gtsam::Pose3 rel_pred = prev_state_.pose().between(predicted_state.pose());
          auto weak_pose_noise  = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 0.05, 0.05, 0.05, 0.5, 0.5, 0.5).finished());
          graph.add(gtsam::BetweenFactor<gtsam::Pose3>(X(0), X(1), rel_pred, weak_pose_noise));
          graph.add(gtsam::BetweenFactor<gtsam::Vector3>(V(0), V(1), gtsam::Vector3::Zero(), prior_vel_noise_));
          graph.add(gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>(B(0), B(1), gtsam::imuBias::ConstantBias(), prior_bias_noise_));
        }

        valid_corresp_count  = 0;
        Eigen::Matrix3d H_tt = Eigen::Matrix3d::Zero();
        Eigen::Matrix3d H_rr = Eigen::Matrix3d::Zero();
        Eigen::Matrix<double, 6, 6> H_lidar = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> g_lidar = Eigen::Matrix<double, 6, 1>::Zero();
        const Eigen::Matrix3d R_cur         = cur_state.pose().rotation().matrix();
        const double range_slope            = std::max(0.0, cfg_.range_sigma_slope);

        if (cfg_.factor_type == FactorType::VGICP) {
          std::vector<vgicp_correspondence_t> corresps(opt_indices.size());
          {
            std::lock_guard<std::mutex> lock(map_mtx_);
            const double max_sq_dist = cfg_.max_plane_dist * cfg_.max_plane_dist;
#pragma omp parallel for num_threads(cfg_.num_threads)
            for (size_t i = 0; i < opt_indices.size(); ++i) {
              size_t idx          = opt_indices[i];
              Eigen::Vector3d p_b = scan_sg->point(idx).head<3>();
              gtsam::Point3 p_w   = cur_state.pose().transformFrom(p_b);
              Eigen::Vector4d p_w4(p_w.x(), p_w.y(), p_w.z(), 1.0);

              size_t k_index   = 0;
              double k_sq_dist = 0.0;
              if (voxelmap_->nearest_neighbor_search(p_w4, &k_index, &k_sq_dist) > 0 && k_sq_dist <= max_sq_dist) {
                const size_t vid      = voxelmap_->voxel_id(k_index);
                const auto& voxel     = voxelmap_->flat_voxels[vid]->second;
                Eigen::Matrix3d cov_b = scan_sg->cov(idx).block<3, 3>(0, 0);
                Eigen::Matrix3d cov_w = voxel.cov.block<3, 3>(0, 0);
                if (cov_b.allFinite() && cov_w.allFinite()) {
                  Eigen::Matrix3d RCR = cov_w + R_cur * cov_b * R_cur.transpose() + Eigen::Matrix3d::Identity() * 1e-4;
                  Eigen::LLT<Eigen::Matrix3d> llt(RCR);
                  if (llt.info() == Eigen::Success) {
                    Eigen::Matrix3d L_inv = llt.matrixL().solve(Eigen::Matrix3d::Identity());
                    if (L_inv.allFinite()) {
                      corresps[i].valid            = true;
                      corresps[i].voxel_num_points = voxel.num_points;
                      corresps[i].p_body           = p_b;
                      corresps[i].q_world          = voxel.mean.head<3>();
                      corresps[i].L_inv            = L_inv;
                    }
                  }
                }
              }
            }
          }

          // Prefer well-populated target voxels (>= min_voxel_points) to reject single-hit noise & dynamic ghosts;
          // automatically relax to >= 1 during startup or if too few correspondences pass.
          size_t min_vpts = (frame_count_ >= 5 && cfg_.vgicp_min_voxel_points > 1)
                                ? static_cast<size_t>(cfg_.vgicp_min_voxel_points)
                                : size_t(1);
          if (min_vpts > 1) {
            int qualified = 0;
            for (const auto& c : corresps) {
              if (c.valid && c.voxel_num_points >= min_vpts) qualified++;
            }
            if (qualified < cfg_.min_correspondences) {
              min_vpts = 1;
            }
          }

          constexpr double kHuberVgicp = 1.5;
          for (const auto& c : corresps) {
            if (!c.valid || c.voxel_num_points < min_vpts) continue;
            const double range_scale = 1.0 + range_slope * c.p_body.norm();
            const double sig         = std::max(1e-4, cfg_.vgicp_sigma * range_scale);
            const double inv_sig     = 1.0 / sig;

            if (cfg_.use_aggregated_factor) {
              gtsam::Matrix36 H_pose;
              gtsam::Point3 p_w            = cur_state.pose().transformFrom(c.p_body, H_pose);
              Eigen::Vector3d r0           = (c.L_inv * (p_w - c.q_world)) * inv_sig;
              const double r_norm          = r0.norm();
              const double wh              = (r_norm > kHuberVgicp) ? (kHuberVgicp / r_norm) : 1.0;
              Eigen::Matrix<double, 3, 6> J = (c.L_inv * H_pose) * inv_sig;
              H_lidar.noalias() += wh * (J.transpose() * J);
              g_lidar.noalias() += wh * (J.transpose() * r0);
            } else {
              Eigen::Matrix3d L_scaled = c.L_inv / range_scale;
              graph.add(VGICPFactor(X(1), c.p_body, c.q_world, L_scaled, vgicp_robust_noise_));
              if (cfg_.enable_degeneracy_handling) {
                const double inv_sig2 = inv_sig * inv_sig;
                Eigen::Matrix3d M_w   = (c.L_inv.transpose() * c.L_inv) * inv_sig2;
                Eigen::Matrix3d M_b   = R_cur.transpose() * M_w * R_cur;
                H_tt += M_b;
                Eigen::Matrix3d S = skew(c.p_body);
                H_rr += S.transpose() * M_b * S;
              }
            }
            valid_corresp_count++;
          }
        } else {
          std::vector<plane_correspondence_t> corresps(opt_indices.size());
          {
            std::lock_guard<std::mutex> lock(map_mtx_);
#pragma omp parallel for num_threads(cfg_.num_threads)
            for (size_t i = 0; i < opt_indices.size(); ++i) {
              const auto& pt = scan_cloud->points[opt_indices[i]];
              gtsam::Point3 p_b(pt.x, pt.y, pt.z);
              gtsam::Point3 p_w = cur_state.pose().transformFrom(p_b);
              gtsam::Point3 q_w;
              gtsam::Vector3 n_w;
              if (findNearestPlane(p_w, q_w, n_w)) {
                corresps[i] = {true, p_b, q_w, n_w};
              }
            }
          }

          constexpr double kHuberP2P = 0.5;
          for (const auto& c : corresps) {
            if (!c.valid) continue;
            const double range_scale = 1.0 + range_slope * c.p_body.norm();
            const double sig         = std::max(1e-4, cfg_.lidar_pt_sigma * range_scale);
            const double inv_sig     = 1.0 / sig;

            if (cfg_.use_aggregated_factor) {
              gtsam::Matrix36 H_pose;
              gtsam::Point3 p_w            = cur_state.pose().transformFrom(c.p_body, H_pose);
              const double r0              = c.normal.dot(p_w - c.q_world) * inv_sig;
              const double r_abs           = std::abs(r0);
              const double wh              = (r_abs > kHuberP2P) ? (kHuberP2P / r_abs) : 1.0;
              Eigen::Matrix<double, 1, 6> J = (c.normal.transpose() * H_pose) * inv_sig;
              H_lidar.noalias() += wh * (J.transpose() * J);
              g_lidar.noalias() += (wh * r0) * J.transpose();
            } else {
              auto pt_noise = (range_slope > 0.0)
                                  ? gtsam::noiseModel::Robust::Create(
                                        gtsam::noiseModel::mEstimator::Huber::Create(kHuberP2P),
                                        gtsam::noiseModel::Isotropic::Sigma(1, sig))
                                  : p2p_robust_noise_;
              graph.add(PointToPlaneFactor(X(1), c.p_body, c.q_world, c.normal, pt_noise));
              if (cfg_.enable_degeneracy_handling) {
                const double w      = inv_sig * inv_sig;
                Eigen::Vector3d n_b = R_cur.transpose() * c.normal;
                H_tt += w * (n_b * n_b.transpose());
                Eigen::Vector3d pxn = c.p_body.cross(n_b);
                H_rr += w * (pxn * pxn.transpose());
              }
            }
            valid_corresp_count++;
          }
        }

        if (valid_corresp_count < cfg_.min_correspondences) {
          opt_ok   = false;
          warn_msg = "Too few LiDAR correspondences (" + std::to_string(valid_corresp_count) + "); falling back to IMU prediction.";
          break;
        }

        if (cfg_.use_aggregated_factor) {
          graph.add(QuadraticPose3Factor(X(1), cur_state.pose(), H_lidar, g_lidar));
          if (cfg_.enable_degeneracy_handling) {
            H_rr = H_lidar.block<3, 3>(0, 0);
            H_tt = H_lidar.block<3, 3>(3, 3);
          }
        }

        // Degeneracy-aware selective regularization along unconstrained axes only
        bool iter_degenerate = false;
        if (cfg_.enable_degeneracy_handling) {
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_t(H_tt);
          Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_r(H_rr);
          Eigen::Vector3d evals_t = eig_t.eigenvalues();
          Eigen::Vector3d evals_r = eig_r.eigenvalues();

          Eigen::Vector3d reg_t = Eigen::Vector3d::Constant(1e-6);
          Eigen::Vector3d reg_r = Eigen::Vector3d::Constant(1e-6);

          const double t_ratio_thresh = 0.005 * std::max(0.0, evals_t(2));
          const double r_ratio_thresh = 0.005 * std::max(0.0, evals_r(2));

          for (int k = 0; k < 3; ++k) {
            if (evals_t(k) < cfg_.degeneracy_thresh_trans || evals_t(k) < t_ratio_thresh) {
              reg_t(k)        = 100.0; // sigma = 0.10 m soft pull toward predicted pose along degenerate axis
              iter_degenerate = true;
            }
            if (evals_r(k) < cfg_.degeneracy_thresh_rot || evals_r(k) < r_ratio_thresh) {
              reg_r(k)        = 400.0; // sigma = 0.05 rad soft pull toward predicted pose along degenerate axis
              iter_degenerate = true;
            }
          }

          if (iter_degenerate) {
            is_degenerate           = true;
            Eigen::Matrix3d V_t     = eig_t.eigenvectors();
            Eigen::Matrix3d V_r     = eig_r.eigenvectors();
            gtsam::Matrix66 Info_reg = gtsam::Matrix66::Zero();
            Info_reg.block<3, 3>(0, 0) = V_r * reg_r.asDiagonal() * V_r.transpose();
            Info_reg.block<3, 3>(3, 3) = V_t * reg_t.asDiagonal() * V_t.transpose();
            Info_reg                   = 0.5 * (Info_reg + Info_reg.transpose());
            auto deg_noise             = gtsam::noiseModel::Gaussian::Information(Info_reg);
            graph.add(gtsam::PriorFactor<gtsam::Pose3>(X(1), predicted_state.pose(), deg_noise));
          }
        }

        // Soft continuous gravity attitude constraint (prevents pitch/roll runaway -> Z velocity drift)
        if (has_gravity_obs) {
          graph.add(gtsam::Pose3AttitudeFactor(X(1), gtsam::Unit3(0.0, 0.0, 1.0), gravity_att_noise_, gtsam::Unit3(grav_b_up)));
        }

        // Zero Velocity Update (ZUPT) when stationary
        if (imu_stationary) {
          double lidar_disp = prev_state_.pose().between(cur_state.pose()).translation().norm();
          if (iter == 0 || lidar_disp < 0.03) {
            graph.add(gtsam::PriorFactor<gtsam::Vector3>(V(1), gtsam::Vector3::Zero(), zupt_vel_noise_));
            is_stationary = true;
          }
        }

        initial.insert(X(0), prev_state_.pose());
        initial.insert(V(0), prev_state_.v());
        initial.insert(B(0), prev_bias_);
        initial.insert(X(1), cur_state.pose());
        initial.insert(V(1), cur_state.v());
        initial.insert(B(1), cur_bias);

        try {
          gtsam::LevenbergMarquardtParams lm_params;
          lm_params.maxIterations = 5;
          lm_params.setVerbosityLM("SILENT");
          gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, lm_params);
          gtsam::Values result = optimizer.optimize();

          gtsam::Pose3 next_pose    = result.at<gtsam::Pose3>(X(1));
          gtsam::Vector3 next_vel   = result.at<gtsam::Vector3>(V(1));
          auto next_bias            = clampBias(result.at<gtsam::imuBias::ConstantBias>(B(1)));
          gtsam::NavState next_st(next_pose, next_vel);

          if (!isNavStateFinite(next_st)) {
            opt_ok   = false;
            warn_msg = "Non-finite state produced by LM optimizer; falling back to IMU prediction.";
            break;
          }

          gtsam::Pose3 delta = cur_state.pose().between(next_pose);
          cur_state          = next_st;
          cur_bias           = next_bias;

          if (delta.translation().norm() < 1e-3 && delta.rotation().axisAngle().second < 1e-3) {
            break;
          }
        } catch (const std::exception& e) {
          opt_ok   = false;
          warn_msg = std::string("LM optimization exception: ") + e.what();
          break;
        }
      }

      // Post-optimization sanity check (jump & velocity bounds)
      bool used_fallback = false;
      if (opt_ok) {
        const gtsam::Pose3& ref_pose = imu_ok ? predicted_state.pose() : prev_state_.pose();
        gtsam::Pose3 jump_delta      = ref_pose.between(cur_state.pose());
        const double jump_trans      = jump_delta.translation().norm();
        const double jump_rot        = jump_delta.rotation().axisAngle().second;
        const double max_t           = imu_ok ? cfg_.max_pose_jump_trans : (cfg_.max_pose_jump_trans * 2.0);
        const double max_r           = imu_ok ? cfg_.max_pose_jump_rot : (cfg_.max_pose_jump_rot * 2.0);

        if (!isNavStateFinite(cur_state) || cur_state.v().norm() > cfg_.max_velocity || jump_trans > max_t || jump_rot > max_r) {
          opt_ok   = false;
          warn_msg = "Rejected anomalous optimization jump (dt=" + std::to_string(jump_trans) + "m, dr=" + std::to_string(jump_rot) +
                     "rad, |v|=" + std::to_string(cur_state.v().norm()) + "); falling back to IMU prediction.";
        }
      }

      bool match_success = opt_ok && (valid_corresp_count >= cfg_.min_correspondences);
      if (match_success && imu_dt > 1e-3) {
        // Kinematic velocity consistency: prevent IMU bias/shock from building runaway velocity
        // inconsistent with LiDAR frame-to-frame displacement
        const Eigen::Vector3d v_lidar = (cur_state.pose().translation() - prev_state_.pose().translation()) / imu_dt;
        if (v_lidar.allFinite() && v_lidar.norm() <= cfg_.max_velocity) {
          const Eigen::Vector3d v_opt = cur_state.v();
          const double v_err          = (v_opt - v_lidar).norm();
          if (imu_shock || !imu_ok) {
            cur_state = gtsam::NavState(cur_state.pose(), 0.7 * v_lidar + 0.3 * prev_state_.v());
          } else if (v_err > 0.5) {
            // Smoothly pull runaway velocity back toward LiDAR-consistent kinematics
            cur_state = gtsam::NavState(cur_state.pose(), 0.5 * v_opt + 0.5 * v_lidar);
          }
        }
      } else if (!match_success) {
        used_fallback = true;
        Eigen::Vector3d damped_v = predicted_state.v() * 0.90;
        if (damped_v.norm() > cfg_.max_velocity) damped_v *= (cfg_.max_velocity / damped_v.norm());
        cur_state = gtsam::NavState(predicted_state.pose(), damped_v);
        cur_bias  = prev_bias_;
      }

      prev_state_ = cur_state;
      prev_bias_  = clampBias(cur_bias);
      imu_preintegrated_->resetIntegrationAndSetBias(prev_bias_);
      frame_count_++;

      pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::transformPointCloud(*scan_cloud, *aligned_cloud, cur_state.pose().matrix().cast<float>());

      gtsam::Pose3 map_delta = last_map_update_pose_.between(cur_state.pose());
      bool should_update_map = (frame_count_ <= 5) ||
                               (map_delta.translation().norm() > cfg_.map_update_min_trans ||
                                map_delta.rotation().axisAngle().second > cfg_.map_update_min_rot);

      if (should_update_map && match_success && !used_fallback && !scan_cloud->empty()) {
        if (cfg_.factor_type == FactorType::VGICP) {
          estimateRemainingCovariances(*scan_sg, *scan_kdtree, cov_ready);
          updateVoxelMap(scan_sg, cur_state.pose());
        } else {
          updateLocalMap(aligned_cloud);
        }
        last_map_update_pose_ = cur_state.pose();
      }

      gtsam::Pose3 kf_delta = last_keyframe_pose_.between(cur_state.pose());
      bool is_keyframe      = (kf_delta.translation().norm() > cfg_.kf_min_trans || kf_delta.rotation().axisAngle().second > cfg_.kf_min_rot);
      if (is_keyframe) {
        last_keyframe_pose_ = cur_state.pose();
      }

      lio_output_t out;
      out.stamp         = scan.end_time;
      out.pose          = cur_state.pose();
      out.velocity      = cur_state.v();
      out.world_cloud   = aligned_cloud;
      out.is_keyframe   = is_keyframe;
      out.is_valid      = match_success;
      out.is_degenerate = is_degenerate;
      out.is_stationary = is_stationary;
      out.used_fallback = used_fallback;
      out.imu_dt        = imu_dt;
      out.corresp_count = valid_corresp_count;
      out.warning_msg   = warn_msg;
      return out;
    }

    /**
     * @brief Convert a PCL point cloud to a small_gicp PointCloud copying point coordinates only
     * @param cloud Input PCL point cloud
     * @return Shared pointer to the converted small_gicp point cloud without covariances
     */
    std::shared_ptr<small_gicp::PointCloud> toSmallGicpPointsOnly(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) const {
      auto sg = std::make_shared<small_gicp::PointCloud>();
      sg->resize(cloud->size());
      for (size_t i = 0; i < cloud->size(); ++i) {
        const auto& pt = cloud->points[i];
        sg->point(i)   = Eigen::Vector4d(pt.x, pt.y, pt.z, 1.0);
      }
      return sg;
    }

    /**
     * @brief Estimate local point covariances in parallel for a specified subset of point indices
     * @param sg Target small_gicp point cloud to populate with covariances
     * @param kdtree Prebuilt KD-tree over the points in sg
     * @param indices Point indices whose local covariances should be computed
     * @param cov_ready Per-point flag array updated to 1 for each computed index
     */
    void estimateCovariancesSubset(small_gicp::PointCloud& sg, const small_gicp::UnsafeKdTree<small_gicp::PointCloud>& kdtree,
                                   const std::vector<size_t>& indices, std::vector<uint8_t>& cov_ready) const {
#pragma omp parallel for num_threads(cfg_.num_threads)
      for (size_t k = 0; k < indices.size(); ++k) {
        size_t idx = indices[k];
        small_gicp::estimate_local_features<small_gicp::CovarianceSetter<small_gicp::PointCloud>>(sg, kdtree, cfg_.vgicp_num_neighbors, idx);
        cov_ready[idx] = 1;
      }
    }

    /**
     * @brief Estimate local point covariances in parallel for all points not yet marked ready
     * @param sg Target small_gicp point cloud to populate with remaining covariances
     * @param kdtree Prebuilt KD-tree over the points in sg
     * @param cov_ready Per-point flag array indicating which points already have covariances
     */
    void estimateRemainingCovariances(small_gicp::PointCloud& sg, const small_gicp::UnsafeKdTree<small_gicp::PointCloud>& kdtree,
                                      const std::vector<uint8_t>& cov_ready) const {
#pragma omp parallel for num_threads(cfg_.num_threads)
      for (size_t i = 0; i < sg.size(); ++i) {
        if (!cov_ready[i]) {
          small_gicp::estimate_local_features<small_gicp::CovarianceSetter<small_gicp::PointCloud>>(sg, kdtree, cfg_.vgicp_num_neighbors, i);
        }
      }
    }

    /**
     * @brief Convert a PCL point cloud to a small_gicp PointCloud and estimate covariances for all points
     * @param cloud Input PCL point cloud
     * @return Shared pointer to the converted small_gicp point cloud with estimated covariances
     */
    std::shared_ptr<small_gicp::PointCloud> toSmallGicpCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) const {
      auto sg = toSmallGicpPointsOnly(cloud);
      small_gicp::estimate_covariances_omp(*sg, cfg_.vgicp_num_neighbors, cfg_.num_threads);
      return sg;
    }

    /**
     * @brief Insert a scan into the VGICP Gaussian voxel map at the given world pose
     * @param scan_sg Source small_gicp point cloud with covariances in the body frame
     * @param pose Estimated world pose of the scan
     */
    void updateVoxelMap(const std::shared_ptr<small_gicp::PointCloud>& scan_sg, const gtsam::Pose3& pose) {
      std::lock_guard<std::mutex> lock(map_mtx_);
      Eigen::Isometry3d T(pose.matrix());
      voxelmap_->insert(*scan_sg, T);
    }

    /**
     * @brief Append a world-frame scan to the sliding-window local map and rebuild the KD-tree
     * @param world_cloud Aligned scan point cloud in the world frame
     */
    void updateLocalMap(const pcl::PointCloud<pcl::PointXYZ>::Ptr& world_cloud) {
      std::lock_guard<std::mutex> lock(map_mtx_);
      recent_keyframes_.push_back(world_cloud);
      if (recent_keyframes_.size() > cfg_.local_map_window_size) {
        recent_keyframes_.pop_front();
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr merged(new pcl::PointCloud<pcl::PointXYZ>());
      for (const auto& kf : recent_keyframes_) {
        *merged += *kf;
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      vg.setLeafSize(cfg_.local_map_voxel_size, cfg_.local_map_voxel_size, cfg_.local_map_voxel_size);
      vg.setInputCloud(merged);
      vg.filter(*filtered);

      local_map_ = filtered;
      kdtree_->setInputCloud(local_map_);
    }

    /**
     * @brief Deskew raw LiDAR points to the scan end time using IMU rotation and body velocity, then downsample
     * @param raw_pts Raw scan points with relative timestamps
     * @param scan_start_time Start timestamp of the scan in seconds
     * @param scan_end_time End timestamp of the scan in seconds
     * @param scan_imus IMU measurements spanning the scan duration
     * @param v_end_body Average linear velocity expressed in the scan-end body frame
     * @return Shared pointer to the deskewed and voxel-downsampled PCL point cloud
     */
    pcl::PointCloud<pcl::PointXYZ>::Ptr deskewAndDownsample(const std::vector<point_with_time_t>& raw_pts, double scan_start_time,
                                                            double scan_end_time, const std::vector<imu_data_t>& scan_imus,
                                                            const Eigen::Vector3d& v_end_body) const {
      if (raw_pts.empty()) {
        return pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>());
      }

      const double scan_duration = scan_end_time - scan_start_time;
      const bool do_deskew       = cfg_.enable_deskew && (scan_duration > 1e-4) && (scan_imus.size() >= 2);

      std::vector<double> imu_times;
      std::vector<Eigen::Quaterniond> imu_rots;
      Eigen::Matrix3d R_li = cfg_.T_lidar_imu.rotation().matrix();
      Eigen::Vector3d bg   = prev_bias_.gyroscope();

      if (do_deskew) {
        Eigen::Quaterniond q_cur = Eigen::Quaterniond::Identity();
        imu_times.push_back(scan_imus.front().timestamp);
        imu_rots.push_back(q_cur);

        for (size_t i = 1; i < scan_imus.size(); ++i) {
          double dt = scan_imus[i].timestamp - scan_imus[i - 1].timestamp;
          if (dt <= 0.0 || dt > 0.1) continue;

          Eigen::Vector3d w_lidar = R_li * (0.5 * (scan_imus[i - 1].gyro + scan_imus[i].gyro) - bg);
          Eigen::Vector3d dtheta  = w_lidar * dt;
          double angle            = dtheta.norm();
          if (angle > 1e-8) {
            q_cur = q_cur * Eigen::Quaterniond(Eigen::AngleAxisd(angle, dtheta / angle));
            q_cur.normalize();
          }
          imu_times.push_back(scan_imus[i].timestamp);
          imu_rots.push_back(q_cur);
        }
      }

      const Eigen::Quaterniond q_end     = slerpAt(imu_times, imu_rots, scan_end_time);
      const Eigen::Quaterniond q_end_inv = q_end.inverse();

      small_gicp::PointCloud deskewed_sg;
      deskewed_sg.resize(raw_pts.size());

#pragma omp parallel for num_threads(cfg_.num_threads)
      for (size_t i = 0; i < raw_pts.size(); ++i) {
        Eigen::Vector3d p = raw_pts[i].p.cast<double>();
        if (do_deskew && !imu_rots.empty()) {
          double pt_time          = std::clamp(scan_start_time + raw_pts[i].rel_time, scan_start_time, scan_end_time);
          Eigen::Quaterniond q_pt = slerpAt(imu_times, imu_rots, pt_time);
          p                       = (q_end_inv * q_pt) * p + v_end_body * (pt_time - scan_end_time);
        }
        deskewed_sg.point(i) = Eigen::Vector4d(p.x(), p.y(), p.z(), 1.0);
      }

      std::shared_ptr<small_gicp::PointCloud> ds_sg;
      if (cfg_.voxel_size > 1e-4) {
        ds_sg = small_gicp::voxelgrid_sampling_omp(deskewed_sg, cfg_.voxel_size, cfg_.num_threads);
      } else {
        ds_sg = std::make_shared<small_gicp::PointCloud>(std::move(deskewed_sg));
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(new pcl::PointCloud<pcl::PointXYZ>());
      downsampled->points.resize(ds_sg->size());
      for (size_t i = 0; i < ds_sg->size(); ++i) {
        const Eigen::Vector4d& pt = ds_sg->point(i);
        downsampled->points[i]    = pcl::PointXYZ(static_cast<float>(pt.x()), static_cast<float>(pt.y()), static_cast<float>(pt.z()));
      }
      downsampled->width    = static_cast<uint32_t>(downsampled->points.size());
      downsampled->height   = 1;
      downsampled->is_dense = true;
      return downsampled;
    }

    /**
     * @brief Fit a local reference plane around the nearest neighbors of a world-frame query point
     * @param p_world Query point in the world frame
     * @param q_out Output centroid of the fitted local plane
     * @param normal_out Output unit normal vector of the fitted local plane
     * @return True if a valid planar neighborhood was found within thresholds, false otherwise
     */
    bool findNearestPlane(const gtsam::Point3& p_world, gtsam::Point3& q_out, gtsam::Vector3& normal_out) const {
      constexpr int kNeighbors = 7;
      std::vector<int> idx(kNeighbors);
      std::vector<float> sq_dist(kNeighbors);
      pcl::PointXYZ search_pt(p_world.x(), p_world.y(), p_world.z());

      if (kdtree_->nearestKSearch(search_pt, kNeighbors, idx, sq_dist) < kNeighbors) return false;
      if (sq_dist[kNeighbors - 1] > cfg_.max_plane_dist * cfg_.max_plane_dist) return false;

      Eigen::Matrix<double, kNeighbors, 3> pts;
      Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
      for (int i = 0; i < kNeighbors; ++i) {
        const auto& pt = local_map_->points[idx[i]];
        pts.row(i) << pt.x, pt.y, pt.z;
        centroid += pts.row(i).transpose();
      }
      centroid /= static_cast<double>(kNeighbors);

      Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
      for (int i = 0; i < kNeighbors; ++i) {
        Eigen::Vector3d d = pts.row(i).transpose() - centroid;
        cov += d * d.transpose();
      }

      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig;
      eig.computeDirect(cov);
      Eigen::Vector3d evals = eig.eigenvalues();
      // Reject 1D collinear ring lines (evals(1) << evals(2)) and non-planar 3D foliage/blobs (evals(0) > 0.1 * evals(1))
      if (evals(2) < 1e-4 || evals(1) < 0.04 * evals(2) || evals(0) > 0.1 * evals(1)) return false;

      Eigen::Vector3d normal = eig.eigenvectors().col(0).normalized();
      for (int i = 0; i < kNeighbors; ++i) {
        if (std::abs(normal.dot(pts.row(i).transpose() - centroid)) > cfg_.plane_fit_thresh) return false;
      }

      q_out      = centroid;
      normal_out = normal;
      return true;
    }
  };

} // namespace simple_slam