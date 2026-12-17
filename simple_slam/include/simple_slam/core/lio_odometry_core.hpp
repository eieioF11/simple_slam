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
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <small_gicp/ann/gaussian_voxelmap.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>

namespace simple_slam {

  using gtsam::symbol_shorthand::B;
  using gtsam::symbol_shorthand::V;
  using gtsam::symbol_shorthand::X;

  enum class FactorType { POINT_TO_PLANE, VGICP };

  struct imu_data_t {
    double timestamp     = 0.0;
    Eigen::Vector3d acc  = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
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

    int max_correspondences  = 400;
    int num_threads          = 4;
    int opt_outer_iterations = 4;
    double max_plane_dist    = 1.0;
    double plane_fit_thresh  = 0.15;
    bool enable_deskew       = true;

    double kf_min_trans          = 0.5;
    double kf_min_rot            = 0.3;
    size_t local_map_window_size = 20;

    double imu_acc_scale  = 1.0;
    double imu_gyro_scale = 1.0;
    double gravity_norm   = 9.81;
    int init_imu_samples  = 50;

    double acc_noise      = 0.15;
    double gyro_noise     = 0.02;
    double acc_bias_rw    = 0.005;
    double gyro_bias_rw   = 0.0005;
    double lidar_pt_sigma = 0.02;
    double vgicp_sigma    = 0.05;

    gtsam::Pose3 T_lidar_imu = gtsam::Pose3();
  };

  struct lio_output_t {
    double stamp = 0.0;
    gtsam::Pose3 pose;
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    pcl::PointCloud<pcl::PointXYZ>::Ptr world_cloud;
    bool is_keyframe  = false;
    bool is_valid     = false;
    bool is_init      = false;
    double imu_dt     = 0.0;
    int corresp_count = 0;
    double init_roll  = 0.0;
    double init_pitch = 0.0;
    double init_acc   = 0.0;
  };

  class PointToPlaneFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
  public:
    PointToPlaneFactor(gtsam::Key pose_key, const gtsam::Point3& source_point, const gtsam::Point3& target_point, const gtsam::Vector3& normal,
                       const gtsam::SharedNoiseModel& noise_model)
        : NoiseModelFactor1<gtsam::Pose3>(noise_model, pose_key), p_(source_point), q_(target_point), n_(normal.normalized()) {}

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
    VGICPFactor(gtsam::Key pose_key, const gtsam::Point3& source_point, const Eigen::Matrix3d& source_cov, const gtsam::Point3& target_mean,
                const Eigen::Matrix3d& target_cov, const gtsam::SharedNoiseModel& noise_model)
        : NoiseModelFactor1<gtsam::Pose3>(noise_model, pose_key), p_(source_point), cov_p_(source_cov), q_(target_mean), cov_q_(target_cov) {}

    gtsam::Vector evaluateError(const gtsam::Pose3& pose, gtsam::Matrix* H = nullptr) const override {
      gtsam::Matrix36 H_pose;
      gtsam::Point3 p_world = pose.transformFrom(p_, H ? &H_pose : nullptr);
      Eigen::Vector3d err   = p_world - q_;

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
    Eigen::Matrix3d cov_p_;
    gtsam::Point3 q_;
    Eigen::Matrix3d cov_q_;
  };

  class LioCore {
  public:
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

      prior_pose_noise_ = gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(6) << 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5).finished());
      prior_vel_noise_  = gtsam::noiseModel::Isotropic::Sigma(3, 0.05);
      prior_bias_noise_ = gtsam::noiseModel::Isotropic::Sigma(6, 1e-3);

      auto base_pt_noise = gtsam::noiseModel::Isotropic::Sigma(1, cfg_.lidar_pt_sigma);
      p2p_robust_noise_  = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(0.1), base_pt_noise);

      auto base_vgicp_noise = gtsam::noiseModel::Isotropic::Sigma(3, cfg_.vgicp_sigma);
      vgicp_robust_noise_   = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.0), base_vgicp_noise);

      if (cfg_.factor_type == FactorType::VGICP) {
        voxelmap_                  = std::make_shared<small_gicp::GaussianVoxelMap>(cfg_.vgicp_voxel_size);
        voxelmap_->lru_horizon     = cfg_.vgicp_lru_horizon;
        voxelmap_->lru_clear_cycle = cfg_.vgicp_lru_clear_cycle;
      }
    }

    void pushImu(const imu_data_t& imu) {
      std::lock_guard<std::mutex> lock(data_mtx_);
      imu_data_t scaled = imu;
      scaled.acc *= cfg_.imu_acc_scale;
      scaled.gyro *= cfg_.imu_gyro_scale;
      imu_buffer_.push_back(scaled);
      if (imu_buffer_.size() > 2000) {
        imu_buffer_.pop_front();
      }
    }

    void pushScan(double stamp, double start_time, double end_time, std::vector<point_with_time_t>&& pts) {
      if (pts.empty()) return;
      std::lock_guard<std::mutex> lock(data_mtx_);
      scan_buffer_.push_back({stamp, start_time, end_time, std::move(pts)});
      if (scan_buffer_.size() > 5) {
        scan_buffer_.pop_front();
      }
    }

    std::vector<lio_output_t> process() {
      std::vector<lio_output_t> outputs;
      std::unique_lock<std::mutex> proc_lock(proc_mtx_, std::try_to_lock);
      if (!proc_lock.owns_lock()) return outputs;

      while (true) {
        buffered_scan_t scan;
        std::vector<imu_data_t> imus_for_preint;
        std::vector<imu_data_t> scan_imus;

        {
          std::lock_guard<std::mutex> lock(data_mtx_);
          if (scan_buffer_.empty() || imu_buffer_.empty()) break;
          if (imu_buffer_.back().timestamp < scan_buffer_.front().end_time) break;

          if (!initialized_) {
            if (static_cast<int>(imu_buffer_.size()) < cfg_.init_imu_samples) break;
            scan = std::move(scan_buffer_.front());
            scan_buffer_.pop_front();

            outputs.push_back(initialize(scan));
            continue;
          }

          scan = std::move(scan_buffer_.front());
          scan_buffer_.pop_front();

          if (has_last_imu_) {
            scan_imus.push_back(last_imu_);
          }

          while (!imu_buffer_.empty()) {
            const auto& imu = imu_buffer_.front();
            if (imu.timestamp > scan.end_time) {
              scan_imus.push_back(imu);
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

        outputs.push_back(processScan(scan, imus_for_preint, scan_imus));
      }
      return outputs;
    }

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
      bool valid = false;
      gtsam::Point3 p_body;
      Eigen::Matrix3d cov_body;
      gtsam::Point3 q_world;
      Eigen::Matrix3d cov_world;
    };

    lio_config_t cfg_;
    gtsam::NavState prev_state_;
    gtsam::imuBias::ConstantBias prev_bias_;
    gtsam::Pose3 last_keyframe_pose_;
    std::shared_ptr<gtsam::PreintegratedCombinedMeasurements> imu_preintegrated_;

    gtsam::SharedNoiseModel prior_pose_noise_, prior_vel_noise_, prior_bias_noise_;
    gtsam::SharedNoiseModel p2p_robust_noise_, vgicp_robust_noise_;

    bool initialized_      = false;
    bool has_last_imu_     = false;
    double last_scan_time_ = -1.0;
    int frame_count_       = 0;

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

    lio_output_t initialize(const buffered_scan_t& scan) {
      Eigen::Vector3d mean_acc  = Eigen::Vector3d::Zero();
      Eigen::Vector3d mean_gyro = Eigen::Vector3d::Zero();
      int count                 = 0;
      for (const auto& imu : imu_buffer_) {
        mean_acc += imu.acc;
        mean_gyro += imu.gyro;
        if (++count >= cfg_.init_imu_samples) break;
      }
      mean_acc /= count;
      mean_gyro /= count;

      Eigen::Matrix3d R_li      = cfg_.T_lidar_imu.rotation().matrix();
      Eigen::Vector3d acc_lidar = R_li * mean_acc;
      double roll               = std::atan2(acc_lidar.y(), acc_lidar.z());
      double pitch              = std::atan2(-acc_lidar.x(), std::sqrt(acc_lidar.y() * acc_lidar.y() + acc_lidar.z() * acc_lidar.z()));
      gtsam::Pose3 init_pose(gtsam::Rot3::Ypr(0.0, pitch, roll), gtsam::Point3(0, 0, 0));

      Eigen::Vector3d g_expected_imu = R_li.transpose() * (init_pose.rotation().matrix().transpose() * Eigen::Vector3d(0, 0, cfg_.gravity_norm));
      Eigen::Vector3d init_acc_bias  = mean_acc - g_expected_imu;

      prev_state_         = gtsam::NavState(init_pose, gtsam::Vector3::Zero());
      prev_bias_          = gtsam::imuBias::ConstantBias(init_acc_bias, mean_gyro);
      last_keyframe_pose_ = init_pose;
      imu_preintegrated_->resetIntegrationAndSetBias(prev_bias_);

      while (!imu_buffer_.empty() && imu_buffer_.front().timestamp <= scan.end_time) {
        last_imu_     = imu_buffer_.front();
        has_last_imu_ = true;
        imu_buffer_.pop_front();
      }
      last_scan_time_ = scan.end_time;

      auto init_cloud = deskewAndDownsample(scan.pts, scan.start_time, {});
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
      out.stamp       = scan.stamp;
      out.pose        = init_pose;
      out.world_cloud = world_cloud;
      out.is_keyframe = true;
      out.is_valid    = true;
      out.is_init     = true;
      out.init_roll   = roll;
      out.init_pitch  = pitch;
      out.init_acc    = mean_acc.norm();
      return out;
    }

    lio_output_t processScan(const buffered_scan_t& scan, const std::vector<imu_data_t>& imus_for_preint, const std::vector<imu_data_t>& scan_imus) {
      double prev_t = last_scan_time_;
      for (const auto& imu : imus_for_preint) {
        double dt = imu.timestamp - prev_t;
        if (dt > 0.0 && dt < 0.2) {
          imu_preintegrated_->integrateMeasurement(imu.acc, imu.gyro, dt);
        }
        if (imu.timestamp > prev_t) prev_t = imu.timestamp;
      }
      if (has_last_imu_ && scan.end_time > prev_t && (scan.end_time - prev_t) < 0.1) {
        double dt = scan.end_time - prev_t;
        imu_preintegrated_->integrateMeasurement(last_imu_.acc, last_imu_.gyro, dt);
        prev_t = scan.end_time;
      }
      last_scan_time_ = prev_t;

      auto scan_cloud = deskewAndDownsample(scan.pts, scan.start_time, scan_imus);

      std::shared_ptr<small_gicp::PointCloud> scan_sg;
      std::vector<size_t> opt_indices;
      size_t step = std::max<size_t>(1, scan_cloud->size() / static_cast<size_t>(cfg_.max_correspondences));
      opt_indices.reserve(std::min<size_t>(scan_cloud->size(), static_cast<size_t>(cfg_.max_correspondences)));
      for (size_t i = 0; i < scan_cloud->size(); i += step) {
        opt_indices.push_back(i);
      }

      if (cfg_.factor_type == FactorType::VGICP) {
        scan_sg = toSmallGicpCloud(scan_cloud);
      }

      gtsam::NavState cur_state             = imu_preintegrated_->predict(prev_state_, prev_bias_);
      gtsam::imuBias::ConstantBias cur_bias = prev_bias_;
      double imu_dt                         = imu_preintegrated_->deltaTij();
      bool imu_ok                           = (imu_dt > 1e-4);
      int valid_corresp_count               = 0;

      for (int iter = 0; iter < cfg_.opt_outer_iterations; ++iter) {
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
                corresps[i].valid     = true;
                corresps[i].p_body    = p_b;
                corresps[i].cov_body  = scan_sg->cov(idx).block<3, 3>(0, 0);
                corresps[i].q_world   = small_gicp::traits::point(*voxelmap_, k_index).head<3>();
                corresps[i].cov_world = small_gicp::traits::cov(*voxelmap_, k_index).block<3, 3>(0, 0);
              }
            }
          }

          for (const auto& c : corresps) {
            if (c.valid) {
              graph.add(VGICPFactor(X(1), c.p_body, c.cov_body, c.q_world, c.cov_world, vgicp_robust_noise_));
              valid_corresp_count++;
            }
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

          for (const auto& c : corresps) {
            if (c.valid) {
              graph.add(PointToPlaneFactor(X(1), c.p_body, c.q_world, c.normal, p2p_robust_noise_));
              valid_corresp_count++;
            }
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

      bool match_success = (valid_corresp_count >= 20);

      pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud(new pcl::PointCloud<pcl::PointXYZ>());
      pcl::transformPointCloud(*scan_cloud, *aligned_cloud, cur_state.pose().matrix().cast<float>());

      gtsam::Pose3 kf_delta = last_keyframe_pose_.between(cur_state.pose());
      bool is_keyframe      = (kf_delta.translation().norm() > cfg_.kf_min_trans || kf_delta.rotation().axisAngle().second > cfg_.kf_min_rot);

      if (frame_count_ <= 5) {
        if (cfg_.factor_type == FactorType::VGICP) {
          updateVoxelMap(scan_sg, cur_state.pose());
        } else {
          updateLocalMap(aligned_cloud);
        }
      } else if (is_keyframe) {
        if (match_success) {
          if (cfg_.factor_type == FactorType::VGICP) {
            updateVoxelMap(scan_sg, cur_state.pose());
          } else {
            updateLocalMap(aligned_cloud);
          }
        }
        last_keyframe_pose_ = cur_state.pose();
      }

      lio_output_t out;
      out.stamp         = scan.stamp;
      out.pose          = cur_state.pose();
      out.velocity      = cur_state.v();
      out.world_cloud   = aligned_cloud;
      out.is_keyframe   = is_keyframe;
      out.is_valid      = match_success;
      out.imu_dt        = imu_dt;
      out.corresp_count = valid_corresp_count;
      return out;
    }

    std::shared_ptr<small_gicp::PointCloud> toSmallGicpCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) const {
      auto sg = std::make_shared<small_gicp::PointCloud>();
      sg->resize(cloud->size());
      for (size_t i = 0; i < cloud->size(); ++i) {
        const auto& pt = cloud->points[i];
        sg->point(i)   = Eigen::Vector4d(pt.x, pt.y, pt.z, 1.0);
      }
      small_gicp::estimate_covariances_omp(*sg, cfg_.vgicp_num_neighbors, cfg_.num_threads);
      return sg;
    }

    void updateVoxelMap(const std::shared_ptr<small_gicp::PointCloud>& scan_sg, const gtsam::Pose3& pose) {
      std::lock_guard<std::mutex> lock(map_mtx_);
      Eigen::Isometry3d T(pose.matrix());
      voxelmap_->insert(*scan_sg, T);
    }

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

    pcl::PointCloud<pcl::PointXYZ>::Ptr deskewAndDownsample(const std::vector<point_with_time_t>& raw_pts, double scan_start_time,
                                                            const std::vector<imu_data_t>& scan_imus) const {
      pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>());
      cloud->points.resize(raw_pts.size());

      std::vector<double> imu_times;
      std::vector<Eigen::Quaterniond> imu_rots;
      Eigen::Matrix3d R_li = cfg_.T_lidar_imu.rotation().matrix();
      Eigen::Vector3d bg   = prev_bias_.gyroscope();

      if (cfg_.enable_deskew && scan_imus.size() >= 2) {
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

      Eigen::Quaterniond q_end_inv = imu_rots.empty() ? Eigen::Quaterniond::Identity() : imu_rots.back().inverse();

#pragma omp parallel for num_threads(cfg_.num_threads)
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
      vg.setLeafSize(cfg_.voxel_size, cfg_.voxel_size, cfg_.voxel_size);
      vg.setInputCloud(cloud);
      vg.filter(*downsampled);

      return downsampled;
    }

    bool findNearestPlane(const gtsam::Point3& p_world, gtsam::Point3& q_out, gtsam::Vector3& normal_out) const {
      pcl::PointXYZ search_pt(p_world.x(), p_world.y(), p_world.z());
      std::vector<int> idx(5);
      std::vector<float> sq_dist(5);

      if (kdtree_->nearestKSearch(search_pt, 5, idx, sq_dist) < 5) return false;
      if (sq_dist[4] > cfg_.max_plane_dist * cfg_.max_plane_dist) return false;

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
        if (std::abs(normal.dot(pts.row(i).transpose() - centroid)) > cfg_.plane_fit_thresh) return false;
      }

      q_out      = centroid;
      normal_out = normal;
      return true;
    }
  };

} // namespace simple_slam