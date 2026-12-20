#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "simple_slam/core/types_2d.hpp"

namespace simple_slam {

  struct scan_matcher_config_t {
    // 2D scan preprocessing
    double voxel_grid_size   = 0.05;
    double ror_radius        = 0.15;
    int ror_min_neighbors    = 2;
    double min_range         = 0.15;
    double max_range         = 20.0;

    // IMU settings (optional: falls back cleanly to scan-only if IMU is absent/stale)
    bool use_imu                   = true;
    bool enable_deskew             = true;
    bool auto_calibrate_gyro_bias  = true;
    int init_imu_samples           = 50;
    double imu_gyro_scale          = 1.0;
    double imu_timeout_sec         = 0.5;
    double max_imu_yaw_rate        = 6.0; // rad/s sanity clamp
    Eigen::Matrix3d R_base_imu     = Eigen::Matrix3d::Identity();

    // Keyframe & local map
    double kf_min_trans          = 0.20;
    double kf_min_rot            = 0.15;
    size_t local_map_window_size = 15;
    double local_map_voxel_size  = 0.05;

    // Stop velocity threshold (suppresses stationary jitter)
    double stop_velocity_trans = 0.015;
    double stop_velocity_rot   = 0.01;

    // 2D Point-to-Line ICP settings
    int icp_max_iterations        = 25;
    double icp_max_corr_dist      = 0.50;
    double icp_trans_epsilon      = 1e-4;
    double icp_rot_epsilon        = 1e-4;
    double icp_huber_delta        = 0.15;
    double icp_lm_damping         = 1e-3;
    double icp_max_line_seg_dist  = 0.35;
    bool icp_use_point_to_line    = true;
    int icp_min_correspondences   = 12;

    // Optional coarse correlative fallback when ICP has poor fit
    bool enable_correlative_fallback = true;
    double fallback_rmse_thresh      = 0.18;
    double max_valid_rmse            = 0.35;
    double min_valid_inlier_ratio    = 0.30;
  };

  struct scan_matcher_result_t {
    bool success            = false;
    bool is_init            = false;
    bool is_keyframe        = false;
    bool is_valid           = true;
    bool used_imu           = false;
    bool used_fallback      = false;
    int keyframe_id         = -1;
    double rmse             = 0.0;
    double inlier_ratio     = 0.0;
    int inlier_count        = 0;
    double imu_delta_yaw    = 0.0;
    Pose2D pose             = Pose2D::identity();
    PointCloud2D world_cloud; // aligned scan in odom frame
  };

  class ScanMatcherCore {
  public:
    explicit ScanMatcherCore(const scan_matcher_config_t& config = scan_matcher_config_t()) : cfg_(config) {}

    void pushImu(const ImuData2D& imu) {
      if (!cfg_.use_imu) return;
      std::lock_guard<std::mutex> lock(imu_mtx_);

      // Rotate raw IMU gyro into base_link frame and extract Z angular velocity
      Eigen::Vector3d gyro_base = cfg_.R_base_imu * (imu.gyro * cfg_.imu_gyro_scale);
      double gz                 = gyro_base.z();
      if (!std::isfinite(gz) || std::abs(gz) > cfg_.max_imu_yaw_rate) return;

      // Online stationary bias estimation during initial samples (non-blocking)
      if (cfg_.auto_calibrate_gyro_bias && !bias_calibrated_) {
        if (std::abs(gz) < 0.15) {
          bias_sum_ += gz;
          ++bias_count_;
          gyro_bias_z_ = bias_sum_ / static_cast<double>(bias_count_);
          if (bias_count_ >= std::max(1, cfg_.init_imu_samples)) {
            bias_calibrated_ = true;
          }
        } else if (bias_count_ > 0) {
          // Robot already moving — lock current average bias
          bias_calibrated_ = true;
        }
      }

      imu_buffer_.push_back({imu.timestamp, gz});
      // Keep last 5 seconds of IMU samples (bounded memory for Pi 4)
      while (imu_buffer_.size() > 2000 || (!imu_buffer_.empty() && imu.timestamp - imu_buffer_.front().first > 5.0)) {
        imu_buffer_.pop_front();
      }
    }

    double getGyroBiasZ() const {
      std::lock_guard<std::mutex> lock(imu_mtx_);
      return gyro_bias_z_;
    }

    bool isGyroBiasCalibrated() const {
      std::lock_guard<std::mutex> lock(imu_mtx_);
      return bias_calibrated_;
    }

    scan_matcher_result_t processScan(double scan_stamp, const std::vector<ScanPoint2D>& raw_scan) {
      scan_matcher_result_t res;
      if (raw_scan.empty()) return res;

      // 1. Check IMU availability and integrate yaw delta since previous scan
      double imu_dyaw = 0.0;
      bool has_imu    = false;
      double dt_scan  = (initialized_ && scan_stamp > prev_scan_stamp_) ? (scan_stamp - prev_scan_stamp_) : 0.0;
      if (dt_scan > 1.0) dt_scan = 0.0;

      if (cfg_.use_imu && initialized_ && dt_scan > 1e-4) {
        has_imu = integrateImuYaw(prev_scan_stamp_, scan_stamp, imu_dyaw);
      }

      // 2. Deskew scan using IMU angular rate (and previous linear velocity if available)
      PointCloud2D scan_pts;
      scan_pts.reserve(raw_scan.size());
      const double min_r2 = cfg_.min_range * cfg_.min_range;
      const double max_r2 = cfg_.max_range * cfg_.max_range;

      // Estimate body-frame linear velocity from previous step for translational deskew
      double vx_body = 0.0;
      double vy_body = 0.0;
      double omega   = 0.0;
      if (initialized_ && prev_dt_ > 1e-3 && prev_dt_ < 0.5) {
        vx_body = prev_delta_.x / prev_dt_;
        vy_body = prev_delta_.y / prev_dt_;
        omega   = prev_delta_.theta / prev_dt_;
      }

      for (const auto& sp : raw_scan) {
        if (!std::isfinite(sp.x) || !std::isfinite(sp.y)) continue;
        const double r2 = static_cast<double>(sp.x) * sp.x + static_cast<double>(sp.y) * sp.y;
        if (r2 < min_r2 || r2 > max_r2) continue;

        float px = sp.x;
        float py = sp.y;
        if (cfg_.enable_deskew && std::abs(sp.rel_time) > 1e-6f && std::abs(sp.rel_time) < 0.5f) {
          double ray_dyaw = 0.0;
          bool ray_imu    = false;
          if (cfg_.use_imu) {
            ray_imu = integrateImuYaw(scan_stamp, scan_stamp + static_cast<double>(sp.rel_time), ray_dyaw);
          }
          if (!ray_imu) {
            ray_dyaw = omega * static_cast<double>(sp.rel_time);
          }
          const float c = static_cast<float>(std::cos(ray_dyaw));
          const float s = static_cast<float>(std::sin(ray_dyaw));
          const float tx = static_cast<float>(vx_body * static_cast<double>(sp.rel_time));
          const float ty = static_cast<float>(vy_body * static_cast<double>(sp.rel_time));
          const float dx = c * px - s * py + tx;
          const float dy = s * px + c * py + ty;
          px = dx;
          py = dy;
        }
        scan_pts.emplace_back(px, py);
      }

      if (scan_pts.empty()) return res;

      // 3. Downsample + outlier filter
      PointCloud2D filtered = voxelDownsample2D(scan_pts, static_cast<float>(cfg_.voxel_grid_size));
      if (cfg_.ror_radius > 1e-4 && cfg_.ror_min_neighbors > 0 && filtered.size() > 20) {
        PointCloud2D ror = radiusOutlierFilter2D(filtered, static_cast<float>(cfg_.ror_radius), cfg_.ror_min_neighbors);
        if (ror.size() >= static_cast<size_t>(cfg_.icp_min_correspondences)) {
          filtered = std::move(ror);
        }
      }
      if (filtered.size() < static_cast<size_t>(std::max(3, cfg_.icp_min_correspondences / 2))) {
        return res;
      }

      // 4. First frame initialization
      if (!initialized_) {
        cur_pose_        = Pose2D::identity();
        last_kf_pose_    = cur_pose_;
        prev_delta_      = Pose2D::identity();
        prev_scan_stamp_ = scan_stamp;
        prev_dt_         = 0.0;
        initialized_     = true;

        PointCloud2D world_cloud = transformCloud2D(filtered, cur_pose_);
        pushKeyframeToLocalMap(world_cloud);

        res.success      = true;
        res.is_init      = true;
        res.is_keyframe  = true;
        res.is_valid     = true;
        res.keyframe_id  = next_kf_id_++;
        res.rmse         = 0.0;
        res.inlier_ratio = 1.0;
        res.inlier_count = static_cast<int>(filtered.size());
        res.pose         = cur_pose_;
        res.world_cloud  = std::move(world_cloud);
        return res;
      }

      // 5. Build initial pose guess (IMU yaw + constant-velocity translation)
      Pose2D pred_delta = Pose2D::identity();
      if (dt_scan > 1e-4 && prev_dt_ > 1e-4) {
        const double ratio = std::clamp(dt_scan / prev_dt_, 0.0, 2.0);
        pred_delta.x       = prev_delta_.x * ratio;
        pred_delta.y       = prev_delta_.y * ratio;
        pred_delta.theta   = has_imu ? imu_dyaw : normalizeAngle(prev_delta_.theta * ratio);
      } else if (has_imu) {
        pred_delta.theta = imu_dyaw;
      }
      Pose2D init_pose = cur_pose_.compose(pred_delta);

      // 6. Match scan against cached local map grid using 2D PL-ICP
      Icp2DConfig icp_cfg;
      icp_cfg.max_iterations      = cfg_.icp_max_iterations;
      icp_cfg.max_corr_dist       = cfg_.icp_max_corr_dist;
      icp_cfg.trans_epsilon       = cfg_.icp_trans_epsilon;
      icp_cfg.rot_epsilon         = cfg_.icp_rot_epsilon;
      icp_cfg.huber_delta         = cfg_.icp_huber_delta;
      icp_cfg.lm_damping          = cfg_.icp_lm_damping;
      icp_cfg.max_line_seg_dist   = cfg_.icp_max_line_seg_dist;
      icp_cfg.use_point_to_line   = cfg_.icp_use_point_to_line;
      icp_cfg.min_correspondences = cfg_.icp_min_correspondences;

      Icp2DResult icp_res = alignPointToLineICP2D(filtered, local_map_grid_, init_pose, icp_cfg);

      // Optional coarse correlative fallback if fast motion/slip caused poor ICP convergence
      bool used_fallback = false;
      if (cfg_.enable_correlative_fallback &&
          (!icp_res.converged || icp_res.rmse > cfg_.fallback_rmse_thresh || icp_res.inlier_ratio < cfg_.min_valid_inlier_ratio)) {
        Correlative2DConfig corr_cfg;
        corr_cfg.grid_resolution   = std::max(0.08, cfg_.local_map_voxel_size * 1.5);
        corr_cfg.search_xy         = 0.8;
        corr_cfg.search_yaw        = has_imu ? 0.25 : 0.60;
        corr_cfg.yaw_step          = 0.05;
        corr_cfg.xy_step           = 0.10;
        corr_cfg.blur_radius_cells = 2;

        Correlative2DResult corr_res = correlativeSearch2D(filtered, local_map_grid_.points(), init_pose, corr_cfg);
        if (corr_res.valid) {
          Icp2DResult retry = alignPointToLineICP2D(filtered, local_map_grid_, corr_res.best_pose, icp_cfg);
          if (retry.inlier_count > 0 && (retry.rmse < icp_res.rmse || !icp_res.converged)) {
            icp_res       = retry;
            used_fallback = true;
          }
        }
      }

      const bool icp_good = icp_res.converged && std::isfinite(icp_res.rmse) && icp_res.rmse <= cfg_.max_valid_rmse &&
                            icp_res.inlier_ratio >= cfg_.min_valid_inlier_ratio;

      Pose2D matched_pose = icp_good ? icp_res.pose : init_pose;
      Pose2D step_delta   = cur_pose_.between(matched_pose);

      // 7. Stop-velocity suppression
      const double step_trans = std::hypot(step_delta.x, step_delta.y);
      const double step_rot   = std::abs(step_delta.theta);
      if (step_trans < cfg_.stop_velocity_trans && step_rot < cfg_.stop_velocity_rot) {
        matched_pose = cur_pose_;
        step_delta   = Pose2D::identity();
      }

      cur_pose_        = matched_pose;
      prev_delta_      = step_delta;
      prev_dt_         = dt_scan;
      prev_scan_stamp_ = scan_stamp;

      PointCloud2D world_cloud = transformCloud2D(filtered, cur_pose_);

      // 8. Keyframe decision
      Pose2D kf_delta       = last_kf_pose_.between(cur_pose_);
      const double kf_trans = std::hypot(kf_delta.x, kf_delta.y);
      const double kf_rot   = std::abs(kf_delta.theta);
      bool is_kf            = (kf_trans >= cfg_.kf_min_trans || kf_rot >= cfg_.kf_min_rot);

      if (is_kf) {
        last_kf_pose_ = cur_pose_;
        pushKeyframeToLocalMap(world_cloud);
        res.keyframe_id = next_kf_id_++;
      }

      res.success       = true;
      res.is_init       = false;
      res.is_keyframe   = is_kf;
      res.is_valid      = icp_good;
      res.used_imu      = has_imu;
      res.used_fallback = used_fallback;
      res.rmse          = std::isfinite(icp_res.rmse) ? icp_res.rmse : 999.0;
      res.inlier_ratio  = icp_res.inlier_ratio;
      res.inlier_count  = icp_res.inlier_count;
      res.imu_delta_yaw = imu_dyaw;
      res.pose          = cur_pose_;
      res.world_cloud   = std::move(world_cloud);
      return res;
    }

    PointCloud2D getLocalMap() const {
      std::lock_guard<std::mutex> lock(map_mtx_);
      return local_map_cloud_;
    }

  private:
    scan_matcher_config_t cfg_;

    bool initialized_       = false;
    Pose2D cur_pose_        = Pose2D::identity();
    Pose2D last_kf_pose_    = Pose2D::identity();
    Pose2D prev_delta_      = Pose2D::identity();
    double prev_scan_stamp_ = 0.0;
    double prev_dt_         = 0.0;
    int next_kf_id_         = 0;

    // Sliding window local map + cached spatial hash grid
    std::deque<PointCloud2D> local_map_window_;
    mutable std::mutex map_mtx_;
    PointCloud2D local_map_cloud_;
    SpatialHashGrid2D local_map_grid_;

    // IMU gyro buffer (timestamp, gyro_z in base_link frame)
    mutable std::mutex imu_mtx_;
    std::deque<std::pair<double, double>> imu_buffer_;
    double gyro_bias_z_   = 0.0;
    double bias_sum_      = 0.0;
    int bias_count_       = 0;
    bool bias_calibrated_ = false;

    void pushKeyframeToLocalMap(const PointCloud2D& world_cloud) {
      local_map_window_.push_back(world_cloud);
      while (local_map_window_.size() > std::max<size_t>(1, cfg_.local_map_window_size)) {
        local_map_window_.pop_front();
      }

      PointCloud2D merged;
      size_t total = 0;
      for (const auto& c : local_map_window_) total += c.size();
      merged.reserve(total);
      for (const auto& c : local_map_window_) {
        merged.insert(merged.end(), c.begin(), c.end());
      }

      PointCloud2D vox = voxelDownsample2D(merged, static_cast<float>(cfg_.local_map_voxel_size));
      const float cell = static_cast<float>(std::max(0.15, cfg_.icp_max_corr_dist * 0.5));
      local_map_grid_.build(vox, cell);

      std::lock_guard<std::mutex> lock(map_mtx_);
      local_map_cloud_ = std::move(vox);
    }

    // Trapezoidal integration of gyro_z over [t0, t1] (works for t1 >= t0 or t1 < t0)
    bool integrateImuYaw(double t0, double t1, double& out_dyaw) const {
      out_dyaw = 0.0;
      std::lock_guard<std::mutex> lock(imu_mtx_);
      if (imu_buffer_.size() < 2) return false;

      const double sign = (t1 >= t0) ? 1.0 : -1.0;
      const double ta   = std::min(t0, t1);
      const double tb   = std::max(t0, t1);
      if (tb - ta < 1e-6) return true;

      // Ensure IMU covers the requested window within timeout tolerance
      if (imu_buffer_.back().first + cfg_.imu_timeout_sec < ta || imu_buffer_.front().first - cfg_.imu_timeout_sec > tb) {
        return false;
      }

      auto sample_gz = [&](double t) -> double {
        if (t <= imu_buffer_.front().first) return imu_buffer_.front().second - gyro_bias_z_;
        if (t >= imu_buffer_.back().first) return imu_buffer_.back().second - gyro_bias_z_;
        auto it = std::lower_bound(imu_buffer_.begin(), imu_buffer_.end(), t,
                                   [](const std::pair<double, double>& a, double val) { return a.first < val; });
        if (it == imu_buffer_.begin()) return it->second - gyro_bias_z_;
        auto prev      = std::prev(it);
        const double d = it->first - prev->first;
        const double u = (d > 1e-9) ? ((t - prev->first) / d) : 0.0;
        return (prev->second * (1.0 - u) + it->second * u) - gyro_bias_z_;
      };

      double sum    = 0.0;
      double cur_t  = ta;
      double cur_gz = sample_gz(ta);

      auto it = std::upper_bound(imu_buffer_.begin(), imu_buffer_.end(), ta,
                                 [](double val, const std::pair<double, double>& a) { return val < a.first; });
      for (; it != imu_buffer_.end() && it->first < tb; ++it) {
        const double next_t  = it->first;
        const double next_gz = it->second - gyro_bias_z_;
        const double dt      = next_t - cur_t;
        if (dt > 0.0 && dt < cfg_.imu_timeout_sec) {
          sum += 0.5 * (cur_gz + next_gz) * dt;
        }
        cur_t  = next_t;
        cur_gz = next_gz;
      }

      const double end_gz = sample_gz(tb);
      const double rem_dt = tb - cur_t;
      if (rem_dt > 0.0 && rem_dt < cfg_.imu_timeout_sec) {
        sum += 0.5 * (cur_gz + end_gz) * rem_dt;
      }

      out_dyaw = normalizeAngle(sign * sum);
      return true;
    }
  };

} // namespace simple_slam
