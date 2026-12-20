#pragma once

#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>

#include <Eigen/Dense>

#include "simple_slam/core/types_2d.hpp"

namespace simple_slam {

  enum class LoopClosureStatus { NONE, DETECTED, REJECTED_SCORE };

  struct loop_closure_config_t {
    double search_radius        = 3.0;  // [m]
    int skip_recent_frames      = 25;   // exclude recent keyframes
    int min_loop_interval       = 15;   // minimum frames between accepted loops
    double fitness_score_thresh = 0.15; // [m] max inlier RMSE
    double min_inlier_ratio     = 0.45; // minimum fraction of inlier points
    double voxel_size           = 0.05; // [m]

    int target_submap_radius = 4; // +/- keyframes around loop candidate
    int source_submap_past   = 2; // past keyframes merged into source submap

    // Coarse 2D correlative search
    bool enable_coarse_search = true;
    double coarse_grid_res    = 0.10;
    double coarse_search_xy   = 1.5;
    double coarse_search_yaw  = 0.60; // +/- rad (~35 deg)
    double coarse_xy_step     = 0.15;
    double coarse_yaw_step    = 0.087; // ~5 deg
    double min_coarse_score   = 0.30;

    // Fine 2D PL-ICP verification
    int icp_max_iterations = 30;
    double fine_max_corr   = 0.60;
    double inlier_dist     = 0.25;
  };

  struct loop_keyframe_t {
    int id      = -1;
    Pose2D pose = Pose2D::identity();
    PointCloud2D cloud; // points in odom frame (as published by scan_matcher)
  };

  struct loop_closure_result_t {
    LoopClosureStatus status = LoopClosureStatus::NONE;
    int target_id            = -1;
    int current_id           = -1;
    double inlier_rmse       = 0.0;
    double inlier_ratio      = 0.0;
    double coarse_score      = 0.0;
    Pose2D relative_pose     = Pose2D::identity(); // T_target^-1 * T_current_aligned
  };

  class LoopClosureCore {
  public:
    explicit LoopClosureCore(const loop_closure_config_t& config = loop_closure_config_t()) : cfg_(config) {}

    loop_closure_result_t addKeyframeAndDetect(int kf_id, const Pose2D& pose, const PointCloud2D& cloud) {
      loop_closure_result_t result;
      if (cloud.empty()) return result;

      PointCloud2D downsampled = voxelDownsample2D(cloud, static_cast<float>(cfg_.voxel_size));
      if (downsampled.empty()) return result;

      loop_keyframe_t kf;
      kf.id    = kf_id;
      kf.pose  = pose;
      kf.cloud = std::move(downsampled);

      std::lock_guard<std::mutex> lock(mtx_);
      keyframes_.push_back(std::move(kf));

      if (keyframes_.size() <= static_cast<size_t>(cfg_.skip_recent_frames)) {
        return result;
      }

      const auto& current_kf = keyframes_.back();
      if (last_loop_kf_id_ >= 0 && (current_kf.id - last_loop_kf_id_) < cfg_.min_loop_interval) {
        return result;
      }

      int best_idx    = -1;
      double min_dist = cfg_.search_radius;
      const size_t search_end = keyframes_.size() - static_cast<size_t>(cfg_.skip_recent_frames);

      for (size_t i = 0; i < search_end; ++i) {
        const double d = std::hypot(current_kf.pose.x - keyframes_[i].pose.x, current_kf.pose.y - keyframes_[i].pose.y);
        if (d < min_dist) {
          min_dist = d;
          best_idx = static_cast<int>(i);
        }
      }

      if (best_idx >= 0) {
        result = verifyLoopClosureLocked(static_cast<size_t>(best_idx), keyframes_.size() - 1);
      }
      return result;
    }

  private:
    loop_closure_config_t cfg_;
    std::mutex mtx_;
    std::vector<loop_keyframe_t> keyframes_;
    int last_loop_kf_id_ = -10000;

    loop_closure_result_t verifyLoopClosureLocked(size_t target_idx, size_t current_idx) {
      loop_closure_result_t result;
      const auto& target_kf  = keyframes_[target_idx];
      const auto& current_kf = keyframes_[current_idx];

      result.target_id  = target_kf.id;
      result.current_id = current_kf.id;

      // Build target submap in target_kf's local frame (so coordinates are small & well-conditioned)
      const Pose2D target_inv = target_kf.pose.inverse();
      PointCloud2D target_submap;
      const size_t t_beg = (target_idx > static_cast<size_t>(cfg_.target_submap_radius))
                               ? (target_idx - static_cast<size_t>(cfg_.target_submap_radius))
                               : 0;
      const size_t t_end = std::min(keyframes_.size(), target_idx + static_cast<size_t>(cfg_.target_submap_radius) + 1);
      for (size_t i = t_beg; i < t_end; ++i) {
        PointCloud2D local_pts = transformCloud2D(keyframes_[i].cloud, target_inv);
        target_submap.insert(target_submap.end(), local_pts.begin(), local_pts.end());
      }
      target_submap = voxelDownsample2D(target_submap, static_cast<float>(cfg_.voxel_size));

      // Build source submap in current_kf's local frame
      const Pose2D current_inv = current_kf.pose.inverse();
      PointCloud2D source_submap;
      const size_t s_beg = (current_idx > static_cast<size_t>(cfg_.source_submap_past))
                               ? (current_idx - static_cast<size_t>(cfg_.source_submap_past))
                               : 0;
      for (size_t i = s_beg; i <= current_idx; ++i) {
        PointCloud2D local_pts = transformCloud2D(keyframes_[i].cloud, current_inv);
        source_submap.insert(source_submap.end(), local_pts.begin(), local_pts.end());
      }
      source_submap = voxelDownsample2D(source_submap, static_cast<float>(cfg_.voxel_size));

      if (target_submap.size() < 20 || source_submap.size() < 15) {
        return result;
      }

      // Initial relative pose estimate: T_target^-1 * T_current
      Pose2D init_rel = target_kf.pose.between(current_kf.pose);

      // Step 1: Coarse 2D correlative search
      Pose2D coarse_rel = init_rel;
      if (cfg_.enable_coarse_search) {
        Correlative2DConfig c_cfg;
        c_cfg.grid_resolution   = cfg_.coarse_grid_res;
        c_cfg.search_xy         = cfg_.coarse_search_xy;
        c_cfg.search_yaw        = cfg_.coarse_search_yaw;
        c_cfg.xy_step           = cfg_.coarse_xy_step;
        c_cfg.yaw_step          = cfg_.coarse_yaw_step;
        c_cfg.blur_radius_cells = 2;

        Correlative2DResult c_res = correlativeSearch2D(source_submap, target_submap, init_rel, c_cfg);
        result.coarse_score       = c_res.score;
        if (!c_res.valid || c_res.score < cfg_.min_coarse_score) {
          result.status = LoopClosureStatus::REJECTED_SCORE;
          return result;
        }
        coarse_rel = c_res.best_pose;
      }

      // Step 2: Fine 2D Point-to-Line ICP alignment
      SpatialHashGrid2D target_grid;
      target_grid.build(target_submap, static_cast<float>(std::max(0.15, cfg_.fine_max_corr * 0.5)));

      Icp2DConfig icp_cfg;
      icp_cfg.max_iterations      = cfg_.icp_max_iterations;
      icp_cfg.max_corr_dist       = cfg_.fine_max_corr;
      icp_cfg.huber_delta         = 0.15;
      icp_cfg.use_point_to_line   = true;
      icp_cfg.min_correspondences = 15;

      Icp2DResult icp_res = alignPointToLineICP2D(source_submap, target_grid, coarse_rel, icp_cfg);

      // Step 3: Strict inlier evaluation using inlier_dist
      PointCloud2D aligned_src = transformCloud2D(source_submap, icp_res.pose);
      const float inlier_d     = static_cast<float>(cfg_.inlier_dist);
      double sum_d2            = 0.0;
      int inlier_cnt           = 0;
      for (const auto& p : aligned_src) {
        float d2 = 0.0f;
        if (target_grid.findNearest(p, inlier_d, d2)) {
          sum_d2 += static_cast<double>(d2);
          ++inlier_cnt;
        }
      }

      const double inlier_ratio = static_cast<double>(inlier_cnt) / static_cast<double>(aligned_src.size());
      const double inlier_rmse  = (inlier_cnt > 0) ? std::sqrt(sum_d2 / static_cast<double>(inlier_cnt)) : 999.0;

      result.inlier_rmse   = inlier_rmse;
      result.inlier_ratio  = inlier_ratio;
      result.relative_pose = icp_res.pose;

      if (inlier_cnt >= 15 && inlier_ratio >= cfg_.min_inlier_ratio && inlier_rmse <= cfg_.fitness_score_thresh) {
        result.status    = LoopClosureStatus::DETECTED;
        last_loop_kf_id_ = current_kf.id;
      } else {
        result.status = LoopClosureStatus::REJECTED_SCORE;
      }
      return result;
    }
  };

} // namespace simple_slam
