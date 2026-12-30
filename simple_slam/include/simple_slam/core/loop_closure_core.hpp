#pragma once

#include <algorithm>
#include <cmath>
#include <iterator>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>

#ifndef USE_SMALL_GICP
#define USE_SMALL_GICP
#endif
#include <small_gicp/pcl/pcl_registration.hpp>

namespace simple_slam {

  enum class LoopClosureStatus {
    NONE,
    DETECTED,
    REJECTED_SCORE,
    REJECTED_Z
  };

  struct loop_closure_config_t {
    double search_radius        = 15.0;
    int skip_recent_frames      = 50;
    double fitness_score_thresh = 0.65;
    double voxel_size           = 0.3;

    int gicp_max_iterations         = 50;
    int sgicp_num_threads           = 4;
    int sgicp_correspondence_random = 20;
    double sgicp_voxel_resolution   = 1.0;
    std::string sgicp_reg_type      = "GICP";

    int min_loop_interval        = 20;
    int reject_cooldown_frames   = 3;
    int target_submap_radius     = 5;
    int source_submap_past       = 2;
    double fine_max_corr_dist    = 2.0;
    double inlier_dist_thresh    = 1.0;
    double min_inlier_ratio      = 0.30;
    int min_inlier_count         = 30;
    double max_z_diff            = 3.0;
  };

  struct loop_keyframe_t {
    int id                   = -1;
    Eigen::Matrix4d raw_pose = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d opt_pose = Eigen::Matrix4d::Identity();
    pcl::PointCloud<pcl::PointXYZ>::Ptr local_cloud; // Points in keyframe local frame
  };

  struct loop_closure_result_t {
    LoopClosureStatus status      = LoopClosureStatus::NONE;
    int target_id                 = -1;
    int current_id                = -1;
    double inlier_rmse            = 0.0;
    double inlier_ratio           = 0.0;
    Eigen::Matrix4d relative_pose = Eigen::Matrix4d::Identity();
  };

  class LoopClosureCore {
  public:
    /**
     * @brief Construct the loop closure detector with the given configuration
     * @param config Loop closure detection and verification parameters
     */
    explicit LoopClosureCore(const loop_closure_config_t& config = loop_closure_config_t()) : cfg_(config) {}

    /**
     * @brief Update stored keyframe poses with the latest optimized trajectory from PoseGraphOptimizer
     * @param optimized_poses List of (keyframe ID, optimized world pose) pairs
     */
    void updateOptimizedPoses(const std::vector<std::pair<int, Eigen::Matrix4d>>& optimized_poses) {
      if (optimized_poses.empty()) return;
      std::lock_guard<std::mutex> lock(mtx_);
      int latest_matched_id = -1;
      for (const auto& [id, pose] : optimized_poses) {
        if (!pose.allFinite()) continue;
        pending_opt_poses_[id] = pose;
        auto it                = id_to_index_.find(id);
        if (it != id_to_index_.end()) {
          auto& kf    = keyframes_[it->second];
          kf.opt_pose = pose;
          if (id > latest_matched_id) {
            latest_matched_id = id;
            last_map_to_odom_ = pose * kf.raw_pose.inverse();
          }
        }
      }
    }

    /**
     * @brief Register a new keyframe and search for geometric loop closures against past keyframes
     * @param kf_id Unique identifier of the incoming keyframe
     * @param pose Raw odometry pose of the keyframe in the world frame
     * @param cloud World-frame point cloud associated with the keyframe
     * @return Loop closure detection result containing status, matched IDs, scores, and relative transform
     */
    loop_closure_result_t addKeyframeAndDetect(int kf_id,
                                               const Eigen::Matrix4d& pose,
                                               const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
      loop_closure_result_t result;
      if (!cloud || cloud->empty() || !pose.allFinite()) return result;

      // Downsample & store in keyframe-local frame once so submaps stay valid after pose graph updates
      auto downsampled_world = downsampleCloud(cloud);
      if (downsampled_world->empty()) return result;

      pcl::PointCloud<pcl::PointXYZ>::Ptr local_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::transformPointCloud(*downsampled_world, *local_cloud, pose.inverse().cast<float>());

      loop_keyframe_t kf;
      kf.id          = kf_id;
      kf.raw_pose    = pose;
      kf.local_cloud = local_cloud;

      std::lock_guard<std::mutex> lock(mtx_);
      if (id_to_index_.find(kf_id) != id_to_index_.end()) {
        return result;
      }

      auto opt_it = pending_opt_poses_.find(kf_id);
      if (opt_it != pending_opt_poses_.end()) {
        kf.opt_pose       = opt_it->second;
        last_map_to_odom_ = kf.opt_pose * kf.raw_pose.inverse();
      } else {
        kf.opt_pose = last_map_to_odom_ * kf.raw_pose;
      }

      id_to_index_[kf_id] = keyframes_.size();
      keyframes_.push_back(std::move(kf));

      if (keyframes_.size() < static_cast<size_t>(cfg_.skip_recent_frames + 1)) {
        return result;
      }

      const auto& current_kf      = keyframes_.back();
      int loop_candidate_id       = -1;
      double min_dist             = cfg_.search_radius;
      Eigen::Vector3d current_pos = current_kf.opt_pose.block<3, 1>(0, 3);

      for (size_t i = 0; i < keyframes_.size() - static_cast<size_t>(cfg_.skip_recent_frames); ++i) {
        Eigen::Vector3d past_pos = keyframes_[i].opt_pose.block<3, 1>(0, 3);
        const double dz          = std::abs(current_pos.z() - past_pos.z());
        if (dz > cfg_.max_z_diff) continue;

        const double dist_2d = (current_pos.head<2>() - past_pos.head<2>()).norm();
        if (dist_2d < min_dist) {
          min_dist          = dist_2d;
          loop_candidate_id = keyframes_[i].id;
        }
      }

      if (loop_candidate_id != -1) {
        result = verifyLoopClosureLocked(loop_candidate_id, keyframes_.size() - 1);
      }

      return result;
    }

  private:
    loop_closure_config_t cfg_;
    std::vector<loop_keyframe_t> keyframes_;
    std::unordered_map<int, size_t> id_to_index_;
    std::unordered_map<int, Eigen::Matrix4d> pending_opt_poses_;
    Eigen::Matrix4d last_map_to_odom_ = Eigen::Matrix4d::Identity();
    std::mutex mtx_;
    int last_matched_current_id_ = -1;
    int last_attempt_current_id_ = -1;

    /**
     * @brief Downsample an input point cloud using a voxel grid filter
     * @param in Input point cloud to downsample
     * @return Shared pointer to the downsampled point cloud
     */
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampleCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr& in) const {
      pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>);
      if (!in || in->empty()) return out;
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      const float leaf = static_cast<float>(std::max(0.05, cfg_.voxel_size));
      vg.setLeafSize(leaf, leaf, leaf);
      vg.setInputCloud(in);
      vg.filter(*out);
      return out;
    }

    /**
     * @brief Verify a candidate loop closure via submap construction, GICP registration, and inlier validation
     * @param target_id Keyframe ID of the historical loop closure candidate
     * @param cur_idx Vector index of the current keyframe in keyframes_
     * @return Loop closure verification result with status, inlier metrics, and estimated relative pose
     */
    loop_closure_result_t verifyLoopClosureLocked(int target_id, size_t cur_idx) {
      loop_closure_result_t result;
      const auto& current_kf = keyframes_[cur_idx];

      if (last_matched_current_id_ != -1 && current_kf.id - last_matched_current_id_ < cfg_.min_loop_interval) {
        return result;
      }
      if (last_attempt_current_id_ != -1 && current_kf.id - last_attempt_current_id_ < cfg_.reject_cooldown_frames) {
        return result;
      }
      last_attempt_current_id_ = current_kf.id;

      auto idx_it = id_to_index_.find(target_id);
      if (idx_it == id_to_index_.end()) return result;

      const int target_idx   = static_cast<int>(idx_it->second);
      const auto& target_kf  = keyframes_[target_idx];
      const Eigen::Matrix4d T_target_inv  = target_kf.opt_pose.inverse();
      const Eigen::Matrix4d T_current_inv = current_kf.opt_pose.inverse();

      // Build target submap in target_kf's local frame using latest optimized poses
      int t_start = std::max(0, target_idx - cfg_.target_submap_radius);
      int t_end   = std::min(static_cast<int>(keyframes_.size()) - 1, target_idx + cfg_.target_submap_radius);
      pcl::PointCloud<pcl::PointXYZ>::Ptr target_local_accum(new pcl::PointCloud<pcl::PointXYZ>);
      for (int i = t_start; i <= t_end; ++i) {
        if (!keyframes_[i].local_cloud || keyframes_[i].local_cloud->empty()) continue;
        Eigen::Matrix4f rel = (T_target_inv * keyframes_[i].opt_pose).cast<float>();
        pcl::PointCloud<pcl::PointXYZ> tmp;
        pcl::transformPointCloud(*keyframes_[i].local_cloud, tmp, rel);
        *target_local_accum += tmp;
      }
      auto target_cloud = downsampleCloud(target_local_accum);

      // Build source submap in current_kf's local frame using latest optimized poses
      int s_start = std::max(0, static_cast<int>(cur_idx) - cfg_.source_submap_past);
      pcl::PointCloud<pcl::PointXYZ>::Ptr source_local_accum(new pcl::PointCloud<pcl::PointXYZ>);
      for (int i = s_start; i <= static_cast<int>(cur_idx); ++i) {
        if (!keyframes_[i].local_cloud || keyframes_[i].local_cloud->empty()) continue;
        Eigen::Matrix4f rel = (T_current_inv * keyframes_[i].opt_pose).cast<float>();
        pcl::PointCloud<pcl::PointXYZ> tmp;
        pcl::transformPointCloud(*keyframes_[i].local_cloud, tmp, rel);
        *source_local_accum += tmp;
      }
      auto source_cloud = downsampleCloud(source_local_accum);

      if (target_cloud->size() < static_cast<size_t>(cfg_.min_inlier_count) ||
          source_cloud->size() < static_cast<size_t>(cfg_.min_inlier_count)) {
        return result;
      }

      // Full SE(3) initial guess (rotation + translation) from latest optimized poses: T_target^-1 * T_current
      Eigen::Matrix4d initial_guess = T_target_inv * current_kf.opt_pose;

      pcl::PointCloud<pcl::PointXYZ> aligned_cloud;
      Eigen::Matrix4d relative_pose = initial_guess;
      bool converged                = false;

#ifdef USE_SMALL_GICP
      const std::string reg_type = (cfg_.sgicp_reg_type == "VGICP" || cfg_.sgicp_reg_type == "vgicp") ? "VGICP" : "GICP";

      small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> coarse;
      coarse.setInputTarget(target_cloud);
      coarse.setInputSource(source_cloud);
      coarse.setMaximumIterations(std::min(cfg_.gicp_max_iterations, 30));
      coarse.setNumThreads(cfg_.sgicp_num_threads);
      coarse.setCorrespondenceRandomness(cfg_.sgicp_correspondence_random);
      coarse.setMaxCorrespondenceDistance(cfg_.search_radius);
      coarse.setVoxelResolution(cfg_.sgicp_voxel_resolution);
      coarse.setRegistrationType(reg_type);
      coarse.align(aligned_cloud, initial_guess.cast<float>());

      Eigen::Matrix4f coarse_tf = coarse.getFinalTransformation();
      if (!coarse.hasConverged() || !coarse_tf.allFinite()) {
        return result;
      }

      small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> fine;
      fine.setInputTarget(target_cloud);
      fine.setInputSource(source_cloud);
      fine.setMaximumIterations(cfg_.gicp_max_iterations);
      fine.setNumThreads(cfg_.sgicp_num_threads);
      fine.setCorrespondenceRandomness(cfg_.sgicp_correspondence_random);
      fine.setMaxCorrespondenceDistance(cfg_.fine_max_corr_dist);
      fine.setVoxelResolution(cfg_.sgicp_voxel_resolution);
      fine.setRegistrationType(reg_type);
      fine.align(aligned_cloud, coarse_tf);

      Eigen::Matrix4f fine_tf = fine.getFinalTransformation();
      converged               = fine.hasConverged() && fine_tf.allFinite();
      relative_pose           = fine_tf.cast<double>();
#else
      pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
      gicp.setInputTarget(target_cloud);
      gicp.setInputSource(source_cloud);
      gicp.setMaximumIterations(cfg_.gicp_max_iterations);
      gicp.setMaxCorrespondenceDistance(cfg_.search_radius);
      gicp.align(aligned_cloud, initial_guess.cast<float>());
      Eigen::Matrix4f gicp_tf = gicp.getFinalTransformation();
      converged               = gicp.hasConverged() && gicp_tf.allFinite();
      relative_pose           = gicp_tf.cast<double>();
#endif

      if (!converged || !relative_pose.allFinite()) {
        return result;
      }

      pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
      kdtree.setInputCloud(target_cloud);
      int inlier_count              = 0;
      double sq_dist_sum            = 0.0;
      const double inlier_thresh_sq = cfg_.inlier_dist_thresh * cfg_.inlier_dist_thresh;

      std::vector<int> idx(1);
      std::vector<float> sq_dist(1);
      for (const auto& pt : aligned_cloud.points) {
        if (kdtree.nearestKSearch(pt, 1, idx, sq_dist) > 0 && sq_dist[0] < inlier_thresh_sq) {
          inlier_count++;
          sq_dist_sum += sq_dist[0];
        }
      }

      double inlier_ratio = aligned_cloud.empty() ? 0.0 : static_cast<double>(inlier_count) / aligned_cloud.size();
      double inlier_rmse  = (inlier_count > 0) ? std::sqrt(sq_dist_sum / inlier_count) : 999.0;

      result.target_id     = target_id;
      result.current_id    = current_kf.id;
      result.inlier_rmse   = inlier_rmse;
      result.inlier_ratio  = inlier_ratio;
      result.relative_pose = relative_pose;

      if (inlier_count < cfg_.min_inlier_count || inlier_ratio < cfg_.min_inlier_ratio || inlier_rmse > cfg_.fitness_score_thresh) {
        result.status = LoopClosureStatus::REJECTED_SCORE;
        return result;
      }

      const double trans_2d = relative_pose.block<2, 1>(0, 3).norm();
      if (std::abs(relative_pose(2, 3)) > cfg_.max_z_diff || trans_2d > cfg_.search_radius * 1.5) {
        result.status = LoopClosureStatus::REJECTED_Z;
        return result;
      }

      last_matched_current_id_ = current_kf.id;
      result.status            = LoopClosureStatus::DETECTED;
      return result;
    }
  };

} // namespace simple_slam
