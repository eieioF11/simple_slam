#pragma once

#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>

#include <Eigen/Dense>

#include <pcl/common/transforms.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>

#include <small_gicp/pcl/pcl_registration.hpp>

namespace simple_slam {

  enum class ScanMatcherType { ICP = 0, NDT = 1, GICP = 2, SMALL_GICP = 3 };

  struct scan_matcher_config_t {
    ScanMatcherType type = ScanMatcherType::ICP;

    double voxel_grid_size   = 0.2;
    double ror_radius        = 0.5;
    int ror_min_neighbors    = 2;
    double fake_3d_point_z   = 0.1;

    double kf_min_trans          = 0.5;
    double kf_min_rot            = 0.3;
    size_t local_map_window_size = 10;

    double stop_velocity_trans = 0.01;
    double stop_velocity_rot   = 0.008;

    int icp_max_iterations                 = 50;
    double icp_transformation_epsilon      = 1e-6;
    double icp_max_correspondence_distance = 1.0;

    double ndt_resolution             = 1.0;
    int ndt_max_iterations            = 35;
    double ndt_transformation_epsilon = 0.01;
    double ndt_step_size              = 0.1;

    int gicp_max_iterations                 = 50;
    double gicp_transformation_epsilon      = 1e-6;
    double gicp_max_correspondence_distance = 1.0;

    int sgicp_num_threads                    = 4;
    int sgicp_max_iterations                 = 50;
    int sgicp_correspondence_randomness      = 20;
    double sgicp_max_correspondence_distance = 1.0;
    double sgicp_voxel_resolution            = 1.0;
    std::string sgicp_registration_type      = "VGICP";
  };

  struct scan_matcher_result_t {
    bool success         = false;
    bool is_init         = false;
    bool is_keyframe     = false;
    double fitness_score = 0.0;
    Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
    pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud;
  };

  class ScanMatcherCore {
  public:
    /**
     * @brief Construct the scan matcher core and validate the configured registration algorithm
     * @param config Scan matcher parameters for preprocessing, keyframing, and registration
     */
    explicit ScanMatcherCore(const scan_matcher_config_t& config = scan_matcher_config_t()) : cfg_(config) {
      if (!isValidType(static_cast<int>(cfg_.type))) {
        throw std::runtime_error("Invalid scan matcher type");
      }
    }

    /**
     * @brief Check whether an integer corresponds to a supported ScanMatcherType value
     * @param type Integer representation of a scan matcher type
     * @return True if type matches a valid ScanMatcherType enumerator, false otherwise
     */
    static bool isValidType(int type) {
      return type == static_cast<int>(ScanMatcherType::ICP) || type == static_cast<int>(ScanMatcherType::NDT) ||
             type == static_cast<int>(ScanMatcherType::GICP) || type == static_cast<int>(ScanMatcherType::SMALL_GICP);
    }

    /**
     * @brief Convert a ScanMatcherType enumerator to its human-readable string name
     * @param type Scan matcher algorithm type
     * @return Name string of the scan matcher type, or "UNKNOWN" if unrecognized
     */
    static std::string typeToString(ScanMatcherType type) {
      static const std::unordered_map<ScanMatcherType, std::string> type_map = {
          {ScanMatcherType::ICP, "ICP"},
          {ScanMatcherType::NDT, "NDT"},
          {ScanMatcherType::GICP, "GICP"},
          {ScanMatcherType::SMALL_GICP, "SMALL_GICP"},
      };
      auto it = type_map.find(type);
      return (it != type_map.end()) ? it->second : "UNKNOWN";
    }

    /**
     * @brief Filter, register, and integrate an incoming point cloud into the sliding-window local map
     * @param input_cloud Incoming raw point cloud in the sensor frame
     * @param is_2d_mode When true, extrude points in Z for registration and constrain motion to the 2D XY plane
     * @return Scan matching result containing convergence status, fitness score, estimated pose, and aligned cloud
     */
    scan_matcher_result_t processCloud(const pcl::PointCloud<pcl::PointXYZ>::Ptr& input_cloud, bool is_2d_mode = false) {
      scan_matcher_result_t result;
      if (!input_cloud || input_cloud->empty()) {
        return result;
      }

      // ダウンサンプリング
      pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
      const float leaf = static_cast<float>(cfg_.voxel_grid_size);
      voxel_filter.setLeafSize(leaf, leaf, leaf);
      voxel_filter.setInputCloud(input_cloud);
      voxel_filter.filter(*downsampled_cloud);

      // 外れ値除去
      pcl::RadiusOutlierRemoval<pcl::PointXYZ> radius_outlier_removal;
      radius_outlier_removal.setInputCloud(downsampled_cloud);
      radius_outlier_removal.setRadiusSearch(cfg_.ror_radius);
      radius_outlier_removal.setMinNeighborsInRadius(cfg_.ror_min_neighbors);
      radius_outlier_removal.filter(*downsampled_cloud);

      if (downsampled_cloud->empty()) {
        return result;
      }

      // 2Dモードの場合の厚み付け
      if (is_2d_mode) {
        pcl::PointCloud<pcl::PointXYZ>::Ptr fake_3d_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        fake_3d_cloud->points.reserve(downsampled_cloud->points.size() * 3);
        const float fake_z = static_cast<float>(cfg_.fake_3d_point_z);
        for (const auto& pt : downsampled_cloud->points) {
          pcl::PointXYZ pt_top    = pt;
          pt_top.z                = fake_z;
          pcl::PointXYZ pt_bottom = pt;
          pt_bottom.z             = -fake_z;
          fake_3d_cloud->push_back(pt_top);
          fake_3d_cloud->push_back(pt);
          fake_3d_cloud->push_back(pt_bottom);
        }
        downsampled_cloud = fake_3d_cloud;
      }

      std::lock_guard<std::mutex> lock(mtx_);

      // 初回フレームの処理
      if (local_map_->empty()) {
        *local_map_         = *downsampled_cloud;
        recent_keyframes_.push_back(downsampled_cloud);
        current_pose_       = Eigen::Matrix4d::Identity();
        previous_pose_      = Eigen::Matrix4d::Identity();
        last_keyframe_pose_ = Eigen::Matrix4d::Identity();

        result.success       = true;
        result.is_init       = true;
        result.is_keyframe   = true;
        result.pose          = current_pose_;
        result.aligned_cloud = downsampled_cloud;
        return result;
      }

      // 等速直線運動モデルによる初期位置（Initial Guess）の予測
      Eigen::Matrix4d velocity = previous_pose_.inverse() * current_pose_;
      double v_trans           = velocity.block<3, 1>(0, 3).norm();
      double v_rot             = Eigen::AngleAxisd(velocity.block<3, 3>(0, 0)).angle();
      if (v_trans < cfg_.stop_velocity_trans && v_rot < cfg_.stop_velocity_rot) {
        velocity = Eigen::Matrix4d::Identity();
      }

      // 2Dモード時は2D平面に限定
      if (is_2d_mode) {
        velocity(2, 3)             = 0.0;
        double vyaw                = std::atan2(velocity(1, 0), velocity(0, 0));
        velocity.block<3, 3>(0, 0) = Eigen::AngleAxisd(vyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      }

      Eigen::Matrix4d initial_guess = current_pose_ * velocity;

      // スキャンマッチングの実行 (Target: local_map_, Source: downsampled_cloud)
      auto match_res = scanMatching(local_map_, downsampled_cloud, initial_guess);
      if (!match_res.has_value()) {
        current_pose_  = previous_pose_;
        result.success = false;
        result.pose    = current_pose_;
        return result;
      }

      auto [score, tmat, aligned_cloud] = std::move(match_res.value());

      // 2Dモードの場合の強制クリッピング
      if (is_2d_mode) {
        tmat(2, 3)             = 0.0;
        double yaw             = std::atan2(tmat(1, 0), tmat(0, 0));
        Eigen::Matrix3d rot2d  = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        tmat.block<3, 3>(0, 0) = rot2d;
        pcl::transformPointCloud(*downsampled_cloud, aligned_cloud, tmat);
      }

      // 姿勢の更新
      previous_pose_ = current_pose_;
      current_pose_  = tmat;

      pcl::PointCloud<pcl::PointXYZ>::Ptr aligned_cloud_ptr(new pcl::PointCloud<pcl::PointXYZ>(std::move(aligned_cloud)));

      // キーフレームの更新判定
      Eigen::Matrix4d delta_pose = last_keyframe_pose_.inverse() * current_pose_;
      double delta_trans         = delta_pose.block<3, 1>(0, 3).norm();
      double delta_rot           = Eigen::AngleAxisd(delta_pose.block<3, 3>(0, 0)).angle();
      if (delta_trans > cfg_.kf_min_trans || delta_rot > cfg_.kf_min_rot) {
        recent_keyframes_.push_back(aligned_cloud_ptr);
        if (recent_keyframes_.size() > cfg_.local_map_window_size) {
          recent_keyframes_.pop_front();
        }
        // ローカルマップ作成
        local_map_->clear();
        for (const auto& kf_cloud : recent_keyframes_) {
          *local_map_ += *kf_cloud;
        }
        // マップが肥大化しないようにVoxelGridをかける
        pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_map(new pcl::PointCloud<pcl::PointXYZ>);
        voxel_filter.setInputCloud(local_map_);
        voxel_filter.filter(*filtered_map);
        local_map_ = filtered_map;

        last_keyframe_pose_ = current_pose_;
        result.is_keyframe  = true;
      }

      result.success       = true;
      result.fitness_score = score;
      result.pose          = current_pose_;
      result.aligned_cloud = aligned_cloud_ptr;
      return result;
    }

    /**
     * @brief Retrieve a thread-safe copy of the current local map point cloud
     * @return Shared pointer to a copy of the local map point cloud
     */
    pcl::PointCloud<pcl::PointXYZ>::Ptr getLocalMap() const {
      std::lock_guard<std::mutex> lock(mtx_);
      return pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>(*local_map_));
    }

    /**
     * @brief Retrieve the latest estimated sensor pose in a thread-safe manner
     * @return Current 4x4 homogeneous pose transformation matrix
     */
    Eigen::Matrix4d getCurrentPose() const {
      std::lock_guard<std::mutex> lock(mtx_);
      return current_pose_;
    }

  private:
    scan_matcher_config_t cfg_;
    mutable std::mutex mtx_;

    std::deque<pcl::PointCloud<pcl::PointXYZ>::Ptr> recent_keyframes_;

    Eigen::Matrix4d current_pose_       = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d previous_pose_      = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d last_keyframe_pose_ = Eigen::Matrix4d::Identity();

    pcl::PointCloud<pcl::PointXYZ>::Ptr local_map_{new pcl::PointCloud<pcl::PointXYZ>};

    /**
     * @brief Align a source point cloud to a target cloud using the configured registration backend
     * @param target Reference target point cloud
     * @param source Input source point cloud to align
     * @param initial_guess Initial 4x4 homogeneous transform estimate from source to target
     * @return Optional tuple of (fitness score, final 4x4 transform, aligned cloud) if converged, or std::nullopt on failure
     */
    std::optional<std::tuple<double, Eigen::Matrix4d, pcl::PointCloud<pcl::PointXYZ>>>
    scanMatching(const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& target, const pcl::PointCloud<pcl::PointXYZ>::ConstPtr& source,
                 const Eigen::Matrix4d& initial_guess) const {
      if (target->empty() || source->empty()) {
        return std::nullopt;
      }

      pcl::PointCloud<pcl::PointXYZ> aligned_cloud;
      Eigen::Matrix4f guess_f = initial_guess.cast<float>();

      switch (cfg_.type) {
        case ScanMatcherType::ICP: {
          pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
          icp.setInputTarget(target);
          icp.setInputSource(source);
          icp.setMaximumIterations(cfg_.icp_max_iterations);
          icp.setTransformationEpsilon(cfg_.icp_transformation_epsilon);
          icp.setMaxCorrespondenceDistance(cfg_.icp_max_correspondence_distance);

          icp.align(aligned_cloud, guess_f);
          if (icp.hasConverged()) {
            double fitness_score           = icp.getFitnessScore();
            Eigen::Matrix4d transformation = icp.getFinalTransformation().cast<double>();
            return std::make_tuple(fitness_score, transformation, std::move(aligned_cloud));
          }
          break;
        }
        case ScanMatcherType::NDT: {
          pcl::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
          ndt.setInputTarget(target);
          ndt.setInputSource(source);
          ndt.setResolution(static_cast<float>(cfg_.ndt_resolution));
          ndt.setMaximumIterations(cfg_.ndt_max_iterations);
          ndt.setTransformationEpsilon(cfg_.ndt_transformation_epsilon);
          ndt.setStepSize(cfg_.ndt_step_size);

          ndt.align(aligned_cloud, guess_f);
          if (ndt.hasConverged()) {
            double fitness_score           = ndt.getFitnessScore();
            Eigen::Matrix4d transformation = ndt.getFinalTransformation().cast<double>();
            return std::make_tuple(fitness_score, transformation, std::move(aligned_cloud));
          }
          break;
        }
        case ScanMatcherType::GICP: {
          pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
          gicp.setInputTarget(target);
          gicp.setInputSource(source);
          gicp.setMaximumIterations(cfg_.gicp_max_iterations);
          gicp.setTransformationEpsilon(cfg_.gicp_transformation_epsilon);
          gicp.setMaxCorrespondenceDistance(cfg_.gicp_max_correspondence_distance);

          gicp.align(aligned_cloud, guess_f);
          if (gicp.hasConverged()) {
            double fitness_score           = gicp.getFitnessScore();
            Eigen::Matrix4d transformation = gicp.getFinalTransformation().cast<double>();
            return std::make_tuple(fitness_score, transformation, std::move(aligned_cloud));
          }
          break;
        }
        case ScanMatcherType::SMALL_GICP: {
          small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> reg;
          reg.setInputTarget(target);
          reg.setInputSource(source);
          reg.setMaximumIterations(cfg_.sgicp_max_iterations);
          reg.setNumThreads(cfg_.sgicp_num_threads);
          reg.setCorrespondenceRandomness(cfg_.sgicp_correspondence_randomness);
          reg.setMaxCorrespondenceDistance(cfg_.sgicp_max_correspondence_distance);
          reg.setVoxelResolution(cfg_.sgicp_voxel_resolution);
          reg.setRegistrationType(cfg_.sgicp_registration_type);

          reg.align(aligned_cloud, guess_f);
          if (reg.hasConverged()) {
            double fitness_score           = reg.getFitnessScore();
            Eigen::Matrix4d transformation = reg.getFinalTransformation().cast<double>();
            return std::make_tuple(fitness_score, transformation, std::move(aligned_cloud));
          }
          break;
        }
      }

      return std::nullopt;
    }
  };

} // namespace simple_slam
