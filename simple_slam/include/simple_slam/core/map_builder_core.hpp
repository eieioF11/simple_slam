#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace simple_slam {

  struct map_builder_config_t {
    double global_voxel_size = 0.2;
    double grid_resolution   = 0.05;
    double z_min_filter         = 0.1;
    double z_max_filter         = 1.5;
    bool use_relative_z_filter  = true; // Filter 2D occupancy points relative to keyframe Z (handles hilly terrain)
    double grid_padding         = 1.0;

    double l_occ  = std::log(0.7 / 0.3);
    double l_free = std::log(0.3 / 0.7);
    double l_max  = 100.0;
    double l_min  = -100.0;

    // Thresholds to trigger full rebuild vs O(1) incremental update
    double rebuild_trans_thresh = 0.05;
    double rebuild_rot_thresh   = 0.02;
    double grid_expand_margin   = 5.0;
  };

  struct grid_map_data_t {
    double resolution = 0.05;
    int width         = 0;
    int height        = 0;
    double origin_x   = 0.0;
    double origin_y   = 0.0;
    double origin_z   = 0.0;
    std::vector<int8_t> data;

    /**
     * @brief Check whether the 2D occupancy grid contains no valid cells
     * @return True if width or height is non-positive or the cell buffer is empty, false otherwise
     */
    bool empty() const { return width <= 0 || height <= 0 || data.empty(); }
  };

  struct map_build_result_t {
    bool updated = false;
    pcl::PointCloud<pcl::PointXYZ>::Ptr global_cloud;
    grid_map_data_t grid_map;
  };

  struct map_save_result_t {
    bool success = false;
    std::string message;
    std::vector<std::string> errors;
  };

  class MapBuilderCore {
  public:
    /**
     * @brief Construct the map builder core with the given configuration
     * @param config Configuration parameters for 3D voxel mapping and 2D occupancy grid generation
     */
    explicit MapBuilderCore(const map_builder_config_t& config = map_builder_config_t()) : cfg_(config) {}

    /**
     * @brief Store a voxel-downsampled keyframe point cloud and its raw odometry pose
     * @param kf_id Unique identifier of the keyframe
     * @param raw_pose Raw odometry pose of the keyframe when captured
     * @param cloud World-frame point cloud associated with the keyframe
     */
    void addKeyframe(int kf_id, const Eigen::Matrix4d& raw_pose, const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud) {
      if (!cloud) return;

      pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
      voxel_filter.setLeafSize(cfg_.global_voxel_size, cfg_.global_voxel_size, cfg_.global_voxel_size);
      voxel_filter.setInputCloud(cloud);
      voxel_filter.filter(*downsampled_cloud);

      std::lock_guard<std::mutex> lock(mtx_);
      keyframe_raw_poses_[kf_id] = raw_pose;
      keyframe_clouds_[kf_id]    = downsampled_cloud;
    }

    /**
     * @brief Build or incrementally update the 3D global point cloud and 2D occupancy grid from optimized keyframe poses
     * @param optimized_poses List of (keyframe ID, optimized world pose) pairs
     * @return Map build result containing update status, global point cloud, and 2D occupancy grid
     */
    map_build_result_t buildMap(const std::vector<std::pair<int, Eigen::Matrix4d>>& optimized_poses) {
      std::lock_guard<std::mutex> lock(mtx_);
      map_build_result_t result;

      if (keyframe_clouds_.empty() || optimized_poses.empty()) {
        return result;
      }

      // Build fast lookup of incoming optimized poses that have clouds available
      std::unordered_map<int, Eigen::Matrix4d> opt_map;
      opt_map.reserve(optimized_poses.size());
      for (const auto& [id, pose] : optimized_poses) {
        if (keyframe_clouds_.find(id) != keyframe_clouds_.end()) {
          opt_map.emplace(id, pose);
        }
      }
      if (opt_map.empty()) {
        return result;
      }

      // Detect whether any already-built keyframe moved significantly (e.g. loop closure)
      bool needs_full_rebuild = built_poses_.empty();
      if (!needs_full_rebuild) {
        for (const auto& [id, old_pose] : built_poses_) {
          auto it = opt_map.find(id);
          if (it == opt_map.end() || poseChanged(old_pose, it->second)) {
            needs_full_rebuild = true;
            break;
          }
        }
      }

      if (needs_full_rebuild) {
        global_voxels_.clear();
        built_poses_.clear();
        log_odds_map_.clear();
        grid_width_  = 0;
        grid_height_ = 0;

        // Transform all keyframes once and compute tight bounding box before raycasting
        std::vector<int> ids;
        std::vector<Eigen::Vector3d> origins;
        std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> clouds;
        ids.reserve(opt_map.size());
        origins.reserve(opt_map.size());
        clouds.reserve(opt_map.size());

        float min_x = std::numeric_limits<float>::max();
        float max_x = -std::numeric_limits<float>::max();
        float min_y = std::numeric_limits<float>::max();
        float max_y = -std::numeric_limits<float>::max();
        bool has_2d = false;

        for (const auto& [id, opt_pose] : optimized_poses) {
          auto cloud_it = keyframe_clouds_.find(id);
          if (cloud_it == keyframe_clouds_.end()) continue;

          Eigen::Matrix4d corr = opt_pose * keyframe_raw_poses_[id].inverse();
          pcl::PointCloud<pcl::PointXYZ>::Ptr tf_cloud(new pcl::PointCloud<pcl::PointXYZ>);
          pcl::transformPointCloud(*(cloud_it->second), *tf_cloud, corr.cast<float>());

          accumulateGlobalVoxels(*tf_cloud);

          const Eigen::Vector3d origin = opt_pose.block<3, 1>(0, 3);
          for (const auto& pt : tf_cloud->points) {
            const double z_eval = cfg_.use_relative_z_filter ? (static_cast<double>(pt.z) - origin.z()) : static_cast<double>(pt.z);
            if (z_eval < cfg_.z_min_filter || z_eval > cfg_.z_max_filter) continue;
            has_2d = true;
            if (pt.x < min_x) min_x = pt.x;
            if (pt.x > max_x) max_x = pt.x;
            if (pt.y < min_y) min_y = pt.y;
            if (pt.y > max_y) max_y = pt.y;
          }
          if (has_2d) {
            if (static_cast<float>(origin.x()) < min_x) min_x = static_cast<float>(origin.x());
            if (static_cast<float>(origin.x()) > max_x) max_x = static_cast<float>(origin.x());
            if (static_cast<float>(origin.y()) < min_y) min_y = static_cast<float>(origin.y());
            if (static_cast<float>(origin.y()) > max_y) max_y = static_cast<float>(origin.y());
          }

          ids.push_back(id);
          origins.push_back(origin);
          clouds.push_back(std::move(tf_cloud));
          built_poses_[id] = opt_pose;
        }

        if (ids.empty()) {
          return result;
        }

        if (has_2d) {
          ensureGridBounds(min_x, max_x, min_y, max_y);
          for (size_t i = 0; i < clouds.size(); ++i) {
            integrate2DKeyframe(*clouds[i], origins[i]);
          }
        }
      } else {
        // O(1) incremental update for newly added keyframes only
        int added_count = 0;
        for (const auto& [id, opt_pose] : optimized_poses) {
          if (built_poses_.find(id) != built_poses_.end()) continue;
          auto cloud_it = keyframe_clouds_.find(id);
          if (cloud_it == keyframe_clouds_.end()) continue;

          Eigen::Matrix4d corr = opt_pose * keyframe_raw_poses_[id].inverse();
          pcl::PointCloud<pcl::PointXYZ>::Ptr tf_cloud(new pcl::PointCloud<pcl::PointXYZ>);
          pcl::transformPointCloud(*(cloud_it->second), *tf_cloud, corr.cast<float>());

          accumulateGlobalVoxels(*tf_cloud);

          const Eigen::Vector3d origin = opt_pose.block<3, 1>(0, 3);
          float min_x = static_cast<float>(origin.x());
          float max_x = min_x;
          float min_y = static_cast<float>(origin.y());
          float max_y = min_y;
          bool has_2d = false;
          for (const auto& pt : tf_cloud->points) {
            const double z_eval = cfg_.use_relative_z_filter ? (static_cast<double>(pt.z) - origin.z()) : static_cast<double>(pt.z);
            if (z_eval < cfg_.z_min_filter || z_eval > cfg_.z_max_filter) continue;
            has_2d = true;
            if (pt.x < min_x) min_x = pt.x;
            if (pt.x > max_x) max_x = pt.x;
            if (pt.y < min_y) min_y = pt.y;
            if (pt.y > max_y) max_y = pt.y;
          }
          if (has_2d) {
            ensureGridBounds(min_x, max_x, min_y, max_y);
            integrate2DKeyframe(*tf_cloud, origin);
          }

          built_poses_[id] = opt_pose;
          added_count++;
        }

        if (added_count == 0) {
          return result;
        }
      }

      latest_global_cloud_ = extractGlobalCloud();
      grid_map_data_t grid = export2DGridMap();
      if (!grid.empty()) {
        latest_grid_map_ = grid;
      }

      result.updated      = true;
      result.global_cloud = latest_global_cloud_;
      result.grid_map     = std::move(grid);
      return result;
    }

    /**
     * @brief Save the latest 3D PCD map and 2D PGM/YAML occupancy grid to a timestamped directory
     * @param base_dir Optional root output directory; defaults to $HOME/map when empty
     * @return Map save result indicating success status, summary message, and any errors
     */
    map_save_result_t saveMaps(const std::string& base_dir = "") const {
      std::lock_guard<std::mutex> lock(mtx_);
      map_save_result_t res;

      std::string root_dir = base_dir;
      if (root_dir.empty()) {
        const char* home_dir = std::getenv("HOME");
        if (!home_dir) {
          res.success = false;
          res.message = "Failed to get HOME directory.";
          return res;
        }
        root_dir = std::string(home_dir) + "/map";
      }

      auto now       = std::chrono::system_clock::now();
      auto in_time_t = std::chrono::system_clock::to_time_t(now);
      std::stringstream ss;
      ss << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S");
      std::string dir_path = root_dir + "/" + ss.str();

      try {
        std::filesystem::create_directories(dir_path);
      } catch (const std::filesystem::filesystem_error& e) {
        res.success = false;
        res.message = std::string("Failed to create directory: ") + e.what();
        return res;
      }

      std::string pcd_path  = dir_path + "/map.pcd";
      std::string pgm_path  = dir_path + "/map.pgm";
      std::string yaml_path = dir_path + "/map.yaml";

      bool success_3d     = false;
      bool success_2d     = false;
      std::string res_msg = "Saved to " + dir_path + " -> ";

      if (latest_global_cloud_ && !latest_global_cloud_->empty()) {
        try {
          pcl::io::savePCDFileBinary(pcd_path, *latest_global_cloud_);
          success_3d = true;
          res_msg += "[map.pcd] ";
        } catch (const std::exception& e) {
          res.errors.push_back(std::string("Failed to save PCD: ") + e.what());
        }
      }

      if (!latest_grid_map_.empty()) {
        std::ofstream pgm_out(pgm_path, std::ios::out | std::ios::binary);
        if (pgm_out) {
          pgm_out << "P5\n# CREATOR: simple_slam\n" << latest_grid_map_.width << " " << latest_grid_map_.height << "\n255\n";

          for (int y = latest_grid_map_.height - 1; y >= 0; --y) {
            for (int x = 0; x < latest_grid_map_.width; ++x) {
              int8_t val  = latest_grid_map_.data[y * latest_grid_map_.width + x];
              uint8_t pxl = 205;

              if (val == 0)
                pxl = 254;
              else if (val == 100)
                pxl = 0;
              else if (val > 0)
                pxl = 255 - static_cast<uint8_t>((val * 255) / 100);

              pgm_out.write(reinterpret_cast<const char*>(&pxl), 1);
            }
          }
          pgm_out.close();

          std::ofstream yaml_out(yaml_path);
          if (yaml_out) {
            yaml_out << "image: map.pgm\n";
            yaml_out << "resolution: " << latest_grid_map_.resolution << "\n";
            yaml_out << "origin: [" << latest_grid_map_.origin_x << ", " << latest_grid_map_.origin_y << ", " << latest_grid_map_.origin_z << "]\n";
            yaml_out << "negate: 0\n";
            yaml_out << "occupied_thresh: 0.65\n";
            yaml_out << "free_thresh: 0.25\n";
            yaml_out.close();

            success_2d = true;
            res_msg += "[map.pgm, map.yaml]";
          } else {
            res.errors.push_back("Failed to open YAML file for writing: " + yaml_path);
          }
        } else {
          res.errors.push_back("Failed to open PGM file for writing: " + pgm_path);
        }
      }

      if (success_3d || success_2d) {
        res.success = true;
        res.message = res_msg;
      } else {
        res.success = false;
        res.message = "Failed to save both 3D and 2D maps. No map data available.";
      }
      return res;
    }

  private:
    struct VoxelKey {
      int32_t x;
      int32_t y;
      int32_t z;
      /**
       * @brief Compare two voxel keys for exact coordinate equality
       * @param o Other VoxelKey to compare against
       * @return True if all three voxel indices match, false otherwise
       */
      bool operator==(const VoxelKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
    };

    struct VoxelKeyHash {
      /**
       * @brief Compute a spatial hash value for a 3D voxel key
       * @param k VoxelKey to hash
       * @return Combined hash value for unordered container lookup
       */
      size_t operator()(const VoxelKey& k) const noexcept {
        size_t h = static_cast<size_t>(k.x) * 73856093u;
        h ^= static_cast<size_t>(k.y) * 19349663u;
        h ^= static_cast<size_t>(k.z) * 83492791u;
        return h;
      }
    };

    struct VoxelAccum {
      float sx       = 0.0f;
      float sy       = 0.0f;
      float sz       = 0.0f;
      uint32_t count = 0;
    };

    map_builder_config_t cfg_;
    mutable std::mutex mtx_;

    std::map<int, pcl::PointCloud<pcl::PointXYZ>::Ptr> keyframe_clouds_;
    std::map<int, Eigen::Matrix4d> keyframe_raw_poses_;
    std::map<int, Eigen::Matrix4d> built_poses_;

    std::unordered_map<VoxelKey, VoxelAccum, VoxelKeyHash> global_voxels_;
    int grid_width_    = 0;
    int grid_height_   = 0;
    float grid_min_x_  = 0.0f;
    float grid_min_y_  = 0.0f;
    std::vector<float> log_odds_map_;

    pcl::PointCloud<pcl::PointXYZ>::Ptr latest_global_cloud_{new pcl::PointCloud<pcl::PointXYZ>()};
    grid_map_data_t latest_grid_map_;

    /**
     * @brief Check whether two poses differ beyond the configured full-rebuild thresholds
     * @param a Reference pose matrix
     * @param b Updated pose matrix
     * @return True if translation or rotation difference exceeds rebuild thresholds, false otherwise
     */
    bool poseChanged(const Eigen::Matrix4d& a, const Eigen::Matrix4d& b) const {
      Eigen::Matrix4d delta = a.inverse() * b;
      double dt             = delta.block<3, 1>(0, 3).norm();
      if (dt > cfg_.rebuild_trans_thresh) return true;
      double trace_r = std::clamp(delta.block<3, 3>(0, 0).trace(), -1.0, 3.0);
      double dr      = std::acos(std::clamp(0.5 * (trace_r - 1.0), -1.0, 1.0));
      return dr > cfg_.rebuild_rot_thresh;
    }

    /**
     * @brief Accumulate world-frame points into the 3D global voxel centroid map
     * @param cloud Transformed keyframe point cloud in the world frame
     */
    void accumulateGlobalVoxels(const pcl::PointCloud<pcl::PointXYZ>& cloud) {
      const float inv_leaf = static_cast<float>(1.0 / std::max(1e-4, cfg_.global_voxel_size));
      for (const auto& pt : cloud.points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
        VoxelKey key{static_cast<int32_t>(std::floor(pt.x * inv_leaf)), static_cast<int32_t>(std::floor(pt.y * inv_leaf)),
                     static_cast<int32_t>(std::floor(pt.z * inv_leaf))};
        auto& acc = global_voxels_[key];
        acc.sx += pt.x;
        acc.sy += pt.y;
        acc.sz += pt.z;
        acc.count++;
      }
    }

    /**
     * @brief Extract a downsampled global 3D point cloud from the accumulated voxel centroids
     * @return Shared pointer to the extracted global point cloud
     */
    pcl::PointCloud<pcl::PointXYZ>::Ptr extractGlobalCloud() const {
      pcl::PointCloud<pcl::PointXYZ>::Ptr out(new pcl::PointCloud<pcl::PointXYZ>);
      out->points.reserve(global_voxels_.size());
      for (const auto& kv : global_voxels_) {
        const auto& acc = kv.second;
        if (acc.count == 0) continue;
        const float inv = 1.0f / static_cast<float>(acc.count);
        out->points.emplace_back(acc.sx * inv, acc.sy * inv, acc.sz * inv);
      }
      out->width    = static_cast<uint32_t>(out->points.size());
      out->height   = 1;
      out->is_dense = true;
      return out;
    }

    /**
     * @brief Allocate or expand the 2D log-odds grid so it covers the requested world-frame bounding box
     * @param req_min_x Minimum required X coordinate in meters
     * @param req_max_x Maximum required X coordinate in meters
     * @param req_min_y Minimum required Y coordinate in meters
     * @param req_max_y Maximum required Y coordinate in meters
     */
    void ensureGridBounds(float req_min_x, float req_max_x, float req_min_y, float req_max_y) {
      const float res = static_cast<float>(std::max(1e-3, cfg_.grid_resolution));
      const float pad = static_cast<float>(std::max(cfg_.grid_padding, 0.5));

      if (grid_width_ <= 0 || grid_height_ <= 0 || log_odds_map_.empty()) {
        const float margin = static_cast<float>(std::max(cfg_.grid_padding, cfg_.grid_expand_margin));
        grid_min_x_        = std::floor((req_min_x - margin) / res) * res;
        grid_min_y_        = std::floor((req_min_y - margin) / res) * res;
        float max_x        = std::ceil((req_max_x + margin) / res) * res;
        float max_y        = std::ceil((req_max_y + margin) / res) * res;
        grid_width_        = std::max(1, static_cast<int>(std::lround((max_x - grid_min_x_) / res)));
        grid_height_       = std::max(1, static_cast<int>(std::lround((max_y - grid_min_y_) / res)));
        log_odds_map_.assign(static_cast<size_t>(grid_width_) * static_cast<size_t>(grid_height_), 0.0f);
        return;
      }

      const float cur_max_x = grid_min_x_ + static_cast<float>(grid_width_) * res;
      const float cur_max_y = grid_min_y_ + static_cast<float>(grid_height_) * res;

      if (req_min_x - pad >= grid_min_x_ && req_max_x + pad < cur_max_x && req_min_y - pad >= grid_min_y_ && req_max_y + pad < cur_max_y) {
        return;
      }

      const float margin = static_cast<float>(std::max(cfg_.grid_padding, cfg_.grid_expand_margin));
      const int shift_x  = (req_min_x - pad < grid_min_x_) ? static_cast<int>(std::ceil((grid_min_x_ - (req_min_x - margin)) / res)) : 0;
      const int shift_y  = (req_min_y - pad < grid_min_y_) ? static_cast<int>(std::ceil((grid_min_y_ - (req_min_y - margin)) / res)) : 0;
      const int extra_x  = (req_max_x + pad >= cur_max_x) ? static_cast<int>(std::ceil(((req_max_x + margin) - cur_max_x) / res)) : 0;
      const int extra_y  = (req_max_y + pad >= cur_max_y) ? static_cast<int>(std::ceil(((req_max_y + margin) - cur_max_y) / res)) : 0;

      const int new_w = grid_width_ + shift_x + extra_x;
      const int new_h = grid_height_ + shift_y + extra_y;
      std::vector<float> new_map(static_cast<size_t>(new_w) * static_cast<size_t>(new_h), 0.0f);

      for (int y = 0; y < grid_height_; ++y) {
        const float* src = &log_odds_map_[static_cast<size_t>(y) * static_cast<size_t>(grid_width_)];
        float* dst       = &new_map[static_cast<size_t>(y + shift_y) * static_cast<size_t>(new_w) + static_cast<size_t>(shift_x)];
        std::copy(src, src + grid_width_, dst);
      }

      grid_min_x_ -= static_cast<float>(shift_x) * res;
      grid_min_y_ -= static_cast<float>(shift_y) * res;
      grid_width_   = new_w;
      grid_height_  = new_h;
      log_odds_map_ = std::move(new_map);
    }

    /**
     * @brief Raycast Z-filtered keyframe points from the sensor origin into the 2D log-odds occupancy grid
     * @param cloud Transformed keyframe point cloud in the world frame
     * @param origin Sensor position in the world frame used as the raycast origin
     */
    void integrate2DKeyframe(const pcl::PointCloud<pcl::PointXYZ>& cloud, const Eigen::Vector3d& origin) {
      if (grid_width_ <= 0 || grid_height_ <= 0) return;

      const float inv_res = static_cast<float>(1.0 / std::max(1e-3, cfg_.grid_resolution));
      const float l_free  = static_cast<float>(cfg_.l_free);
      const float l_occ   = static_cast<float>(cfg_.l_occ);
      const float l_min   = static_cast<float>(cfg_.l_min);
      const float l_max   = static_cast<float>(cfg_.l_max);

      const int ox = static_cast<int>(std::floor((static_cast<float>(origin.x()) - grid_min_x_) * inv_res));
      const int oy = static_cast<int>(std::floor((static_cast<float>(origin.y()) - grid_min_y_) * inv_res));

      // Deduplicate 2D hit cells per keyframe (avoids 10x redundant raycasts on vertical walls)
      std::unordered_set<uint64_t> unique_hits;
      unique_hits.reserve(std::min<size_t>(cloud.size(), 2048));

      for (const auto& pt : cloud.points) {
        const double z_eval = cfg_.use_relative_z_filter ? (static_cast<double>(pt.z) - origin.z()) : static_cast<double>(pt.z);
        if (z_eval < cfg_.z_min_filter || z_eval > cfg_.z_max_filter) continue;
        int px = static_cast<int>(std::floor((pt.x - grid_min_x_) * inv_res));
        int py = static_cast<int>(std::floor((pt.y - grid_min_y_) * inv_res));
        if (px < 0 || px >= grid_width_ || py < 0 || py >= grid_height_) continue;

        uint64_t cell_key = (static_cast<uint64_t>(static_cast<uint32_t>(px)) << 32) | static_cast<uint32_t>(py);
        if (!unique_hits.insert(cell_key).second) continue;

        // Inline Bresenham raycast (zero heap allocations)
        int dx  = std::abs(px - ox);
        int dy  = std::abs(py - oy);
        int sx  = (ox < px) ? 1 : -1;
        int sy  = (oy < py) ? 1 : -1;
        int err = dx - dy;
        int x   = ox;
        int y   = oy;

        while (x != px || y != py) {
          if (x >= 0 && x < grid_width_ && y >= 0 && y < grid_height_) {
            size_t idx         = static_cast<size_t>(y) * static_cast<size_t>(grid_width_) + static_cast<size_t>(x);
            log_odds_map_[idx] = std::max(log_odds_map_[idx] + l_free, l_min);
          }
          int e2 = 2 * err;
          if (e2 > -dy) {
            err -= dy;
            x += sx;
          }
          if (e2 < dx) {
            err += dx;
            y += sy;
          }
        }

        size_t end_idx         = static_cast<size_t>(py) * static_cast<size_t>(grid_width_) + static_cast<size_t>(px);
        log_odds_map_[end_idx] = std::min(log_odds_map_[end_idx] + l_occ, l_max);
      }
    }

    /**
     * @brief Convert the internal 2D log-odds map into a standard 0-100 occupancy grid representation
     * @return Exported 2D occupancy grid map data
     */
    grid_map_data_t export2DGridMap() const {
      grid_map_data_t grid;
      if (grid_width_ <= 0 || grid_height_ <= 0 || log_odds_map_.empty()) return grid;

      grid.resolution = cfg_.grid_resolution;
      grid.width      = grid_width_;
      grid.height     = grid_height_;
      grid.origin_x   = grid_min_x_;
      grid.origin_y   = grid_min_y_;
      grid.origin_z   = 0.0;
      grid.data.resize(log_odds_map_.size());

      for (size_t i = 0; i < log_odds_map_.size(); ++i) {
        float l = log_odds_map_[i];
        if (std::abs(l) < 1e-5f) {
          grid.data[i] = -1;
        } else {
          float prob   = 1.0f / (1.0f + std::exp(-l));
          int val      = static_cast<int>(prob * 100.0f);
          grid.data[i] = static_cast<int8_t>(std::clamp(val, 0, 100));
        }
      }
      return grid;
    }
  };

} // namespace simple_slam