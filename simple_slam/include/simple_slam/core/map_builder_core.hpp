#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "simple_slam/core/types_2d.hpp"

namespace simple_slam {

  struct map_builder_config_t {
    double global_voxel_size = 0.05; // [m] 2D global point cloud voxel size
    double grid_resolution   = 0.05; // [m/cell] 2D OccupancyGrid resolution
    double grid_padding      = 1.0;  // [m] padding around map bounds
    double max_ray_range     = 20.0; // [m] ignore raycasting outliers beyond this range

    float l_occ  = static_cast<float>(std::log(0.70 / 0.30));
    float l_free = static_cast<float>(std::log(0.35 / 0.65));
    float l_max  = 50.0f;
    float l_min  = -50.0f;
  };

  struct grid_map_data_t {
    double resolution = 0.05;
    int width         = 0;
    int height        = 0;
    double origin_x   = 0.0;
    double origin_y   = 0.0;
    double origin_z   = 0.0;
    std::vector<int8_t> data;

    bool empty() const { return width <= 0 || height <= 0 || data.empty(); }
  };

  struct map_build_result_t {
    bool updated       = false;
    bool full_rebuilt  = false;
    PointCloud2D global_cloud;
    grid_map_data_t grid_map;
  };

  struct map_save_result_t {
    bool success = false;
    std::string message;
    std::vector<std::string> errors;
  };

  class MapBuilderCore {
  public:
    explicit MapBuilderCore(const map_builder_config_t& config = map_builder_config_t()) : cfg_(config) {}

    void addKeyframe(int kf_id, const Pose2D& raw_pose, const PointCloud2D& world_cloud) {
      if (world_cloud.empty()) return;

      // Store points in keyframe-local frame so pose-graph corrections are a single SE(2) transform!
      PointCloud2D local_cloud = transformCloud2D(world_cloud, raw_pose.inverse());
      PointCloud2D downsampled = voxelDownsample2D(local_cloud, static_cast<float>(cfg_.global_voxel_size));

      std::lock_guard<std::mutex> lock(mtx_);
      keyframe_local_clouds_[kf_id] = std::move(downsampled);
    }

    map_build_result_t buildMap(const std::vector<std::pair<int, Pose2D>>& optimized_poses) {
      std::lock_guard<std::mutex> lock(mtx_);
      map_build_result_t result;

      if (keyframe_local_clouds_.empty() || optimized_poses.empty()) {
        return result;
      }

      // Detect whether any previously integrated keyframe pose shifted (e.g., loop closure)
      bool need_full_rebuild = log_odds_.empty() || built_poses_.empty();
      std::vector<std::pair<int, Pose2D>> new_keyframes;

      if (!need_full_rebuild) {
        if (optimized_poses.size() < built_poses_.size()) {
          need_full_rebuild = true;
        } else {
          for (const auto& [id, pose] : optimized_poses) {
            if (keyframe_local_clouds_.count(id) == 0) continue;
            auto it = built_poses_.find(id);
            if (it == built_poses_.end()) {
              new_keyframes.emplace_back(id, pose);
            } else {
              const double dpos = std::hypot(pose.x - it->second.x, pose.y - it->second.y);
              const double dyaw = std::abs(normalizeAngle(pose.theta - it->second.theta));
              if (dpos > 0.01 || dyaw > 0.005) {
                need_full_rebuild = true;
                break;
              }
            }
          }
        }
      }

      if (!need_full_rebuild && new_keyframes.empty()) {
        return result;
      }

      if (need_full_rebuild) {
        rebuildAllLocked(optimized_poses);
        result.full_rebuilt = true;
      } else {
        integrateIncrementalLocked(new_keyframes);
        result.full_rebuilt = false;
      }

      if (grid_width_ > 0 && grid_height_ > 0 && !log_odds_.empty()) {
        latest_grid_map_ = convertLogOddsToGridLocked();
      }

      result.updated      = true;
      result.global_cloud = latest_global_cloud_;
      result.grid_map     = latest_grid_map_;
      return result;
    }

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
      std::tm tm_buf{};
      localtime_r(&in_time_t, &tm_buf);
      std::stringstream ss;
      ss << std::put_time(&tm_buf, "%Y%m%d_%H%M%S");
      std::string dir_path = root_dir + "/" + ss.str();

      std::error_code ec;
      std::filesystem::create_directories(dir_path, ec);
      if (ec) {
        res.success = false;
        res.message = "Failed to create directory: " + ec.message();
        return res;
      }

      const std::string pgm_path  = dir_path + "/map.pgm";
      const std::string yaml_path = dir_path + "/map.yaml";
      const std::string pcd_path  = dir_path + "/map.pcd";

      bool success_2d     = false;
      bool success_pcd    = false;
      std::string res_msg = "Saved to " + dir_path + " -> ";

      // 1. Save 2D OccupancyGrid (map.pgm + map.yaml for Nav2 map_server)
      if (!latest_grid_map_.empty()) {
        std::ofstream pgm_out(pgm_path, std::ios::out | std::ios::binary);
        if (pgm_out) {
          pgm_out << "P5\n# CREATOR: simple_slam_lite_2d\n" << latest_grid_map_.width << " " << latest_grid_map_.height << "\n255\n";
          for (int y = latest_grid_map_.height - 1; y >= 0; --y) {
            for (int x = 0; x < latest_grid_map_.width; ++x) {
              const int8_t val = latest_grid_map_.data[static_cast<size_t>(y) * static_cast<size_t>(latest_grid_map_.width) + static_cast<size_t>(x)];
              uint8_t pxl      = 205;
              if (val == 0)
                pxl = 254;
              else if (val == 100)
                pxl = 0;
              else if (val > 0)
                pxl = static_cast<uint8_t>(255 - (static_cast<int>(val) * 255) / 100);
              pgm_out.write(reinterpret_cast<const char*>(&pxl), 1);
            }
          }
          pgm_out.close();

          std::ofstream yaml_out(yaml_path);
          if (yaml_out) {
            yaml_out << "image: map.pgm\n";
            yaml_out << "resolution: " << latest_grid_map_.resolution << "\n";
            yaml_out << "origin: [" << latest_grid_map_.origin_x << ", " << latest_grid_map_.origin_y << ", 0.0]\n";
            yaml_out << "negate: 0\n";
            yaml_out << "occupied_thresh: 0.65\n";
            yaml_out << "free_thresh: 0.25\n";
            yaml_out.close();

            success_2d = true;
            res_msg += "[map.pgm, map.yaml] ";
          } else {
            res.errors.push_back("Failed to write YAML file: " + yaml_path);
          }
        } else {
          res.errors.push_back("Failed to write PGM file: " + pgm_path);
        }
      }

      // 2. Save 2D global point cloud as standard binary PCD v0.7 (zero PCL dependency)
      if (!latest_global_cloud_.empty()) {
        std::ofstream pcd_out(pcd_path, std::ios::out | std::ios::binary);
        if (pcd_out) {
          const size_t n = latest_global_cloud_.size();
          pcd_out << "# .PCD v0.7 - Point Cloud Data file format\n";
          pcd_out << "VERSION 0.7\n";
          pcd_out << "FIELDS x y z\n";
          pcd_out << "SIZE 4 4 4\n";
          pcd_out << "TYPE F F F\n";
          pcd_out << "COUNT 1 1 1\n";
          pcd_out << "WIDTH " << n << "\n";
          pcd_out << "HEIGHT 1\n";
          pcd_out << "VIEWPOINT 0 0 0 1 0 0 0\n";
          pcd_out << "POINTS " << n << "\n";
          pcd_out << "DATA binary\n";
          for (const auto& pt : latest_global_cloud_) {
            float xyz[3] = {pt.x(), pt.y(), 0.0f};
            pcd_out.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
          }
          pcd_out.close();
          success_pcd = true;
          res_msg += "[map.pcd]";
        } else {
          res.errors.push_back("Failed to write PCD file: " + pcd_path);
        }
      }

      if (success_2d || success_pcd) {
        res.success = true;
        res.message = res_msg;
      } else {
        res.success = false;
        res.message = "No map data available to save.";
      }
      return res;
    }

  private:
    map_builder_config_t cfg_;
    mutable std::mutex mtx_;

    std::map<int, PointCloud2D> keyframe_local_clouds_;
    std::map<int, Pose2D> built_poses_;

    // Snapped integer-grid bounds so incremental grid expansion has zero sub-pixel drift
    int min_cell_x_ = 0;
    int min_cell_y_ = 0;
    int grid_width_ = 0;
    int grid_height_ = 0;
    std::vector<float> log_odds_;

    PointCloud2D latest_global_cloud_;
    grid_map_data_t latest_grid_map_;

    static void bresenhamRay(int x0, int y0, int x1, int y1, std::vector<std::pair<int, int>>& line_cells) {
      int dx  = std::abs(x1 - x0);
      int dy  = std::abs(y1 - y0);
      int sx  = (x0 < x1) ? 1 : -1;
      int sy  = (y0 < y1) ? 1 : -1;
      int err = dx - dy;

      int x = x0;
      int y = y0;
      while (true) {
        line_cells.emplace_back(x, y);
        if (x == x1 && y == y1) break;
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
    }

    void ensureGridBoundsLocked(double min_x, double max_x, double min_y, double max_y) {
      const double res   = std::max(0.01, cfg_.grid_resolution);
      const double pad   = std::max(0.2, cfg_.grid_padding);
      const int req_minx = static_cast<int>(std::floor((min_x - pad) / res));
      const int req_maxx = static_cast<int>(std::ceil((max_x + pad) / res));
      const int req_miny = static_cast<int>(std::floor((min_y - pad) / res));
      const int req_maxy = static_cast<int>(std::ceil((max_y + pad) / res));

      if (grid_width_ <= 0 || grid_height_ <= 0 || log_odds_.empty()) {
        min_cell_x_  = req_minx;
        min_cell_y_  = req_miny;
        grid_width_  = std::max(1, req_maxx - req_minx + 1);
        grid_height_ = std::max(1, req_maxy - req_miny + 1);
        log_odds_.assign(static_cast<size_t>(grid_width_) * static_cast<size_t>(grid_height_), 0.0f);
        return;
      }

      const int cur_maxx = min_cell_x_ + grid_width_ - 1;
      const int cur_maxy = min_cell_y_ + grid_height_ - 1;
      if (req_minx >= min_cell_x_ && req_maxx <= cur_maxx && req_miny >= min_cell_y_ && req_maxy <= cur_maxy) {
        return;
      }

      // Add extra margin when expanding to avoid reallocating on every keyframe
      const int extra    = static_cast<int>(std::ceil(2.0 / res));
      const int new_minx = (req_minx < min_cell_x_) ? (req_minx - extra) : min_cell_x_;
      const int new_maxx = (req_maxx > cur_maxx) ? (req_maxx + extra) : cur_maxx;
      const int new_miny = (req_miny < min_cell_y_) ? (req_miny - extra) : min_cell_y_;
      const int new_maxy = (req_maxy > cur_maxy) ? (req_maxy + extra) : cur_maxy;

      const int new_w = new_maxx - new_minx + 1;
      const int new_h = new_maxy - new_miny + 1;
      std::vector<float> expanded(static_cast<size_t>(new_w) * static_cast<size_t>(new_h), 0.0f);

      const int off_x = min_cell_x_ - new_minx;
      const int off_y = min_cell_y_ - new_miny;
      for (int y = 0; y < grid_height_; ++y) {
        const size_t src_row = static_cast<size_t>(y) * static_cast<size_t>(grid_width_);
        const size_t dst_row = static_cast<size_t>(y + off_y) * static_cast<size_t>(new_w) + static_cast<size_t>(off_x);
        std::copy_n(log_odds_.data() + src_row, static_cast<size_t>(grid_width_), expanded.data() + dst_row);
      }

      min_cell_x_  = new_minx;
      min_cell_y_  = new_miny;
      grid_width_  = new_w;
      grid_height_ = new_h;
      log_odds_    = std::move(expanded);
    }

    void raycastKeyframeLocked(const Pose2D& origin_pose, const PointCloud2D& world_pts, std::vector<std::pair<int, int>>& ray_cells) {
      const double res   = std::max(0.01, cfg_.grid_resolution);
      const double inv_r = 1.0 / res;
      const double max_r2 = cfg_.max_ray_range * cfg_.max_ray_range;

      const int ox = static_cast<int>(std::floor(origin_pose.x * inv_r)) - min_cell_x_;
      const int oy = static_cast<int>(std::floor(origin_pose.y * inv_r)) - min_cell_y_;

      for (const auto& pt : world_pts) {
        const double dx = static_cast<double>(pt.x()) - origin_pose.x;
        const double dy = static_cast<double>(pt.y()) - origin_pose.y;
        if (dx * dx + dy * dy > max_r2) continue;

        const int px = static_cast<int>(std::floor(static_cast<double>(pt.x()) * inv_r)) - min_cell_x_;
        const int py = static_cast<int>(std::floor(static_cast<double>(pt.y()) * inv_r)) - min_cell_y_;
        if (px < 0 || px >= grid_width_ || py < 0 || py >= grid_height_) continue;

        ray_cells.clear();
        bresenhamRay(ox, oy, px, py, ray_cells);

        for (size_t j = 0; j + 1 < ray_cells.size(); ++j) {
          const int cx = ray_cells[j].first;
          const int cy = ray_cells[j].second;
          if (cx >= 0 && cx < grid_width_ && cy >= 0 && cy < grid_height_) {
            float& cell = log_odds_[static_cast<size_t>(cy) * static_cast<size_t>(grid_width_) + static_cast<size_t>(cx)];
            cell        = std::max(cell + cfg_.l_free, cfg_.l_min);
          }
        }

        float& end_cell = log_odds_[static_cast<size_t>(py) * static_cast<size_t>(grid_width_) + static_cast<size_t>(px)];
        end_cell        = std::min(end_cell + cfg_.l_occ, cfg_.l_max);
      }
    }

    void rebuildAllLocked(const std::vector<std::pair<int, Pose2D>>& optimized_poses) {
      built_poses_.clear();
      log_odds_.clear();
      grid_width_  = 0;
      grid_height_ = 0;

      std::vector<std::pair<Pose2D, PointCloud2D>> transformed;
      transformed.reserve(optimized_poses.size());

      double min_x = std::numeric_limits<double>::max();
      double max_x = -std::numeric_limits<double>::max();
      double min_y = std::numeric_limits<double>::max();
      double max_y = -std::numeric_limits<double>::max();

      PointCloud2D merged;
      for (const auto& [id, opt_pose] : optimized_poses) {
        auto it = keyframe_local_clouds_.find(id);
        if (it == keyframe_local_clouds_.end()) continue;

        PointCloud2D world_pts = transformCloud2D(it->second, opt_pose);
        min_x = std::min(min_x, opt_pose.x);
        max_x = std::max(max_x, opt_pose.x);
        min_y = std::min(min_y, opt_pose.y);
        max_y = std::max(max_y, opt_pose.y);
        for (const auto& p : world_pts) {
          min_x = std::min(min_x, static_cast<double>(p.x()));
          max_x = std::max(max_x, static_cast<double>(p.x()));
          min_y = std::min(min_y, static_cast<double>(p.y()));
          max_y = std::max(max_y, static_cast<double>(p.y()));
        }
        merged.insert(merged.end(), world_pts.begin(), world_pts.end());
        transformed.emplace_back(opt_pose, std::move(world_pts));
        built_poses_[id] = opt_pose;
      }

      if (transformed.empty()) {
        latest_global_cloud_.clear();
        return;
      }

      latest_global_cloud_ = voxelDownsample2D(merged, static_cast<float>(cfg_.global_voxel_size));

      ensureGridBoundsLocked(min_x, max_x, min_y, max_y);
      std::vector<std::pair<int, int>> ray_cells;
      ray_cells.reserve(512);
      for (const auto& [origin, pts] : transformed) {
        raycastKeyframeLocked(origin, pts, ray_cells);
      }
    }

    void integrateIncrementalLocked(const std::vector<std::pair<int, Pose2D>>& new_keyframes) {
      std::vector<std::pair<Pose2D, PointCloud2D>> transformed;
      transformed.reserve(new_keyframes.size());

      double min_x = std::numeric_limits<double>::max();
      double max_x = -std::numeric_limits<double>::max();
      double min_y = std::numeric_limits<double>::max();
      double max_y = -std::numeric_limits<double>::max();

      for (const auto& [id, opt_pose] : new_keyframes) {
        auto it = keyframe_local_clouds_.find(id);
        if (it == keyframe_local_clouds_.end()) continue;

        PointCloud2D world_pts = transformCloud2D(it->second, opt_pose);
        min_x = std::min(min_x, opt_pose.x);
        max_x = std::max(max_x, opt_pose.x);
        min_y = std::min(min_y, opt_pose.y);
        max_y = std::max(max_y, opt_pose.y);
        for (const auto& p : world_pts) {
          min_x = std::min(min_x, static_cast<double>(p.x()));
          max_x = std::max(max_x, static_cast<double>(p.x()));
          min_y = std::min(min_y, static_cast<double>(p.y()));
          max_y = std::max(max_y, static_cast<double>(p.y()));
        }
        latest_global_cloud_.insert(latest_global_cloud_.end(), world_pts.begin(), world_pts.end());
        transformed.emplace_back(opt_pose, std::move(world_pts));
        built_poses_[id] = opt_pose;
      }

      if (transformed.empty()) return;

      latest_global_cloud_ = voxelDownsample2D(latest_global_cloud_, static_cast<float>(cfg_.global_voxel_size));
      ensureGridBoundsLocked(min_x, max_x, min_y, max_y);

      std::vector<std::pair<int, int>> ray_cells;
      ray_cells.reserve(512);
      for (const auto& [origin, pts] : transformed) {
        raycastKeyframeLocked(origin, pts, ray_cells);
      }
    }

    grid_map_data_t convertLogOddsToGridLocked() const {
      grid_map_data_t grid;
      grid.resolution = cfg_.grid_resolution;
      grid.width      = grid_width_;
      grid.height     = grid_height_;
      grid.origin_x   = static_cast<double>(min_cell_x_) * cfg_.grid_resolution;
      grid.origin_y   = static_cast<double>(min_cell_y_) * cfg_.grid_resolution;
      grid.origin_z   = 0.0;
      grid.data.resize(log_odds_.size());

      for (size_t i = 0; i < log_odds_.size(); ++i) {
        const float l = log_odds_[i];
        if (std::abs(l) < 1e-4f) {
          grid.data[i] = -1;
        } else {
          const float prob = 1.0f / (1.0f + std::exp(-l));
          const int val    = static_cast<int>(prob * 100.0f);
          grid.data[i]     = static_cast<int8_t>(std::clamp(val, 0, 100));
        }
      }
      return grid;
    }
  };

} // namespace simple_slam
