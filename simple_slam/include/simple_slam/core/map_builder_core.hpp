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
    double z_min_filter      = 0.1;
    double z_max_filter      = 1.5;
    double grid_padding      = 1.0;

    double l_occ  = std::log(0.7 / 0.3);
    double l_free = std::log(0.3 / 0.7);
    double l_max  = 100.0;
    double l_min  = -100.0;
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
    explicit MapBuilderCore(const map_builder_config_t& config = map_builder_config_t()) : cfg_(config) {}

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

    map_build_result_t buildMap(const std::vector<std::pair<int, Eigen::Matrix4d>>& optimized_poses) {
      std::lock_guard<std::mutex> lock(mtx_);
      map_build_result_t result;

      if (keyframe_clouds_.empty() || optimized_poses.empty()) {
        return result;
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr global_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      std::vector<Eigen::Vector3d> frame_origins;
      std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> transformed_clouds;
      frame_origins.reserve(optimized_poses.size());
      transformed_clouds.reserve(optimized_poses.size());

      for (const auto& [id, opt_pose] : optimized_poses) {
        auto cloud_it = keyframe_clouds_.find(id);
        if (cloud_it == keyframe_clouds_.end()) {
          continue;
        }

        frame_origins.push_back(opt_pose.block<3, 1>(0, 3));

        Eigen::Matrix4d correction_transform = opt_pose * keyframe_raw_poses_[id].inverse();

        pcl::PointCloud<pcl::PointXYZ>::Ptr transformed_cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::transformPointCloud(*(cloud_it->second), *transformed_cloud, correction_transform);

        transformed_clouds.push_back(transformed_cloud);
        *global_cloud += *transformed_cloud;
      }

      if (transformed_clouds.empty()) {
        return result;
      }

      pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_global_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::VoxelGrid<pcl::PointXYZ> voxel_filter;
      voxel_filter.setLeafSize(cfg_.global_voxel_size, cfg_.global_voxel_size, cfg_.global_voxel_size);
      voxel_filter.setInputCloud(global_cloud);
      voxel_filter.filter(*filtered_global_cloud);

      latest_global_cloud_ = filtered_global_cloud;

      grid_map_data_t grid = build2DGridMapWithBayes(transformed_clouds, frame_origins);
      if (!grid.empty()) {
        latest_grid_map_ = grid;
      }

      result.updated      = true;
      result.global_cloud = filtered_global_cloud;
      result.grid_map     = grid;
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
    map_builder_config_t cfg_;
    mutable std::mutex mtx_;

    std::map<int, pcl::PointCloud<pcl::PointXYZ>::Ptr> keyframe_clouds_;
    std::map<int, Eigen::Matrix4d> keyframe_raw_poses_;

    pcl::PointCloud<pcl::PointXYZ>::Ptr latest_global_cloud_{new pcl::PointCloud<pcl::PointXYZ>()};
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

    grid_map_data_t build2DGridMapWithBayes(const std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr>& transformed_clouds,
                                            const std::vector<Eigen::Vector3d>& frame_origins) const {
      grid_map_data_t grid;
      if (transformed_clouds.empty()) return grid;

      bool has_valid_pt = false;
      float min_x       = std::numeric_limits<float>::max();
      float max_x       = -std::numeric_limits<float>::max();
      float min_y       = std::numeric_limits<float>::max();
      float max_y       = -std::numeric_limits<float>::max();

      for (const auto& cloud : transformed_clouds) {
        for (const auto& pt : cloud->points) {
          if (pt.z < cfg_.z_min_filter || pt.z > cfg_.z_max_filter) continue;
          has_valid_pt = true;
          if (pt.x < min_x) min_x = pt.x;
          if (pt.x > max_x) max_x = pt.x;
          if (pt.y < min_y) min_y = pt.y;
          if (pt.y > max_y) max_y = pt.y;
        }
      }

      if (!has_valid_pt) return grid;

      min_x -= static_cast<float>(cfg_.grid_padding);
      max_x += static_cast<float>(cfg_.grid_padding);
      min_y -= static_cast<float>(cfg_.grid_padding);
      max_y += static_cast<float>(cfg_.grid_padding);

      int width  = static_cast<int>(std::ceil((max_x - min_x) / cfg_.grid_resolution));
      int height = static_cast<int>(std::ceil((max_y - min_y) / cfg_.grid_resolution));

      if (width <= 0 || height <= 0) return grid;

      std::vector<double> log_odds_map(static_cast<size_t>(width) * height, 0.0);
      std::vector<std::pair<int, int>> ray_cells;

      for (size_t i = 0; i < transformed_clouds.size(); ++i) {
        const auto& cloud  = transformed_clouds[i];
        const auto& origin = frame_origins[i];

        int origin_x = static_cast<int>(std::floor((origin.x() - min_x) / cfg_.grid_resolution));
        int origin_y = static_cast<int>(std::floor((origin.y() - min_y) / cfg_.grid_resolution));

        for (const auto& pt : cloud->points) {
          if (pt.z < cfg_.z_min_filter || pt.z > cfg_.z_max_filter) continue;

          int pt_x = static_cast<int>(std::floor((pt.x - min_x) / cfg_.grid_resolution));
          int pt_y = static_cast<int>(std::floor((pt.y - min_y) / cfg_.grid_resolution));

          if (pt_x < 0 || pt_x >= width || pt_y < 0 || pt_y >= height) continue;

          ray_cells.clear();
          bresenhamRay(origin_x, origin_y, pt_x, pt_y, ray_cells);

          for (size_t j = 0; j + 1 < ray_cells.size(); ++j) {
            int cx = ray_cells[j].first;
            int cy = ray_cells[j].second;
            if (cx >= 0 && cx < width && cy >= 0 && cy < height) {
              int idx           = cy * width + cx;
              log_odds_map[idx] = std::max(log_odds_map[idx] + cfg_.l_free, cfg_.l_min);
            }
          }

          int end_idx           = pt_y * width + pt_x;
          log_odds_map[end_idx] = std::min(log_odds_map[end_idx] + cfg_.l_occ, cfg_.l_max);
        }
      }

      grid.resolution = cfg_.grid_resolution;
      grid.width      = width;
      grid.height     = height;
      grid.origin_x   = min_x;
      grid.origin_y   = min_y;
      grid.origin_z   = 0.0;
      grid.data.resize(log_odds_map.size());

      for (size_t i = 0; i < log_odds_map.size(); ++i) {
        double l = log_odds_map[i];
        if (std::abs(l) < 1e-5) {
          grid.data[i] = -1;
        } else {
          double prob  = 1.0 / (1.0 + std::exp(-l));
          int val      = static_cast<int>(prob * 100.0);
          grid.data[i] = static_cast<int8_t>(std::clamp(val, 0, 100));
        }
      }

      return grid;
    }
  };

} // namespace simple_slam