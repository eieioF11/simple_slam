#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

#include <Eigen/Dense>

namespace simple_slam {

  inline double normalizeAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
  }

  struct Pose2D {
    double x     = 0.0;
    double y     = 0.0;
    double theta = 0.0;

    Pose2D() = default;
    Pose2D(double x_, double y_, double theta_) : x(x_), y(y_), theta(normalizeAngle(theta_)) {}

    static Pose2D identity() { return Pose2D(0.0, 0.0, 0.0); }

    Pose2D compose(const Pose2D& delta) const {
      const double c = std::cos(theta);
      const double s = std::sin(theta);
      return Pose2D(x + c * delta.x - s * delta.y, y + s * delta.x + c * delta.y, normalizeAngle(theta + delta.theta));
    }

    Pose2D inverse() const {
      const double c = std::cos(theta);
      const double s = std::sin(theta);
      return Pose2D(-(c * x + s * y), s * x - c * y, normalizeAngle(-theta));
    }

    Pose2D between(const Pose2D& other) const { return inverse().compose(other); }

    Eigen::Vector2f transformPoint(const Eigen::Vector2f& p) const {
      const float c = static_cast<float>(std::cos(theta));
      const float s = static_cast<float>(std::sin(theta));
      return Eigen::Vector2f(c * p.x() - s * p.y() + static_cast<float>(x), s * p.x() + c * p.y() + static_cast<float>(y));
    }

    Eigen::Vector2d transformPoint(const Eigen::Vector2d& p) const {
      const double c = std::cos(theta);
      const double s = std::sin(theta);
      return Eigen::Vector2d(c * p.x() - s * p.y() + x, s * p.x() + c * p.y() + y);
    }

    Eigen::Matrix3d toMatrix3d() const {
      const double c  = std::cos(theta);
      const double s  = std::sin(theta);
      Eigen::Matrix3d T = Eigen::Matrix3d::Identity();
      T(0, 0)         = c;
      T(0, 1)         = -s;
      T(0, 2)         = x;
      T(1, 0)         = s;
      T(1, 1)         = c;
      T(1, 2)         = y;
      return T;
    }

    Eigen::Matrix4d toMatrix4d() const {
      const double c    = std::cos(theta);
      const double s    = std::sin(theta);
      Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
      T(0, 0)           = c;
      T(0, 1)           = -s;
      T(0, 3)           = x;
      T(1, 0)           = s;
      T(1, 1)           = c;
      T(1, 3)           = y;
      return T;
    }

    static Pose2D fromMatrix4d(const Eigen::Matrix4d& T) { return Pose2D(T(0, 3), T(1, 3), std::atan2(T(1, 0), T(0, 0))); }

    static double quatToYaw(double qx, double qy, double qz, double qw) {
      const double siny_cosp = 2.0 * (qw * qz + qx * qy);
      const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
      return std::atan2(siny_cosp, cosy_cosp);
    }

    static void yawToQuat(double yaw, double& qx, double& qy, double& qz, double& qw) {
      qx = 0.0;
      qy = 0.0;
      qz = std::sin(0.5 * yaw);
      qw = std::cos(0.5 * yaw);
    }
  };

  using PointCloud2D = std::vector<Eigen::Vector2f>;

  struct ScanPoint2D {
    float x        = 0.0f;
    float y        = 0.0f;
    float rel_time = 0.0f; // seconds from scan start
  };

  struct ImuData2D {
    double timestamp     = 0.0;
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
  };

  inline PointCloud2D transformCloud2D(const PointCloud2D& in, const Pose2D& pose) {
    PointCloud2D out;
    out.reserve(in.size());
    const float c  = static_cast<float>(std::cos(pose.theta));
    const float s  = static_cast<float>(std::sin(pose.theta));
    const float tx = static_cast<float>(pose.x);
    const float ty = static_cast<float>(pose.y);
    for (const auto& p : in) {
      out.emplace_back(c * p.x() - s * p.y() + tx, s * p.x() + c * p.y() + ty);
    }
    return out;
  }

  inline uint64_t packCellKey2D(int32_t ix, int32_t iy) {
    return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) | static_cast<uint64_t>(static_cast<uint32_t>(iy));
  }

  inline PointCloud2D voxelDownsample2D(const PointCloud2D& in, float leaf_size) {
    if (in.empty() || leaf_size <= 1e-5f) return in;

    struct Accum {
      float sx  = 0.0f;
      float sy  = 0.0f;
      int count = 0;
    };

    const float inv_leaf = 1.0f / leaf_size;
    std::unordered_map<uint64_t, Accum> cells;
    cells.reserve(in.size());

    for (const auto& p : in) {
      if (!std::isfinite(p.x()) || !std::isfinite(p.y())) continue;
      const int32_t ix = static_cast<int32_t>(std::floor(p.x() * inv_leaf));
      const int32_t iy = static_cast<int32_t>(std::floor(p.y() * inv_leaf));
      auto& acc        = cells[packCellKey2D(ix, iy)];
      acc.sx += p.x();
      acc.sy += p.y();
      acc.count += 1;
    }

    PointCloud2D out;
    out.reserve(cells.size());
    for (const auto& kv : cells) {
      const float inv_n = 1.0f / static_cast<float>(kv.second.count);
      out.emplace_back(kv.second.sx * inv_n, kv.second.sy * inv_n);
    }
    return out;
  }

  inline PointCloud2D radiusOutlierFilter2D(const PointCloud2D& in, float radius, int min_neighbors) {
    if (in.empty() || radius <= 1e-5f || min_neighbors <= 0) return in;

    const float inv_cell = 1.0f / radius;
    const float r2       = radius * radius;
    std::unordered_map<uint64_t, std::vector<size_t>> grid;
    grid.reserve(in.size());

    for (size_t i = 0; i < in.size(); ++i) {
      const int32_t ix = static_cast<int32_t>(std::floor(in[i].x() * inv_cell));
      const int32_t iy = static_cast<int32_t>(std::floor(in[i].y() * inv_cell));
      grid[packCellKey2D(ix, iy)].push_back(i);
    }

    PointCloud2D out;
    out.reserve(in.size());
    for (size_t i = 0; i < in.size(); ++i) {
      const auto& p    = in[i];
      const int32_t ix = static_cast<int32_t>(std::floor(p.x() * inv_cell));
      const int32_t iy = static_cast<int32_t>(std::floor(p.y() * inv_cell));
      int neighbors    = 0;

      for (int32_t dx = -1; dx <= 1 && neighbors < min_neighbors; ++dx) {
        for (int32_t dy = -1; dy <= 1 && neighbors < min_neighbors; ++dy) {
          auto it = grid.find(packCellKey2D(ix + dx, iy + dy));
          if (it == grid.end()) continue;
          for (size_t idx : it->second) {
            if (idx == i) continue;
            if ((in[idx] - p).squaredNorm() <= r2) {
              ++neighbors;
              if (neighbors >= min_neighbors) break;
            }
          }
        }
      }
      if (neighbors >= min_neighbors) {
        out.push_back(p);
      }
    }
    return out;
  }

  // Lightweight O(1) expected-time 2D spatial hash grid (replaces PCL KdTreeFLANN for 2D)
  class SpatialHashGrid2D {
  public:
    SpatialHashGrid2D() = default;

    void build(const PointCloud2D& pts, float cell_size) {
      points_    = pts;
      cell_size_ = std::max(cell_size, 0.02f);
      inv_cell_  = 1.0f / cell_size_;
      grid_.clear();
      grid_.reserve(points_.size());

      for (size_t i = 0; i < points_.size(); ++i) {
        const int32_t ix = static_cast<int32_t>(std::floor(points_[i].x() * inv_cell_));
        const int32_t iy = static_cast<int32_t>(std::floor(points_[i].y() * inv_cell_));
        grid_[packCellKey2D(ix, iy)].push_back(static_cast<uint32_t>(i));
      }
    }

    bool empty() const { return points_.empty(); }
    size_t size() const { return points_.size(); }
    float cellSize() const { return cell_size_; }
    const PointCloud2D& points() const { return points_; }

    // Finds up to 2 nearest neighbors within max_dist (returns count: 0, 1, or 2)
    int findTwoNearest(const Eigen::Vector2f& query, float max_dist, Eigen::Vector2f& n1, Eigen::Vector2f& n2, float& d1_sq) const {
      if (points_.empty()) return 0;

      const float max_d2 = max_dist * max_dist;
      const int32_t cx   = static_cast<int32_t>(std::floor(query.x() * inv_cell_));
      const int32_t cy   = static_cast<int32_t>(std::floor(query.y() * inv_cell_));
      const int32_t rad  = std::max(1, static_cast<int32_t>(std::ceil(max_dist * inv_cell_)));

      float best1_d2  = max_d2;
      float best2_d2  = max_d2;
      int best1_idx   = -1;
      int best2_idx   = -1;

      for (int32_t dx = -rad; dx <= rad; ++dx) {
        for (int32_t dy = -rad; dy <= rad; ++dy) {
          auto it = grid_.find(packCellKey2D(cx + dx, cy + dy));
          if (it == grid_.end()) continue;
          for (uint32_t idx : it->second) {
            const float d2 = (points_[idx] - query).squaredNorm();
            if (d2 < best1_d2) {
              best2_d2  = best1_d2;
              best2_idx = best1_idx;
              best1_d2  = d2;
              best1_idx = static_cast<int>(idx);
            } else if (d2 < best2_d2) {
              best2_d2  = d2;
              best2_idx = static_cast<int>(idx);
            }
          }
        }
      }

      if (best1_idx < 0) return 0;
      n1    = points_[static_cast<size_t>(best1_idx)];
      d1_sq = best1_d2;
      if (best2_idx < 0) return 1;
      n2 = points_[static_cast<size_t>(best2_idx)];
      return 2;
    }

    bool findNearest(const Eigen::Vector2f& query, float max_dist, float& out_d_sq) const {
      Eigen::Vector2f n1, n2;
      return findTwoNearest(query, max_dist, n1, n2, out_d_sq) > 0;
    }

  private:
    PointCloud2D points_;
    float cell_size_ = 0.25f;
    float inv_cell_  = 4.0f;
    std::unordered_map<uint64_t, std::vector<uint32_t>> grid_;
  };

  struct Icp2DConfig {
    int max_iterations          = 25;
    double max_corr_dist        = 0.5;
    double trans_epsilon        = 1e-4;
    double rot_epsilon          = 1e-4;
    double huber_delta          = 0.15;
    double lm_damping           = 1e-3;
    double max_line_seg_dist    = 0.35;
    bool use_point_to_line      = true;
    int min_correspondences     = 10;
  };

  struct Icp2DResult {
    Pose2D pose;
    double rmse         = std::numeric_limits<double>::infinity();
    double inlier_ratio = 0.0;
    int inlier_count    = 0;
    int iterations      = 0;
    bool converged      = false;
  };

  // Fast 2D SE(2) Point-to-Line + Point-to-Point hybrid Gauss-Newton / LM ICP
  inline Icp2DResult alignPointToLineICP2D(const PointCloud2D& source, const SpatialHashGrid2D& target_grid, const Pose2D& init_pose,
                                           const Icp2DConfig& cfg = Icp2DConfig()) {
    Icp2DResult res;
    res.pose = init_pose;
    if (source.empty() || target_grid.empty()) return res;

    Pose2D cur = init_pose;
    const float max_corr_f = static_cast<float>(cfg.max_corr_dist);
    const float max_seg_d2 = static_cast<float>(cfg.max_line_seg_dist * cfg.max_line_seg_dist);

    for (int iter = 0; iter < cfg.max_iterations; ++iter) {
      res.iterations = iter + 1;

      const double c = std::cos(cur.theta);
      const double s = std::sin(cur.theta);

      Eigen::Matrix3d H = Eigen::Matrix3d::Zero();
      Eigen::Vector3d b = Eigen::Vector3d::Zero();
      double err_sq_sum = 0.0;
      int corr_cnt      = 0;

      for (const auto& sp : source) {
        const double px = static_cast<double>(sp.x());
        const double py = static_cast<double>(sp.y());
        const double wx = c * px - s * py + cur.x;
        const double wy = s * px + c * py + cur.y;

        Eigen::Vector2f n1, n2;
        float d1_sq = 0.0f;
        int found   = target_grid.findTwoNearest(Eigen::Vector2f(static_cast<float>(wx), static_cast<float>(wy)), max_corr_f, n1, n2, d1_sq);
        if (found == 0) continue;

        // Derivative of transformed point w.r.t. theta: [-s*px - c*py, c*px - s*py]
        const double dwx_dth = -s * px - c * py;
        const double dwy_dth = c * px - s * py;

        bool used_line = false;
        if (cfg.use_point_to_line && found == 2) {
          const Eigen::Vector2f seg = n2 - n1;
          const float seg_d2        = seg.squaredNorm();
          if (seg_d2 > 1e-6f && seg_d2 <= max_seg_d2) {
            const float inv_len = 1.0f / std::sqrt(seg_d2);
            const double nx     = static_cast<double>(-seg.y() * inv_len);
            const double ny     = static_cast<double>(seg.x() * inv_len);

            const double rx = wx - static_cast<double>(n1.x());
            const double ry = wy - static_cast<double>(n1.y());
            const double e  = nx * rx + ny * ry;
            const double ae = std::abs(e);

            if (ae <= cfg.max_corr_dist) {
              const double w = (ae <= cfg.huber_delta) ? 1.0 : (cfg.huber_delta / ae);
              Eigen::RowVector3d J;
              J(0) = nx;
              J(1) = ny;
              J(2) = nx * dwx_dth + ny * dwy_dth;

              H.noalias() += w * (J.transpose() * J);
              b.noalias() += w * (J.transpose() * e);
              err_sq_sum += e * e;
              ++corr_cnt;
              used_line = true;
            }
          }
        }

        if (!used_line) {
          const double ex = wx - static_cast<double>(n1.x());
          const double ey = wy - static_cast<double>(n1.y());
          const double d  = std::sqrt(ex * ex + ey * ey);
          const double w  = (d <= cfg.huber_delta || d < 1e-9) ? 1.0 : (cfg.huber_delta / d);

          Eigen::Matrix<double, 2, 3> J;
          J(0, 0) = 1.0;
          J(0, 1) = 0.0;
          J(0, 2) = dwx_dth;
          J(1, 0) = 0.0;
          J(1, 1) = 1.0;
          J(1, 2) = dwy_dth;

          const Eigen::Vector2d e_vec(ex, ey);
          H.noalias() += w * (J.transpose() * J);
          b.noalias() += w * (J.transpose() * e_vec);
          err_sq_sum += ex * ex + ey * ey;
          ++corr_cnt;
        }
      }

      if (corr_cnt < cfg.min_correspondences) {
        res.inlier_count = corr_cnt;
        res.inlier_ratio = static_cast<double>(corr_cnt) / static_cast<double>(source.size());
        res.pose         = cur;
        res.converged    = false;
        return res;
      }

      // Mild LM damping for numerical stability (e.g. featureless corridors)
      H(0, 0) += cfg.lm_damping * (1.0 + H(0, 0));
      H(1, 1) += cfg.lm_damping * (1.0 + H(1, 1));
      H(2, 2) += cfg.lm_damping * (1.0 + H(2, 2));

      Eigen::Vector3d dx = H.ldlt().solve(-b);
      if (!dx.allFinite()) break;

      // Clamp per-iteration step to avoid divergence
      const double step_xy = std::hypot(dx(0), dx(1));
      if (step_xy > 0.5) {
        dx(0) *= (0.5 / step_xy);
        dx(1) *= (0.5 / step_xy);
      }
      dx(2) = std::clamp(dx(2), -0.35, 0.35);

      cur.x += dx(0);
      cur.y += dx(1);
      cur.theta = normalizeAngle(cur.theta + dx(2));

      res.inlier_count = corr_cnt;
      res.inlier_ratio = static_cast<double>(corr_cnt) / static_cast<double>(source.size());
      res.rmse         = std::sqrt(err_sq_sum / static_cast<double>(corr_cnt));

      if (step_xy < cfg.trans_epsilon && std::abs(dx(2)) < cfg.rot_epsilon) {
        res.converged = true;
        break;
      }
    }

    // Recompute final Euclidean point-to-point inlier metrics against target grid
    double final_d2_sum = 0.0;
    int final_inliers   = 0;
    const float eval_c  = static_cast<float>(std::cos(cur.theta));
    const float eval_s  = static_cast<float>(std::sin(cur.theta));
    const float eval_tx = static_cast<float>(cur.x);
    const float eval_ty = static_cast<float>(cur.y);
    for (const auto& sp : source) {
      Eigen::Vector2f wp(eval_c * sp.x() - eval_s * sp.y() + eval_tx, eval_s * sp.x() + eval_c * sp.y() + eval_ty);
      float d2 = 0.0f;
      if (target_grid.findNearest(wp, max_corr_f, d2)) {
        final_d2_sum += static_cast<double>(d2);
        ++final_inliers;
      }
    }

    res.pose         = cur;
    res.inlier_count = final_inliers;
    res.inlier_ratio = static_cast<double>(final_inliers) / static_cast<double>(source.size());
    res.rmse         = (final_inliers > 0) ? std::sqrt(final_d2_sum / static_cast<double>(final_inliers))
                                           : std::numeric_limits<double>::infinity();
    res.converged    = res.converged || (final_inliers >= cfg.min_correspondences);
    return res;
  }

  // Lightweight 2D correlative coarse scan matcher (rasterized likelihood field + (x, y, yaw) grid search)
  struct Correlative2DConfig {
    double grid_resolution = 0.10;
    double search_xy       = 1.5;   // +/- meters
    double search_yaw      = 0.52;  // +/- radians (~30 deg)
    double yaw_step        = 0.087; // ~5 deg
    double xy_step         = 0.15;
    int blur_radius_cells  = 2;
  };

  struct Correlative2DResult {
    Pose2D best_pose;
    double score = 0.0; // normalized [0, 1]
    bool valid   = false;
  };

  inline Correlative2DResult correlativeSearch2D(const PointCloud2D& source, const PointCloud2D& target, const Pose2D& center_pose,
                                                 const Correlative2DConfig& cfg = Correlative2DConfig()) {
    Correlative2DResult res;
    res.best_pose = center_pose;
    if (source.empty() || target.empty()) return res;

    const float res_f = static_cast<float>(std::max(cfg.grid_resolution, 0.03));
    const float inv_r = 1.0f / res_f;

    float min_x = std::numeric_limits<float>::max();
    float max_x = -std::numeric_limits<float>::max();
    float min_y = std::numeric_limits<float>::max();
    float max_y = -std::numeric_limits<float>::max();
    for (const auto& p : target) {
      min_x = std::min(min_x, p.x());
      max_x = std::max(max_x, p.x());
      min_y = std::min(min_y, p.y());
      max_y = std::max(max_y, p.y());
    }

    const float pad = res_f * static_cast<float>(cfg.blur_radius_cells + 2);
    min_x -= pad;
    min_y -= pad;
    max_x += pad;
    max_y += pad;

    const int w = static_cast<int>(std::ceil((max_x - min_x) * inv_r)) + 1;
    const int h = static_cast<int>(std::ceil((max_y - min_y) * inv_r)) + 1;
    if (w <= 0 || h <= 0 || static_cast<size_t>(w) * static_cast<size_t>(h) > 4000000U) {
      return res;
    }

    // Build small blurred lookup table (uint8 [0..255]) — tiny memory footprint for Pi 4
    std::vector<uint8_t> lut(static_cast<size_t>(w) * static_cast<size_t>(h), 0);
    const int br = std::max(1, cfg.blur_radius_cells);
    std::vector<uint8_t> kernel(static_cast<size_t>((2 * br + 1) * (2 * br + 1)));
    const double sigma = std::max(0.8, 0.5 * static_cast<double>(br));
    for (int dy = -br; dy <= br; ++dy) {
      for (int dx = -br; dx <= br; ++dx) {
        double val = std::exp(-(dx * dx + dy * dy) / (2.0 * sigma * sigma));
        kernel[static_cast<size_t>((dy + br) * (2 * br + 1) + (dx + br))] = static_cast<uint8_t>(std::round(val * 255.0));
      }
    }

    for (const auto& p : target) {
      const int cx = static_cast<int>(std::floor((p.x() - min_x) * inv_r));
      const int cy = static_cast<int>(std::floor((p.y() - min_y) * inv_r));
      for (int dy = -br; dy <= br; ++dy) {
        const int ny = cy + dy;
        if (ny < 0 || ny >= h) continue;
        for (int dx = -br; dx <= br; ++dx) {
          const int nx = cx + dx;
          if (nx < 0 || nx >= w) continue;
          const uint8_t kv = kernel[static_cast<size_t>((dy + br) * (2 * br + 1) + (dx + br))];
          uint8_t& cell    = lut[static_cast<size_t>(ny) * static_cast<size_t>(w) + static_cast<size_t>(nx)];
          if (kv > cell) cell = kv;
        }
      }
    }

    // Subsample source if large to keep search < 3ms on Pi 4
    PointCloud2D src_sub;
    const size_t stride = (source.size() > 180) ? (source.size() / 180) : 1;
    src_sub.reserve((source.size() + stride - 1) / stride);
    for (size_t i = 0; i < source.size(); i += stride) {
      src_sub.push_back(source[i]);
    }

    const int n_yaw = std::max(0, static_cast<int>(std::round(cfg.search_yaw / std::max(cfg.yaw_step, 1e-3))));
    const int n_xy  = std::max(0, static_cast<int>(std::round(cfg.search_xy / std::max(cfg.xy_step, 1e-3))));

    uint64_t best_raw_score = 0;
    Pose2D best_pose        = center_pose;

    std::vector<Eigen::Vector2f> rot_pts(src_sub.size());

    for (int iyaw = -n_yaw; iyaw <= n_yaw; ++iyaw) {
      const double yaw = normalizeAngle(center_pose.theta + static_cast<double>(iyaw) * cfg.yaw_step);
      const float c    = static_cast<float>(std::cos(yaw));
      const float s    = static_cast<float>(std::sin(yaw));
      for (size_t i = 0; i < src_sub.size(); ++i) {
        rot_pts[i].x() = c * src_sub[i].x() - s * src_sub[i].y();
        rot_pts[i].y() = s * src_sub[i].x() + c * src_sub[i].y();
      }

      for (int ix = -n_xy; ix <= n_xy; ++ix) {
        const float tx = static_cast<float>(center_pose.x + static_cast<double>(ix) * cfg.xy_step);
        for (int iy = -n_xy; iy <= n_xy; ++iy) {
          const float ty = static_cast<float>(center_pose.y + static_cast<double>(iy) * cfg.xy_step);

          uint64_t score = 0;
          for (const auto& rp : rot_pts) {
            const int gx = static_cast<int>(std::floor((rp.x() + tx - min_x) * inv_r));
            const int gy = static_cast<int>(std::floor((rp.y() + ty - min_y) * inv_r));
            if (gx >= 0 && gx < w && gy >= 0 && gy < h) {
              score += lut[static_cast<size_t>(gy) * static_cast<size_t>(w) + static_cast<size_t>(gx)];
            }
          }

          if (score > best_raw_score) {
            best_raw_score = score;
            best_pose      = Pose2D(tx, ty, yaw);
          }
        }
      }
    }

    res.best_pose = best_pose;
    res.score     = static_cast<double>(best_raw_score) / (255.0 * static_cast<double>(src_sub.size()));
    res.valid     = best_raw_score > 0;
    return res;
  }

} // namespace simple_slam
