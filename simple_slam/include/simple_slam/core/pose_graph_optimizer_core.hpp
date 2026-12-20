#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include "simple_slam/core/types_2d.hpp"

namespace simple_slam {

  struct pose_graph_config_t {
    int max_iterations          = 15;
    double convergence_eps      = 1e-4;
    double lm_damping           = 1e-4;
    double odom_sigma_xy        = 0.05; // [m]
    double odom_sigma_yaw       = 0.03; // [rad]
    double invalid_odom_sigma   = 2.0;  // relaxed weight when frontend ICP flagged invalid
    double loop_sigma_xy        = 0.03; // [m]
    double loop_sigma_yaw       = 0.02; // [rad]
    double loop_huber_delta     = 2.0;  // Mahalanobis threshold for Huber kernel on loop edges
    int periodic_optimize_every = 0;    // 0 = optimize only when loop closure exists
  };

  struct pose_graph_result_t {
    bool updated              = false;
    bool ignored_missing_node = false;
    bool optimized_graph      = false;
    int iterations            = 0;
    double final_cost         = 0.0;
    Pose2D map_to_odom        = Pose2D::identity();
    std::map<int, Pose2D> optimized_poses;
  };

  class PoseGraphCore {
  public:
    explicit PoseGraphCore(const pose_graph_config_t& config = pose_graph_config_t()) : cfg_(config) {}

    pose_graph_result_t addOdometry(int kf_id, const Pose2D& raw_pose, bool is_odom_valid = true) {
      std::lock_guard<std::mutex> lock(mtx_);
      pose_graph_result_t result;

      if (vertices_.empty()) {
        vertices_[kf_id]  = raw_pose;
        raw_poses_[kf_id] = raw_pose;
        anchor_id_        = kf_id;
        last_kf_id_       = kf_id;
        map_to_odom_      = Pose2D::identity();

        result.updated         = true;
        result.map_to_odom     = map_to_odom_;
        result.optimized_poses = vertices_;
        return result;
      }

      if (vertices_.count(kf_id) > 0) {
        return result;
      }

      const Pose2D& prev_raw = raw_poses_[last_kf_id_];
      const Pose2D& prev_opt = vertices_[last_kf_id_];
      const Pose2D rel_odom  = prev_raw.between(raw_pose);

      // Propagate initial estimate in map frame using previous optimized pose
      vertices_[kf_id]  = prev_opt.compose(rel_odom);
      raw_poses_[kf_id] = raw_pose;

      Edge2D edge;
      edge.from_id = last_kf_id_;
      edge.to_id   = kf_id;
      edge.meas    = rel_odom;
      edge.is_loop = false;
      if (is_odom_valid) {
        edge.info_xy  = 1.0 / (cfg_.odom_sigma_xy * cfg_.odom_sigma_xy);
        edge.info_yaw = 1.0 / (cfg_.odom_sigma_yaw * cfg_.odom_sigma_yaw);
      } else {
        edge.info_xy  = 1.0 / (cfg_.invalid_odom_sigma * cfg_.invalid_odom_sigma);
        edge.info_yaw = 1.0 / (cfg_.invalid_odom_sigma * cfg_.invalid_odom_sigma);
      }
      edges_.push_back(edge);

      last_kf_id_ = kf_id;
      ++nodes_since_opt_;

      // Pure odometry chain without loops already has zero residual; only run sparse solver if loops exist
      if (has_loop_closure_ && cfg_.periodic_optimize_every > 0 && nodes_since_opt_ >= cfg_.periodic_optimize_every) {
        optimizeLocked(result);
        nodes_since_opt_ = 0;
      }

      map_to_odom_ = vertices_[last_kf_id_].compose(raw_poses_[last_kf_id_].inverse());

      result.updated         = true;
      result.map_to_odom     = map_to_odom_;
      result.optimized_poses = vertices_;
      return result;
    }

    pose_graph_result_t addLoopClosure(int loop_target_id, int current_id, const Pose2D& relative_pose) {
      std::lock_guard<std::mutex> lock(mtx_);
      pose_graph_result_t result;

      if (vertices_.count(loop_target_id) == 0 || vertices_.count(current_id) == 0) {
        result.ignored_missing_node = true;
        return result;
      }

      Edge2D edge;
      edge.from_id  = loop_target_id;
      edge.to_id    = current_id;
      edge.meas     = relative_pose;
      edge.is_loop  = true;
      edge.info_xy  = 1.0 / (cfg_.loop_sigma_xy * cfg_.loop_sigma_xy);
      edge.info_yaw = 1.0 / (cfg_.loop_sigma_yaw * cfg_.loop_sigma_yaw);
      edges_.push_back(edge);

      has_loop_closure_ = true;
      optimizeLocked(result);
      nodes_since_opt_ = 0;

      if (last_kf_id_ >= 0 && vertices_.count(last_kf_id_) > 0) {
        map_to_odom_ = vertices_[last_kf_id_].compose(raw_poses_[last_kf_id_].inverse());
      }

      result.updated         = true;
      result.map_to_odom     = map_to_odom_;
      result.optimized_poses = vertices_;
      return result;
    }

    Pose2D getMapToOdom() const {
      std::lock_guard<std::mutex> lock(mtx_);
      return map_to_odom_;
    }

    size_t getVertexCount() const {
      std::lock_guard<std::mutex> lock(mtx_);
      return vertices_.size();
    }

    size_t getEdgeCount() const {
      std::lock_guard<std::mutex> lock(mtx_);
      return edges_.size();
    }

  private:
    struct Edge2D {
      int from_id     = -1;
      int to_id       = -1;
      Pose2D meas     = Pose2D::identity();
      double info_xy  = 400.0;
      double info_yaw = 1000.0;
      bool is_loop    = false;
    };

    pose_graph_config_t cfg_;
    mutable std::mutex mtx_;

    std::map<int, Pose2D> vertices_;
    std::map<int, Pose2D> raw_poses_;
    std::vector<Edge2D> edges_;
    int anchor_id_        = -1;
    int last_kf_id_       = -1;
    bool has_loop_closure_ = false;
    int nodes_since_opt_  = 0;
    Pose2D map_to_odom_   = Pose2D::identity();

    double computeCost(const std::vector<Pose2D>& poses, const std::vector<std::pair<int, int>>& edge_indices) const {
      double cost = 0.0;
      for (size_t k = 0; k < edges_.size(); ++k) {
        const auto& e   = edges_[k];
        const Pose2D& a = poses[static_cast<size_t>(edge_indices[k].first)];
        const Pose2D& b = poses[static_cast<size_t>(edge_indices[k].second)];

        const double c  = std::cos(a.theta);
        const double s  = std::sin(a.theta);
        const double dx = b.x - a.x;
        const double dy = b.y - a.y;
        const double ex = (c * dx + s * dy) - e.meas.x;
        const double ey = (-s * dx + c * dy) - e.meas.y;
        const double et = normalizeAngle(normalizeAngle(b.theta - a.theta) - e.meas.theta);

        const double sq_mahal = e.info_xy * (ex * ex + ey * ey) + e.info_yaw * (et * et);
        if (e.is_loop && cfg_.loop_huber_delta > 0.0) {
          const double r = std::sqrt(std::max(0.0, sq_mahal));
          if (r <= cfg_.loop_huber_delta) {
            cost += 0.5 * sq_mahal;
          } else {
            cost += cfg_.loop_huber_delta * (r - 0.5 * cfg_.loop_huber_delta);
          }
        } else {
          cost += 0.5 * sq_mahal;
        }
      }
      return cost;
    }

    void optimizeLocked(pose_graph_result_t& out_res) {
      const size_t n = vertices_.size();
      if (n < 2 || edges_.empty()) return;

      std::vector<int> ids;
      std::vector<Pose2D> poses;
      std::unordered_map<int, int> id_to_idx;
      ids.reserve(n);
      poses.reserve(n);
      id_to_idx.reserve(n);

      int idx = 0;
      for (const auto& [id, p] : vertices_) {
        id_to_idx[id] = idx++;
        ids.push_back(id);
        poses.push_back(p);
      }

      std::vector<std::pair<int, int>> edge_indices;
      edge_indices.reserve(edges_.size());
      for (const auto& e : edges_) {
        edge_indices.emplace_back(id_to_idx.at(e.from_id), id_to_idx.at(e.to_id));
      }

      const int anchor_idx = id_to_idx.count(anchor_id_) ? id_to_idx.at(anchor_id_) : 0;
      const int dim        = static_cast<int>(n * 3);

      double lambda   = std::max(1e-6, cfg_.lm_damping);
      double cur_cost = computeCost(poses, edge_indices);

      using Triplet = Eigen::Triplet<double>;
      std::vector<Triplet> triplets;
      triplets.reserve(edges_.size() * 36 + n * 3 + 9);

      for (int iter = 0; iter < cfg_.max_iterations; ++iter) {
        triplets.clear();
        Eigen::VectorXd b = Eigen::VectorXd::Zero(dim);

        // Anchor prior on first pose to remove gauge freedom
        constexpr double kAnchorWeight = 1e9;
        const int a3                   = anchor_idx * 3;
        triplets.emplace_back(a3 + 0, a3 + 0, kAnchorWeight);
        triplets.emplace_back(a3 + 1, a3 + 1, kAnchorWeight);
        triplets.emplace_back(a3 + 2, a3 + 2, kAnchorWeight);

        for (size_t k = 0; k < edges_.size(); ++k) {
          const auto& e   = edges_[k];
          const int i     = edge_indices[k].first;
          const int j     = edge_indices[k].second;
          const Pose2D& a = poses[static_cast<size_t>(i)];
          const Pose2D& b_pose = poses[static_cast<size_t>(j)];

          const double ci = std::cos(a.theta);
          const double si = std::sin(a.theta);
          const double dx = b_pose.x - a.x;
          const double dy = b_pose.y - a.y;
          const double px = ci * dx + si * dy;
          const double py = -si * dx + ci * dy;

          Eigen::Vector3d err;
          err(0) = px - e.meas.x;
          err(1) = py - e.meas.y;
          err(2) = normalizeAngle(normalizeAngle(b_pose.theta - a.theta) - e.meas.theta);

          Eigen::Vector3d info_diag(e.info_xy, e.info_xy, e.info_yaw);
          double robust_w = 1.0;
          if (e.is_loop && cfg_.loop_huber_delta > 0.0) {
            const double sq_m = info_diag(0) * err(0) * err(0) + info_diag(1) * err(1) * err(1) + info_diag(2) * err(2) * err(2);
            const double r    = std::sqrt(std::max(0.0, sq_m));
            if (r > cfg_.loop_huber_delta) {
              robust_w = cfg_.loop_huber_delta / r;
            }
          }

          Eigen::Matrix3d Omega = (robust_w * info_diag).asDiagonal();

          Eigen::Matrix3d Ji;
          Ji << -ci, -si, py, si, -ci, -px, 0.0, 0.0, -1.0;

          Eigen::Matrix3d Jj;
          Jj << ci, si, 0.0, -si, ci, 0.0, 0.0, 0.0, 1.0;

          const Eigen::Matrix3d Hii = Ji.transpose() * Omega * Ji;
          const Eigen::Matrix3d Hij = Ji.transpose() * Omega * Jj;
          const Eigen::Matrix3d Hji = Hij.transpose();
          const Eigen::Matrix3d Hjj = Jj.transpose() * Omega * Jj;

          const Eigen::Vector3d bi = Ji.transpose() * Omega * err;
          const Eigen::Vector3d bj = Jj.transpose() * Omega * err;

          const int i3 = i * 3;
          const int j3 = j * 3;
          for (int r = 0; r < 3; ++r) {
            b(i3 + r) += bi(r);
            b(j3 + r) += bj(r);
            for (int c = 0; c < 3; ++c) {
              triplets.emplace_back(i3 + r, i3 + c, Hii(r, c));
              triplets.emplace_back(i3 + r, j3 + c, Hij(r, c));
              triplets.emplace_back(j3 + r, i3 + c, Hji(r, c));
              triplets.emplace_back(j3 + r, j3 + c, Hjj(r, c));
            }
          }
        }

        // LM damping on diagonal
        for (int d = 0; d < dim; ++d) {
          triplets.emplace_back(d, d, lambda);
        }

        Eigen::SparseMatrix<double> H(dim, dim);
        H.setFromTriplets(triplets.begin(), triplets.end());

        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver;
        solver.compute(H);
        if (solver.info() != Eigen::Success) {
          lambda *= 10.0;
          continue;
        }

        Eigen::VectorXd step = solver.solve(-b);
        if (solver.info() != Eigen::Success || !step.allFinite()) {
          lambda *= 10.0;
          continue;
        }

        std::vector<Pose2D> trial = poses;
        double max_delta          = 0.0;
        for (size_t i = 0; i < n; ++i) {
          const double dxi = step(static_cast<int>(i * 3 + 0));
          const double dyi = step(static_cast<int>(i * 3 + 1));
          const double dti = step(static_cast<int>(i * 3 + 2));
          trial[i].x += dxi;
          trial[i].y += dyi;
          trial[i].theta = normalizeAngle(trial[i].theta + dti);
          max_delta      = std::max({max_delta, std::abs(dxi), std::abs(dyi), std::abs(dti)});
        }

        const double trial_cost = computeCost(trial, edge_indices);
        if (trial_cost <= cur_cost + 1e-9) {
          poses    = std::move(trial);
          cur_cost = trial_cost;
          lambda   = std::max(1e-7, lambda * 0.5);
          out_res.iterations = iter + 1;
          if (max_delta < cfg_.convergence_eps) {
            break;
          }
        } else {
          lambda = std::min(1e4, lambda * 5.0);
        }
      }

      for (size_t i = 0; i < n; ++i) {
        vertices_[ids[i]] = poses[i];
      }
      out_res.optimized_graph = true;
      out_res.final_cost      = cur_cost;
    }
  };

} // namespace simple_slam
