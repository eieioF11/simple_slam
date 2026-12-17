#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/viewer/web_viewer_server.hpp"

namespace simple_slam {

  class WebViewer : public ext_rclcpp::ExtensionNode {
  public:
    WebViewer(const rclcpp::NodeOptions& options) : WebViewer("", options) {}
    WebViewer(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("web_viewer", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "Starting Web Viewer Component...");

      web_server_config_t server_cfg;
      server_cfg.host     = param<std::string>("web_viewer.host", "0.0.0.0");
      server_cfg.port     = static_cast<uint16_t>(param<int>("web_viewer.port", 8080));
      server_cfg.web_root = param<std::string>("web_viewer.web_root", "");

      if (server_cfg.web_root.empty()) {
        try {
          server_cfg.web_root = ament_index_cpp::get_package_share_directory("simple_slam") + "/web";
        } catch (const std::exception& e) {
          RCLCPP_WARN(this->get_logger(), "Failed to resolve simple_slam share dir (%s). Falling back to ./web", e.what());
          server_cfg.web_root = "web";
        }
      }

      map_frame_id_  = param<std::string>("web_viewer.map_frame_id", "map");
      odom_frame_id_ = param<std::string>("web_viewer.odom_frame_id", "odom");
      base_frame_id_ = param<std::string>("web_viewer.base_frame_id", "base_link");

      max_global_points_  = static_cast<size_t>(param<int>("web_viewer.max_global_points", 300000));
      max_local_points_   = static_cast<size_t>(param<int>("web_viewer.max_local_points", 100000));
      max_current_points_ = static_cast<size_t>(param<int>("web_viewer.max_current_points", 50000));

      double pose_rate_hz          = param<double>("web_viewer.pose_publish_rate", 20.0);
      double current_cloud_rate_hz = param<double>("web_viewer.current_cloud_rate", 10.0);
      current_cloud_min_period_    = (current_cloud_rate_hz > 0.0) ? (1.0 / current_cloud_rate_hz) : 0.0;

      tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

      server_ = std::make_unique<WebViewerServer>(server_cfg);
      server_->setInfoLogger([this](const std::string& msg) { RCLCPP_INFO(this->get_logger(), "%s", msg.c_str()); });
      server_->setWarnLogger([this](const std::string& msg) { RCLCPP_WARN(this->get_logger(), "%s", msg.c_str()); });

      // 上部タブバーに表示するサーバー連携アクションボタンを登録
      // 新しい ROS サービス呼び出しボタンを追加する場合は、同様に registerTriggerServiceAction(...) を追加してください
      registerTriggerServiceAction("save_map", "Save Map", "save_map", "primary");

      global_map_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          "map_builder/global_map", rclcpp::QoS(1).transient_local(), std::bind(&WebViewer::globalMapCallback, this, std::placeholders::_1));

      local_map_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          "scan_matcher/local_map", rclcpp::QoS(1), std::bind(&WebViewer::localMapCallback, this, std::placeholders::_1));

      current_cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          "scan_matcher/out_points", rclcpp::QoS(10), std::bind(&WebViewer::currentCloudCallback, this, std::placeholders::_1));

      path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
          "optimized_path", rclcpp::QoS(10), std::bind(&WebViewer::pathCallback, this, std::placeholders::_1));

      grid_map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
          "map", rclcpp::QoS(1).transient_local(), std::bind(&WebViewer::gridMapCallback, this, std::placeholders::_1));

      rosout_sub_ = this->create_subscription<rcl_interfaces::msg::Log>(
          "/rosout", rclcpp::QoS(50), std::bind(&WebViewer::rosoutCallback, this, std::placeholders::_1));

      auto pose_period = std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(1.0, pose_rate_hz)));
      pose_timer_      = this->create_wall_timer(pose_period, std::bind(&WebViewer::publishPoseAndStats, this));

      if (!server_->start()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to start Web Viewer HTTP/WebSocket server on %s:%u", server_cfg.host.c_str(), server_cfg.port);
      } else {
        RCLCPP_INFO(this->get_logger(), "Web Viewer ready! Open http://<host-ip>:%u in any browser on the network (web_root=%s)",
                    server_cfg.port, server_cfg.web_root.c_str());
      }
    }

    ~WebViewer() {
      RCLCPP_INFO(this->get_logger(), "Shutting down Web Viewer Component...");
      if (server_) {
        server_->stop();
      }
    }

    void registerTriggerServiceAction(const std::string& id, const std::string& label, const std::string& service_name,
                                      const std::string& style = "default") {
      auto client          = this->create_client<std_srvs::srv::Trigger>(service_name);
      trigger_clients_[id] = client;

      web_action_def_t def;
      def.id    = id;
      def.label = label;
      def.style = style;
      def.group = "actions";

      server_->registerAction(def, [this, client, service_name](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
        if (!client->service_is_ready()) {
          std::string msg = "Service '" + service_name + "' is not available yet.";
          RCLCPP_WARN(this->get_logger(), "%s", msg.c_str());
          respond(false, msg);
          return;
        }
        auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
        client->async_send_request(req, [this, service_name, respond](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
          try {
            auto res = future.get();
            if (res->success) {
              RCLCPP_INFO(this->get_logger(), "Service '%s' succeeded: %s", service_name.c_str(), res->message.c_str());
            } else {
              RCLCPP_ERROR(this->get_logger(), "Service '%s' failed: %s", service_name.c_str(), res->message.c_str());
            }
            respond(res->success, res->message);
          } catch (const std::exception& e) {
            respond(false, std::string("Service call error: ") + e.what());
          }
        });
      });
    }

  private:
    std::string map_frame_id_;
    std::string odom_frame_id_;
    std::string base_frame_id_;

    size_t max_global_points_  = 300000;
    size_t max_local_points_   = 100000;
    size_t max_current_points_ = 50000;

    double current_cloud_min_period_ = 0.1;
    std::chrono::steady_clock::time_point last_current_cloud_time_{};

    std::atomic<size_t> global_pt_count_{0};
    std::atomic<size_t> local_pt_count_{0};
    std::atomic<size_t> current_pt_count_{0};
    std::atomic<size_t> path_pt_count_{0};
    int tf_warn_cnt_ = 0;

    std::unique_ptr<WebViewerServer> server_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    std::unordered_map<std::string, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> trigger_clients_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr local_map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr current_cloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_map_sub_;
    rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr rosout_sub_;
    rclcpp::TimerBase::SharedPtr pose_timer_;

    Eigen::Matrix4f lookupMapToOdom() const {
      try {
        geometry_msgs::msg::TransformStamped t = tf_buffer_->lookupTransform(map_frame_id_, odom_frame_id_, tf2::TimePointZero);
        return tf2::transformToEigen(t.transform).matrix().cast<float>();
      } catch (const tf2::TransformException&) {
        return Eigen::Matrix4f::Identity();
      }
    }

    static std::vector<float> extractPoints(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg, size_t max_points,
                                            const Eigen::Matrix4f* transform = nullptr) {
      const size_t total = static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height);
      if (total == 0) return {};

      const size_t stride = (max_points > 0 && total > max_points) ? ((total + max_points - 1) / max_points) : 1;
      std::vector<float> xyz;
      xyz.reserve(((total + stride - 1) / stride) * 3);

      sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

      size_t idx = 0;
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z, ++idx) {
        if (stride > 1 && (idx % stride) != 0) continue;
        float x = *iter_x;
        float y = *iter_y;
        float z = *iter_z;
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

        if (transform != nullptr) {
          const Eigen::Matrix4f& T = *transform;
          float tx                 = T(0, 0) * x + T(0, 1) * y + T(0, 2) * z + T(0, 3);
          float ty                 = T(1, 0) * x + T(1, 1) * y + T(1, 2) * z + T(1, 3);
          float tz                 = T(2, 0) * x + T(2, 1) * y + T(2, 2) * z + T(2, 3);
          xyz.push_back(tx);
          xyz.push_back(ty);
          xyz.push_back(tz);
        } else {
          xyz.push_back(x);
          xyz.push_back(y);
          xyz.push_back(z);
        }
      }
      return xyz;
    }

    void globalMapCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      auto xyz           = extractPoints(msg, max_global_points_, nullptr);
      uint32_t pt_count  = static_cast<uint32_t>(xyz.size() / 3);
      global_pt_count_   = pt_count;
      auto frame         = packPointCloudFrame(WebBinaryType::GLOBAL_MAP, xyz.data(), pt_count);
      server_->updateBinaryLayer(WebBinaryType::GLOBAL_MAP, std::move(frame));
    }

    void localMapCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      Eigen::Matrix4f map_to_odom = lookupMapToOdom();
      auto xyz                    = extractPoints(msg, max_local_points_, &map_to_odom);
      uint32_t pt_count           = static_cast<uint32_t>(xyz.size() / 3);
      local_pt_count_             = pt_count;
      auto frame                  = packPointCloudFrame(WebBinaryType::LOCAL_MAP, xyz.data(), pt_count);
      server_->updateBinaryLayer(WebBinaryType::LOCAL_MAP, std::move(frame));
    }

    void currentCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      auto now = std::chrono::steady_clock::now();
      if (current_cloud_min_period_ > 0.0 && last_current_cloud_time_.time_since_epoch().count() > 0) {
        double elapsed = std::chrono::duration<double>(now - last_current_cloud_time_).count();
        if (elapsed < current_cloud_min_period_) return;
      }
      last_current_cloud_time_ = now;

      Eigen::Matrix4f map_to_odom = lookupMapToOdom();
      auto xyz                    = extractPoints(msg, max_current_points_, &map_to_odom);
      uint32_t pt_count           = static_cast<uint32_t>(xyz.size() / 3);
      current_pt_count_           = pt_count;
      auto frame                  = packPointCloudFrame(WebBinaryType::CURRENT_CLOUD, xyz.data(), pt_count);
      server_->updateBinaryLayer(WebBinaryType::CURRENT_CLOUD, std::move(frame));
    }

    void pathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
      std::vector<float> xyz;
      xyz.reserve(msg->poses.size() * 3);
      for (const auto& ps : msg->poses) {
        xyz.push_back(static_cast<float>(ps.pose.position.x));
        xyz.push_back(static_cast<float>(ps.pose.position.y));
        xyz.push_back(static_cast<float>(ps.pose.position.z));
      }
      uint32_t pt_count = static_cast<uint32_t>(xyz.size() / 3);
      path_pt_count_    = pt_count;
      auto frame        = packPointCloudFrame(WebBinaryType::PATH, xyz.data(), pt_count);
      server_->updateBinaryLayer(WebBinaryType::PATH, std::move(frame));
    }

    void gridMapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
      const uint32_t w = msg->info.width;
      const uint32_t h = msg->info.height;
      if (w == 0 || h == 0 || msg->data.size() < static_cast<size_t>(w) * h) return;

      auto frame = packGridMapFrame(w, h, msg->info.resolution, static_cast<float>(msg->info.origin.position.x),
                                    static_cast<float>(msg->info.origin.position.y), static_cast<float>(msg->info.origin.position.z),
                                    msg->data.data(), static_cast<size_t>(w) * h);
      server_->updateBinaryLayer(WebBinaryType::GRID_MAP, std::move(frame));
    }

    void rosoutCallback(const rcl_interfaces::msg::Log::SharedPtr msg) {
      web_log_entry_t entry;
      switch (msg->level) {
        case rcl_interfaces::msg::Log::DEBUG: entry.level = "DEBUG"; break;
        case rcl_interfaces::msg::Log::INFO: entry.level = "INFO"; break;
        case rcl_interfaces::msg::Log::WARN: entry.level = "WARN"; break;
        case rcl_interfaces::msg::Log::ERROR: entry.level = "ERROR"; break;
        case rcl_interfaces::msg::Log::FATAL: entry.level = "FATAL"; break;
        default: entry.level = "INFO"; break;
      }
      entry.node = msg->name;
      entry.msg  = msg->msg;
      server_->pushLog(entry);
    }

    static void appendMat4Json(std::ostringstream& ss, const Eigen::Matrix4f& m) {
      ss << "[";
      // Eigen default storage is column-major, matching WebGL uniformMatrix4fv!
      const float* d = m.data();
      for (int i = 0; i < 16; ++i) {
        if (i > 0) ss << ",";
        ss << (std::isfinite(d[i]) ? d[i] : 0.0f);
      }
      ss << "]";
    }

    void publishPoseAndStats() {
      Eigen::Matrix4f map_to_odom = lookupMapToOdom();

      bool has_pose               = false;
      Eigen::Matrix4f latest_pose = Eigen::Matrix4f::Identity();
      std::string pose_source     = "waiting...";
      std::string tf_err;

      try {
        geometry_msgs::msg::TransformStamped t = tf_buffer_->lookupTransform(map_frame_id_, base_frame_id_, tf2::TimePointZero);
        latest_pose                            = tf2::transformToEigen(t.transform).matrix().cast<float>();
        pose_source                            = map_frame_id_ + "->" + base_frame_id_;
        has_pose                               = true;
      } catch (const tf2::TransformException& ex) {
        tf_err = ex.what();
        if (++tf_warn_cnt_ % 200 == 1) {
          RCLCPP_DEBUG(this->get_logger(), "TF lookup failed (%s->%s): %s", map_frame_id_.c_str(), base_frame_id_.c_str(), ex.what());
        }
      }

      bool has_odom             = false;
      Eigen::Matrix4f odom_pose = Eigen::Matrix4f::Identity();
      try {
        geometry_msgs::msg::TransformStamped t_odom = tf_buffer_->lookupTransform(odom_frame_id_, base_frame_id_, tf2::TimePointZero);
        odom_pose                                   = map_to_odom * tf2::transformToEigen(t_odom.transform).matrix().cast<float>();
        has_odom                                    = true;
        if (!has_pose) {
          latest_pose = odom_pose;
          pose_source = odom_frame_id_ + "->" + base_frame_id_ + " (fallback)";
          has_pose    = true;
        }
      } catch (const tf2::TransformException& ex) {
        if (!has_pose) {
          pose_source = "ERR: " + (tf_err.empty() ? std::string(ex.what()) : tf_err);
        }
      }

      std::ostringstream ss;
      ss << std::fixed << std::setprecision(4);
      ss << "{\"type\":\"pose\",\"has_pose\":" << (has_pose ? "true" : "false") << ",\"source\":\"" << escapeJsonString(pose_source)
         << "\",\"map_pose\":";
      appendMat4Json(ss, latest_pose);
      ss << ",\"has_odom\":" << (has_odom ? "true" : "false") << ",\"odom_pose\":";
      appendMat4Json(ss, odom_pose);
      ss << ",\"counts\":{\"global\":" << global_pt_count_.load() << ",\"local\":" << local_pt_count_.load()
         << ",\"current\":" << current_pt_count_.load() << ",\"path\":" << path_pt_count_.load()
         << "},\"clients\":" << server_->clientCount() << "}";

      server_->updatePoseJson(ss.str());
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::WebViewer)
