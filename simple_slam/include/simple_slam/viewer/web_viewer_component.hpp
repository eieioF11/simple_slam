#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/viewer/web_viewer_server.hpp"
#include "simple_slam/viewer/web_viewer_system.hpp"

namespace simple_slam {

  class WebViewer : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct a WebViewer component node with ROS 2 node options
     * @param options ROS 2 node options
     */
    WebViewer(const rclcpp::NodeOptions& options) : WebViewer("", options) {}
    /**
     * @brief Construct a WebViewer component node in the given namespace
     * @param name_space ROS 2 namespace for the node
     * @param options ROS 2 node options
     */
    WebViewer(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("web_viewer", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "Starting Web Viewer Component...");

      web_server_config_t server_cfg;
      server_cfg.host     = param<std::string>("web_viewer.host", "0.0.0.0");
      server_cfg.port     = static_cast<uint16_t>(param<int>("web_viewer.port", 8080));
      server_cfg.web_root = param<std::string>("web_viewer.web_root", "");
      server_cfg.app_name = "simple_slam";
      server_port_        = server_cfg.port;

      std::string pkg_share_dir;
      try {
        pkg_share_dir = ament_index_cpp::get_package_share_directory("simple_slam");
      } catch (const std::exception& e) {
        RCLCPP_WARN(this->get_logger(), "Failed to resolve simple_slam share dir (%s).", e.what());
      }

      if (server_cfg.web_root.empty()) {
        server_cfg.web_root = pkg_share_dir.empty() ? "web" : (pkg_share_dir + "/web");
      }

      custom_launch_dir_   = param<std::string>("web_viewer.launch_dir", "");
      custom_config_dir_   = param<std::string>("web_viewer.config_dir", "");
      default_launch_file_ = param<std::string>("web_viewer.default_launch_file", "");
      auto_start_launch_   = param<std::string>("web_viewer.auto_start_launch", "");
      launch_extra_args_   = param<std::string>("web_viewer.launch_args", "");
      if (!pkg_share_dir.empty()) {
        default_launch_dir_ = pkg_share_dir + "/launch";
        default_config_dir_ = pkg_share_dir + "/config";
      }

      default_rosbag_dir_ = param<std::string>("web_viewer.default_rosbag_dir", "~/rosbag");
      active_rosbag_dir_  = default_rosbag_dir_;
      default_map_dir_    = param<std::string>("web_viewer.default_map_dir", "~/map");
      active_map_dir_     = default_map_dir_;
      shutdown_command_   = param<std::string>("web_viewer.shutdown_command", "");
      plugins_config_path_ = param<std::string>("web_viewer.plugins_config", "");
      if (plugins_config_path_.empty()) {
        try {
          std::string bringup_dir = ament_index_cpp::get_package_share_directory("nav11_bringup");
          std::string cand = bringup_dir + "/config/plugins.json";
          if (std::filesystem::exists(cand)) plugins_config_path_ = cand;
        } catch (const std::exception&) {
        }
      }

      map_frame_id_  = param<std::string>("web_viewer.map_frame_id", "map");
      odom_frame_id_ = param<std::string>("web_viewer.odom_frame_id", "odom");
      base_frame_id_ = param<std::string>("web_viewer.base_frame_id", "base_link");

      // Optional mpc_navigation bridge parameters (auto-activated only when mpc_navigation is running)
      goal_topic_           = param<std::string>("web_viewer.topic_name.goal", "/goal_pose");
      auto_cmd_vel_topic_   = param<std::string>("web_viewer.topic_name.auto_cmd_vel", "/auto/cmd_vel");
      manual_cmd_vel_topic_ = param<std::string>("web_viewer.topic_name.manual_cmd_vel", "/manual/cmd_vel");
      twist_switch_topic_   = param<std::string>("web_viewer.topic_name.twist_switch", "/twist_bridge/switch");
      twist_ems_service_    = param<std::string>("web_viewer.topic_name.twist_ems", "/twist_bridge/ems");
      manual_max_vx_        = std::max(0.05, param<double>("web_viewer.manual_control.max_vx", 0.6));
      manual_max_vy_        = std::max(0.05, param<double>("web_viewer.manual_control.max_vy", 0.4));
      manual_max_w_         = std::max(0.1, param<double>("web_viewer.manual_control.max_w", 1.2));
      manual_holonomic_     = param<bool>("web_viewer.manual_control.holonomic", false);
      manual_timeout_sec_   = std::max(0.15, param<double>("web_viewer.manual_control.timeout_sec", 0.5));
      active_twist_source_  = auto_cmd_vel_topic_;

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

      // 子プロセス (ros2 launch / ros2 bag) の出力をブラウザの Logs タブへ転送
      slam_proc_.setOutputCallback([this](const std::string& line) {
        if (shutting_down_ || !server_) return;
        std::string lvl = (line.find("ERROR") != std::string::npos || line.find("error:") != std::string::npos) ? "ERROR"
                        : (line.find("WARN") != std::string::npos) ? "WARN" : "INFO";
        server_->pushLog({lvl, "slam_launch", line});
      });
      rosbag_proc_.setOutputCallback([this](const std::string& line) {
        if (shutting_down_ || !server_) return;
        std::string lvl = (line.find("ERROR") != std::string::npos || line.find("error:") != std::string::npos) ? "ERROR"
                        : (line.find("WARN") != std::string::npos) ? "WARN" : "INFO";
        server_->pushLog({lvl, "rosbag_record", line});
      });

      // SLAM Launch / Rosbag / Maps / Shutdown 制御アクション・HTTPエンドポイント登録
      stop_launch_srv_ = this->create_service<std_srvs::srv::Trigger>(
          "/simple_slam/web_viewer/stop_launch",
          [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
            bool stopped = false;
            {
              std::lock_guard<std::mutex> lock(sys_mtx_);
              stopped = slam_proc_.stop(5000);
            }
            if (!shutting_down_) {
              publishSystemState();
            }
            res->success = true;
            res->message = stopped ? "Stopped simple_slam launch process." : "simple_slam launch was not running.";
            RCLCPP_INFO(this->get_logger(), "Peer requested stop_launch: %s", res->message.c_str());
          });
      peer_stop_cli_ = this->create_client<std_srvs::srv::Trigger>("/simple_localization/web_viewer/stop_launch");

      // Optional mpc_navigation bridge publishers / subscribers / service clients
      goal_pub_         = this->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic_, rclcpp::QoS(10));
      manual_cmd_pub_   = this->create_publisher<geometry_msgs::msg::Twist>(manual_cmd_vel_topic_, rclcpp::QoS(10));
      twist_switch_pub_ = this->create_publisher<std_msgs::msg::String>(twist_switch_topic_, rclcpp::QoS(10));
      twist_ems_cli_    = this->create_client<std_srvs::srv::SetBool>(twist_ems_service_);
      planner_end_cli_  = this->create_client<std_srvs::srv::Trigger>("/planner/end");

      // Optional slam_explorer plugin bridge (auto-detected at runtime; zero build-time dependency)
      explorer_start_cli_       = this->create_client<std_srvs::srv::Trigger>("/slam_explorer/start");
      explorer_pause_cli_       = this->create_client<std_srvs::srv::Trigger>("/slam_explorer/pause");
      explorer_stop_cli_        = this->create_client<std_srvs::srv::Trigger>("/slam_explorer/stop");
      explorer_return_home_cli_ = this->create_client<std_srvs::srv::Trigger>("/slam_explorer/return_home");
      explorer_status_sub_      = this->create_subscription<std_msgs::msg::String>(
          "/slam_explorer/status", rclcpp::QoS(10), [this](const std_msgs::msg::String::SharedPtr msg) {
            if (!msg || msg->data.empty()) return;
            bool changed = false;
            {
              std::lock_guard<std::mutex> lock(explorer_mtx_);
              if (explorer_state_ != msg->data) {
                explorer_state_ = msg->data;
                changed         = true;
              }
              explorer_last_seen_ = std::chrono::steady_clock::now();
            }
            if (changed && !shutting_down_) publishSystemState();
          });

      goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
          goal_topic_, rclcpp::QoS(10), [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            if (!msg) return;
            const auto& q   = msg->pose.orientation;
            const double yw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            std::lock_guard<std::mutex> lock(nav_mtx_);
            has_goal_  = true;
            goal_pose_ = Eigen::Vector4d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, yw);
          });

      twist_switch_sub_ = this->create_subscription<std_msgs::msg::String>(
          twist_switch_topic_, rclcpp::QoS(10), [this](const std_msgs::msg::String::SharedPtr msg) {
            if (!msg || msg->data.empty()) return;
            std::lock_guard<std::mutex> lock(nav_mtx_);
            active_twist_source_ = msg->data;
          });

      {
        rclcpp::SubscriptionOptions latched_opts;
        latched_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;

        twist_ems_state_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/twist_bridge/ems_state", rclcpp::QoS(1).transient_local().reliable(),
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
              if (!msg) return;
              std::lock_guard<std::mutex> lock(nav_mtx_);
              ems_active_ = msg->data;
              if (ems_active_) manual_cmd_active_ = false;
            },
            latched_opts);

        twist_current_topic_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/twist_bridge/current_topic", rclcpp::QoS(1).transient_local().reliable(),
            [this](const std_msgs::msg::String::SharedPtr msg) {
              if (!msg || msg->data.empty()) return;
              std::lock_guard<std::mutex> lock(nav_mtx_);
              active_twist_source_ = msg->data;
            },
            latched_opts);
      }

      registerNavigationBridgeActions();
      registerSystemActions();
      registerMapHttpEndpoints();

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

      diagnostics_sub_ = this->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
          "/diagnostics", rclcpp::QoS(50), std::bind(&WebViewer::diagnosticsCallback, this, std::placeholders::_1));

      viewer_registry_pub_ = this->create_publisher<std_msgs::msg::String>("/web_viewer/registry", rclcpp::QoS(10));
      viewer_registry_sub_ = this->create_subscription<std_msgs::msg::String>(
          "/web_viewer/registry", rclcpp::QoS(10), [this](const std_msgs::msg::String::SharedPtr msg) {
            std::string id = extractJsonStringField(msg->data, "id");
            int port       = extractJsonIntField(msg->data, "port", 0);
            if (id.empty() || id == "simple_slam" || port <= 0 || port > 65535) return;
            peer_viewer_info_t info;
            info.id             = id;
            info.label          = extractJsonStringField(msg->data, "label");
            info.description    = extractJsonStringField(msg->data, "description");
            if (info.label.empty()) info.label = id;
            info.port           = static_cast<uint16_t>(port);
            info.launch_running = extractJsonBoolField(msg->data, "launch_running", false);
            info.launch_file    = extractJsonStringField(msg->data, "launch_file");
            info.last_seen      = std::chrono::steady_clock::now();
            std::lock_guard<std::mutex> lock(peer_mtx_);
            peer_viewers_[id] = std::move(info);
          });

      auto pose_period = std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(1.0, pose_rate_hz)));
      pose_timer_      = this->create_wall_timer(pose_period, std::bind(&WebViewer::publishPoseAndStats, this));
      system_timer_    = this->create_wall_timer(std::chrono::seconds(1), std::bind(&WebViewer::publishSystemState, this));

      // 初回システム状態・診断状態をキャッシュしておく
      publishSystemState();
      publishDiagnosticsSnapshot(true);

      if (!server_->start()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to start Web Viewer HTTP/WebSocket server on %s:%u", server_cfg.host.c_str(), server_cfg.port);
      } else {
        RCLCPP_INFO(this->get_logger(), "Web Viewer ready! Open http://<host-ip>:%u in any browser on the network (web_root=%s)",
                    server_cfg.port, server_cfg.web_root.c_str());
      }

      this->get_node_base_interface()->get_context()->add_pre_shutdown_callback([this]() {
        shutting_down_ = true;
        rosbag_proc_.stop(3000);
        slam_proc_.stop(3000);
      });

      if (!auto_start_launch_.empty()) {
        std::string target_launch = auto_start_launch_;
        std::thread([this, target_launch]() {
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
          if (shutting_down_) return;
          auto conflict = detectPeerConflict();
          if (conflict.active) {
            RCLCPP_WARN(this->get_logger(), "Auto-start '%s' skipped because %s is already active.",
                        target_launch.c_str(), conflict.peer_label.c_str());
            return;
          }
          std::string err;
          if (!startManagedSlamLaunch(target_launch, err)) {
            RCLCPP_WARN(this->get_logger(), "Auto-start '%s' failed: %s", target_launch.c_str(), err.c_str());
          }
        }).detach();
      }
    }

    /**
     * @brief Destroy the WebViewer component and stop the server and managed child processes
     */
    ~WebViewer() {
      RCLCPP_INFO(this->get_logger(), "Shutting down Web Viewer Component...");
      shutting_down_ = true;
      if (server_) {
        server_->stop();
      }
      if (manual_cmd_pub_) {
        manual_cmd_pub_->publish(geometry_msgs::msg::Twist{});
      }
      rosbag_proc_.stop(5000);
      slam_proc_.stop(5000);
    }

    /**
     * @brief Register a web UI action button that invokes a ROS 2 Trigger service
     * @param id Unique action identifier
     * @param label Display label for the action button
     * @param service_name Name of the ROS 2 Trigger service to call
     * @param style UI button style name
     */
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
              if (service_name == "save_map" && !shutting_down_) {
                publishMapList();
              }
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
    uint16_t server_port_ = 8080;

    struct peer_viewer_info_t {
      std::string id;
      std::string label;
      std::string description;
      uint16_t port       = 0;
      bool launch_running = false;
      std::string launch_file;
      std::chrono::steady_clock::time_point last_seen;
    };
    struct conflict_info_t {
      bool active          = false;
      std::string peer_id  = "simple_localization";
      std::string peer_label = "simple_localization";
      uint16_t peer_port   = 8082;
      std::string launch_file;
      bool managed_by_peer = false;
      std::vector<std::string> nodes;
    };
    std::mutex peer_mtx_;
    std::unordered_map<std::string, peer_viewer_info_t> peer_viewers_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_launch_srv_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr peer_stop_cli_;

    // Optional mpc_navigation bridge state (visible on UI only when mpc_navigation is active)
    struct nav_availability_t {
      bool available  = false;
      bool can_manual = false;
      bool can_goal   = false;
    };
    std::string goal_topic_;
    std::string auto_cmd_vel_topic_;
    std::string manual_cmd_vel_topic_;
    std::string twist_switch_topic_;
    std::string twist_ems_service_;
    double manual_max_vx_      = 0.6;
    double manual_max_vy_      = 0.4;
    double manual_max_w_       = 1.2;
    bool manual_holonomic_     = false;
    double manual_timeout_sec_ = 0.5;
    std::mutex nav_mtx_;
    std::string active_twist_source_;
    bool ems_active_        = false;
    bool manual_cmd_active_ = false;
    std::chrono::steady_clock::time_point last_manual_cmd_time_{};
    bool has_goal_ = false;
    Eigen::Vector4d goal_pose_{0.0, 0.0, 0.0, 0.0};
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr manual_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr twist_switch_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr twist_switch_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr twist_ems_state_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr twist_current_topic_sub_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr twist_ems_cli_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr planner_end_cli_;

    // Optional slam_explorer plugin bridge state
    std::string plugins_config_path_;
    std::mutex explorer_mtx_;
    std::string explorer_state_ = "idle";
    std::chrono::steady_clock::time_point explorer_last_seen_{};
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr explorer_status_sub_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr explorer_start_cli_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr explorer_pause_cli_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr explorer_stop_cli_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr explorer_return_home_cli_;

    std::string custom_launch_dir_;
    std::string default_launch_dir_;
    std::string default_launch_file_;
    std::string auto_start_launch_;
    std::string launch_extra_args_;
    std::string custom_config_dir_;
    std::string default_config_dir_;
    std::string default_rosbag_dir_;
    std::string active_rosbag_dir_;
    std::string default_map_dir_;
    std::string active_map_dir_;
    std::atomic<size_t> active_rosbag_topic_count_{0};
    std::string shutdown_command_;

    ManagedProcess slam_proc_;
    ManagedProcess rosbag_proc_;
    SystemMonitor sys_monitor_;
    system_metrics_t last_metrics_{};
    std::chrono::steady_clock::time_point last_metrics_time_{};
    std::mutex sys_mtx_;
    std::atomic<bool> shutting_down_{false};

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

    struct diag_item_t {
      uint8_t level = 0; // 0=OK, 1=WARN, 2=ERROR, 3=STALE
      std::string name;
      std::string hardware_id;
      std::string message;
      std::vector<std::pair<std::string, std::string>> values;
      std::chrono::steady_clock::time_point last_seen;
    };
    std::mutex diag_mtx_;
    std::map<std::string, diag_item_t> diagnostics_map_;
    std::chrono::steady_clock::time_point last_diag_broadcast_{};
    double diag_stale_timeout_sec_ = 5.0;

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
    rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr viewer_registry_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr viewer_registry_sub_;
    rclcpp::TimerBase::SharedPtr pose_timer_;
    rclcpp::TimerBase::SharedPtr system_timer_;

    /**
     * @brief Build the prioritized list of directories to search for ROS 2 launch files
     * @return Ordered list of candidate launch directory paths
     */
    std::vector<std::string> getLaunchSearchDirs() {
      std::vector<std::string> dirs;
      std::string custom;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        custom = custom_launch_dir_;
      }
      if (!custom.empty()) {
        dirs.push_back(custom);
      }
      if (const char* ws = std::getenv("ROS_WORKSPACE"); ws && ws[0] != '\0') {
        dirs.push_back(std::string(ws) + "/src/simple_slam/simple_slam/launch");
        dirs.push_back(std::string(ws) + "/src/simple_slam/launch");
        dirs.push_back(std::string(ws) + "/install/simple_slam/share/simple_slam/launch");
      }
      if (const char* ws = std::getenv("ROS_WS"); ws && ws[0] != '\0') {
        dirs.push_back(std::string(ws) + "/src/simple_slam/simple_slam/launch");
        dirs.push_back(std::string(ws) + "/install/simple_slam/share/simple_slam/launch");
      }
      if (!default_launch_dir_.empty()) {
        dirs.push_back(default_launch_dir_);
      }
      // ワークスペースの標準パスもフォールバックとして探索
      dirs.push_back("~/ros2_ws/src/simple_slam/simple_slam/launch");
      dirs.push_back("simple_slam/launch");
      dirs.push_back("launch");
      return dirs;
    }

    /**
     * @brief Build the prioritized list of directories to search for YAML configuration files
     * @return Ordered list of candidate configuration directory paths
     */
    std::vector<std::string> getConfigSearchDirs() {
      std::vector<std::string> dirs;
      std::string custom;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        custom = custom_config_dir_;
      }
      if (!custom.empty()) {
        dirs.push_back(custom);
      }
      if (const char* ws = std::getenv("ROS_WORKSPACE"); ws && ws[0] != '\0') {
        dirs.push_back(std::string(ws) + "/src/simple_slam/simple_slam/config");
        dirs.push_back(std::string(ws) + "/src/simple_slam/config");
        dirs.push_back(std::string(ws) + "/install/simple_slam/share/simple_slam/config");
      }
      if (const char* ws = std::getenv("ROS_WS"); ws && ws[0] != '\0') {
        dirs.push_back(std::string(ws) + "/src/simple_slam/simple_slam/config");
        dirs.push_back(std::string(ws) + "/install/simple_slam/share/simple_slam/config");
      }
      if (!default_config_dir_.empty()) {
        dirs.push_back(default_config_dir_);
      }
      dirs.push_back("~/ros2_ws/src/simple_slam/simple_slam/config");
      dirs.push_back("simple_slam/config");
      dirs.push_back("config");
      return dirs;
    }

    /**
     * @brief Resolve a relative YAML config file path to its full filesystem path
     * @param rel_file Relative path of the configuration file
     * @return Full filesystem path if found, or an empty string otherwise
     */
    std::string resolveConfigFilePath(const std::string& rel_file) {
      auto files = scanConfigFiles(getConfigSearchDirs());
      for (const auto& f : files) {
        if (f.rel_path == rel_file) return f.full_path;
      }
      return "";
    }

    /**
     * @brief Scan available YAML config files and broadcast the list to connected web clients
     */
    void publishConfigList() {
      auto search_dirs = getConfigSearchDirs();
      auto files       = scanConfigFiles(search_dirs);
      std::string cur_dir;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        cur_dir = custom_config_dir_;
      }
      if (cur_dir.empty() && !files.empty()) {
        // Show the real config root where the first YAML was discovered
        namespace fs = std::filesystem;
        fs::path fp(files.front().full_path);
        fs::path rp(files.front().rel_path);
        size_t depth = 0;
        for (auto it = rp.begin(); it != rp.end(); ++it) ++depth;
        for (size_t i = 0; i < depth; ++i) fp = fp.parent_path();
        cur_dir = fp.string();
      } else if (cur_dir.empty()) {
        cur_dir = default_config_dir_;
      }

      RCLCPP_INFO(this->get_logger(), "Scanned config YAML files: %zu (dir=%s)", files.size(), cur_dir.c_str());

      std::ostringstream ss;
      ss << "{\"type\":\"config_list\",\"config_dir\":\"" << escapeJsonString(cur_dir) << "\",\"files\":[";
      for (size_t i = 0; i < files.size(); ++i) {
        if (i > 0) ss << ",";
        ss << "{\"rel_path\":\"" << escapeJsonString(files[i].rel_path) << "\",\"full_path\":\"" << escapeJsonString(files[i].full_path) << "\"}";
      }
      ss << "]}";
      server_->broadcastJson(ss.str());
    }

    /**
     * @brief Parse a YAML config file and broadcast its parameters and raw text to web clients
     * @param rel_file Relative path of the configuration file to publish
     * @param err_msg Output error message populated on failure
     * @return True if the configuration file was found and broadcast, false otherwise
     */
    bool publishConfigData(const std::string& rel_file, std::string& err_msg) {
      std::string full_path = resolveConfigFilePath(rel_file);
      if (full_path.empty()) {
        err_msg = "Config file not found: " + rel_file;
        return false;
      }

      std::string raw_text;
      auto params = parseYamlParameters(full_path, raw_text);

      std::ostringstream ss;
      ss << "{\"type\":\"config_data\",\"file\":\"" << escapeJsonString(rel_file) << "\",\"full_path\":\"" << escapeJsonString(full_path)
         << "\",\"params\":[";
      for (size_t i = 0; i < params.size(); ++i) {
        if (i > 0) ss << ",";
        const auto& p = params[i];
        ss << "{\"key\":\"" << escapeJsonString(p.full_key) << "\",\"display_key\":\"" << escapeJsonString(p.display_key) << "\",\"value\":\""
           << escapeJsonString(p.value) << "\",\"raw_value\":\"" << escapeJsonString(p.raw_value) << "\",\"value_type\":\""
           << escapeJsonString(p.value_type) << "\",\"comment\":\"" << escapeJsonString(p.comment) << "\",\"line\":" << (p.line_index + 1) << "}";
      }
      ss << "],\"raw\":\"" << escapeJsonString(raw_text) << "\"}";
      server_->broadcastJson(ss.str());
      return true;
    }

    /**
     * @brief Split whitespace-separated launch argument tokens (e.g. "use_sim_time:=true robot_type:=ugv")
     * @param s Raw launch argument string
     * @return Vector of individual CLI tokens
     */
    static std::vector<std::string> splitLaunchArgs(const std::string& s) {
      std::vector<std::string> out;
      std::istringstream iss(s);
      std::string tok;
      while (iss >> tok) out.push_back(tok);
      return out;
    }

    /**
     * @brief Detect whether simple_localization is currently running (via peer registry or active ROS 2 nodes)
     * @return Conflict status including peer metadata and conflicting node names
     */
    conflict_info_t detectPeerConflict() {
      conflict_info_t c;
      const auto now = std::chrono::steady_clock::now();
      {
        std::lock_guard<std::mutex> lock(peer_mtx_);
        auto it = peer_viewers_.find("simple_localization");
        if (it != peer_viewers_.end() && std::chrono::duration<double>(now - it->second.last_seen).count() <= 5.0) {
          c.peer_label = it->second.label;
          c.peer_port  = it->second.port;
          if (it->second.launch_running) {
            c.active          = true;
            c.managed_by_peer = true;
            c.launch_file     = it->second.launch_file;
          }
        }
      }
      if (!c.managed_by_peer && peer_stop_cli_ && peer_stop_cli_->service_is_ready()) {
        // Peer viewer is alive even if registry heartbeat just arrived
      }
      try {
        auto node_names = this->get_node_names();
        for (const auto& full : node_names) {
          std::string base = full;
          auto slash       = base.find_last_of('/');
          if (slash != std::string::npos) base = base.substr(slash + 1);
          if (base == "map_localizer" || base == "initial_pose_estimator") {
            c.active = true;
            if (std::find(c.nodes.begin(), c.nodes.end(), base) == c.nodes.end()) {
              c.nodes.push_back(base);
            }
          }
        }
      } catch (const std::exception&) {
      }
      if (c.active && !c.managed_by_peer && peer_stop_cli_ && peer_stop_cli_->service_is_ready()) {
        // Check again if peer viewer actually owns it
        std::lock_guard<std::mutex> lock(peer_mtx_);
        auto it = peer_viewers_.find("simple_localization");
        if (it != peer_viewers_.end() && it->second.launch_running) {
          c.managed_by_peer = true;
          c.launch_file     = it->second.launch_file;
        }
      }
      return c;
    }

    /**
     * @brief Serialize a conflict_info_t into a JSON object string
     * @param c Conflict info struct
     * @return JSON object representation
     */
    static std::string serializeConflictJson(const conflict_info_t& c) {
      std::ostringstream ss;
      ss << "{\"active\":" << (c.active ? "true" : "false")
         << ",\"peer_id\":\"" << escapeJsonString(c.peer_id)
         << "\",\"peer_label\":\"" << escapeJsonString(c.peer_label)
         << "\",\"peer_port\":" << c.peer_port
         << ",\"launch_file\":\"" << escapeJsonString(c.launch_file)
         << "\",\"managed_by_peer\":" << (c.managed_by_peer ? "true" : "false")
         << ",\"nodes\":[";
      for (size_t i = 0; i < c.nodes.size(); ++i) {
        if (i > 0) ss << ",";
        ss << "\"" << escapeJsonString(c.nodes[i]) << "\"";
      }
      ss << "]}";
      return ss.str();
    }

    /**
     * @brief Request the peer localization WebViewer to stop its running launch and wait for nodes to exit
     * @param msg_out Output status or error message
     * @return True if peer was stopped and no conflicting nodes remain
     */
    bool stopPeerLocalization(std::string& msg_out) {
      if (!peer_stop_cli_ || !peer_stop_cli_->wait_for_service(std::chrono::seconds(2))) {
        msg_out = "simple_localization の停止サービスに接続できません。別ターミナルで起動している場合は手動で停止してください。";
        return false;
      }
      auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
      auto fut = peer_stop_cli_->async_send_request(req);
      if (fut.wait_for(std::chrono::seconds(8)) != std::future_status::ready) {
        msg_out = "simple_localization の停止要求がタイムアウトしました。";
        return false;
      }
      auto res = fut.get();
      if (!res->success) {
        msg_out = res->message;
        return false;
      }
      // Wait up to 2.5s for conflicting nodes to disappear from ROS graph
      for (int i = 0; i < 25; ++i) {
        if (shutting_down_) return false;
        auto c = detectPeerConflict();
        if (!c.active) {
          msg_out = res->message;
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      auto rem = detectPeerConflict();
      if (rem.active) {
        msg_out = "simple_localization の一部ノードが外部プロセスとして稼働中のままです。手動で停止してください。";
        return false;
      }
      msg_out = res->message;
      return true;
    }

    /**
     * @brief Resolve launch file name and start managed ros2 launch process with configured launch_args
     * @param launch_file Launch file name (basename)
     * @param err Output error message on failure
     * @return True on successful process launch
     */
    bool startManagedSlamLaunch(const std::string& launch_file, std::string& err) {
      auto files = scanLaunchFiles(getLaunchSearchDirs());
      std::string matched_path;
      for (const auto& f : files) {
        if (f.name == launch_file) {
          matched_path = f.path;
          break;
        }
      }
      if (matched_path.empty()) {
        err = "Launch file not found: " + launch_file;
        return false;
      }
      std::vector<std::string> cmd = {"ros2", "launch", matched_path};
      for (const auto& tok : splitLaunchArgs(launch_extra_args_)) {
        cmd.push_back(tok);
      }
      bool ok = false;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        ok = slam_proc_.start(cmd, launch_file, matched_path, err);
      }
      if (!shutting_down_) publishSystemState();
      if (ok) {
        RCLCPP_INFO(this->get_logger(), "Started SLAM launch: %s (%s)", launch_file.c_str(), matched_path.c_str());
      } else {
        RCLCPP_WARN(this->get_logger(), "Failed to start SLAM launch: %s", err.c_str());
      }
      return ok;
    }

    /**
     * @brief Detect whether mpc_navigation (twist_bridge / planner / control) is currently available in the ROS graph
     * @return Availability flags for overall nav, manual/mode/EMS control, and goal sending
     */
    nav_availability_t detectMpcNavigation() const {
      nav_availability_t nav;
      bool has_twist_node = false;
      bool has_goal_node  = false;
      try {
        auto node_names = this->get_node_names();
        for (const auto& full : node_names) {
          std::string base = full;
          auto slash       = base.find_last_of('/');
          if (slash != std::string::npos) base = base.substr(slash + 1);
          if (base == "twist_bridge_node") {
            has_twist_node = true;
          } else if (base == "global_path_planner_node" || base == "mpc_path_planner_node" || base == "control_node") {
            has_goal_node = true;
          }
        }
      } catch (const std::exception&) {
      }
      if (!has_twist_node && twist_ems_cli_ && twist_ems_cli_->service_is_ready()) {
        has_twist_node = true;
      }
      if (!has_goal_node && planner_end_cli_ && planner_end_cli_->service_is_ready()) {
        has_goal_node = true;
      }
      nav.can_manual = has_twist_node;
      nav.can_goal   = has_goal_node;
      nav.available  = nav.can_manual || nav.can_goal;
      return nav;
    }

    bool isExplorerRegisteredInManifest() const {
      if (plugins_config_path_.empty()) return true;
      std::ifstream ifs(plugins_config_path_);
      if (!ifs) return true;
      std::ostringstream ss;
      ss << ifs.rdbuf();
      const std::string raw = ss.str();
      if (raw.find("\"plugins\"") == std::string::npos) return true;
      // Verify "id": "slam_explorer" exists in plugins.json (handles arbitrary whitespace)
      size_t pos = raw.find("\"slam_explorer\"");
      if (pos == std::string::npos) return false;
      return true;
    }

    /**
     * @brief Detect whether the optional slam_explorer plugin node/services are active in the ROS graph
     */
    bool detectExplorer() {
      if (!isExplorerRegisteredInManifest()) return false;
      if (explorer_start_cli_ && explorer_start_cli_->service_is_ready()) {
        return true;
      }
      try {
        auto node_names = this->get_node_names();
        for (const auto& full : node_names) {
          std::string base = full;
          auto slash       = base.find_last_of('/');
          if (slash != std::string::npos) base = base.substr(slash + 1);
          if (base == "frontier_explorer") return true;
        }
      } catch (const std::exception&) {
      }
      std::lock_guard<std::mutex> lock(explorer_mtx_);
      if (explorer_last_seen_.time_since_epoch().count() > 0) {
        const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - explorer_last_seen_).count();
        if (age < 4.0) return true;
      }
      return false;
    }

    /**
     * @brief Register optional mpc_navigation bridge actions (goal, stop_nav, twist_switch, emergency_stop, manual_twist)
     */
    void registerNavigationBridgeActions() {
      // 1. Send Goal (/goal_pose)
      server_->registerAction({"set_goal", "Set Goal", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                bool has_x = false, has_y = false;
                                double x   = extractJsonDoubleField(raw_json, "x", 0.0, &has_x);
                                double y   = extractJsonDoubleField(raw_json, "y", 0.0, &has_y);
                                double z   = extractJsonDoubleField(raw_json, "z", 0.0);
                                double yaw = extractJsonDoubleField(raw_json, "yaw", 0.0);
                                if (!has_x || !has_y || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(yaw)) {
                                  respond(false, "Invalid goal coordinates.");
                                  return;
                                }
                                geometry_msgs::msg::PoseStamped msg;
                                msg.header.frame_id = map_frame_id_;
                                msg.header.stamp    = this->now();
                                msg.pose.position.x = x;
                                msg.pose.position.y = y;
                                msg.pose.position.z = z;
                                tf2::Quaternion q;
                                q.setRPY(0.0, 0.0, yaw);
                                msg.pose.orientation.x = q.x();
                                msg.pose.orientation.y = q.y();
                                msg.pose.orientation.z = q.z();
                                msg.pose.orientation.w = q.w();
                                if (goal_pub_) goal_pub_->publish(msg);
                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  has_goal_  = true;
                                  goal_pose_ = Eigen::Vector4d(x, y, z, yaw);
                                }
                                std::ostringstream ss;
                                ss << std::fixed << std::setprecision(2) << "Goal sent: (" << x << ", " << y << ") yaw="
                                   << (yaw * 180.0 / 3.14159265358979323846) << " deg";
                                RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
                                respond(true, ss.str());
                              });

      // 2. Stop Navigation (/planner/end)
      server_->registerAction({"stop_nav", "Stop Nav", "danger", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                if (!planner_end_cli_ || !planner_end_cli_->service_is_ready()) {
                                  respond(false, "Service '/planner/end' is not available.");
                                  return;
                                }
                                auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
                                planner_end_cli_->async_send_request(
                                    req, [this, respond](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
                                      try {
                                        auto res = fut.get();
                                        {
                                          std::lock_guard<std::mutex> lock(nav_mtx_);
                                          has_goal_ = false;
                                        }
                                        respond(res->success, res->message.empty() ? "Navigation stopped." : res->message);
                                      } catch (const std::exception& e) {
                                        respond(false, std::string("Stop nav failed: ") + e.what());
                                      }
                                    });
                              });

      // 3. Switch Twist source (/twist_bridge/switch: auto <-> manual)
      server_->registerAction({"twist_switch", "Switch Twist", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string req_src = extractJsonStringField(raw_json, "source");
                                std::string target_topic;
                                if (req_src == "auto" || req_src == auto_cmd_vel_topic_) {
                                  target_topic = auto_cmd_vel_topic_;
                                } else if (req_src == "manual" || req_src == manual_cmd_vel_topic_) {
                                  target_topic = manual_cmd_vel_topic_;
                                } else if (!req_src.empty() && req_src[0] == '/') {
                                  target_topic = req_src;
                                } else {
                                  respond(false, "Unsupported twist source: " + req_src);
                                  return;
                                }
                                std_msgs::msg::String msg;
                                msg.data = target_topic;
                                if (twist_switch_pub_) twist_switch_pub_->publish(msg);
                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  active_twist_source_ = target_topic;
                                  manual_cmd_active_   = false;
                                }
                                if (target_topic == manual_cmd_vel_topic_ && manual_cmd_pub_) {
                                  manual_cmd_pub_->publish(geometry_msgs::msg::Twist{});
                                }
                                publishSystemState();
                                respond(true, "Switched mode to: " + std::string(target_topic == manual_cmd_vel_topic_ ? "MANUAL" : "AUTO"));
                              });

      // 4. Emergency Stop (/twist_bridge/ems)
      server_->registerAction({"emergency_stop", "Emergency Stop", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                bool enable = extractJsonBoolField(raw_json, "enable", true);
                                if (enable) {
                                  {
                                    std::lock_guard<std::mutex> lock(nav_mtx_);
                                    manual_cmd_active_ = false;
                                  }
                                  if (manual_cmd_pub_) manual_cmd_pub_->publish(geometry_msgs::msg::Twist{});
                                }
                                if (!twist_ems_cli_ || !twist_ems_cli_->service_is_ready()) {
                                  respond(false, "Service '" + twist_ems_service_ + "' is not available.");
                                  return;
                                }
                                auto req  = std::make_shared<std_srvs::srv::SetBool::Request>();
                                req->data = enable;
                                twist_ems_cli_->async_send_request(
                                    req, [this, enable, respond](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture fut) {
                                      try {
                                        auto res = fut.get();
                                        if (res->success) {
                                          {
                                            std::lock_guard<std::mutex> lock(nav_mtx_);
                                            ems_active_ = enable;
                                          }
                                          if (!shutting_down_) publishSystemState();
                                        }
                                        respond(res->success, res->message.empty()
                                                                  ? (enable ? "Emergency stop ON" : "Emergency stop OFF")
                                                                  : res->message);
                                      } catch (const std::exception& e) {
                                        respond(false, std::string("Emergency stop error: ") + e.what());
                                      }
                                    });
                              });

      // 5. Manual Joystick Twist (/manual/cmd_vel)
      server_->registerAction({"manual_twist", "Manual Twist", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                bool stop_req = extractJsonBoolField(raw_json, "stop", false);
                                double vx     = extractJsonDoubleField(raw_json, "vx", 0.0);
                                double vy     = extractJsonDoubleField(raw_json, "vy", 0.0);
                                double w      = extractJsonDoubleField(raw_json, "w", 0.0);
                                if (!std::isfinite(vx)) vx = 0.0;
                                if (!std::isfinite(vy)) vy = 0.0;
                                if (!std::isfinite(w)) w = 0.0;

                                bool ems_now = false;
                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  ems_now = ems_active_;
                                }
                                geometry_msgs::msg::Twist tw;
                                if (!stop_req && !ems_now) {
                                  tw.linear.x  = std::clamp(vx, -manual_max_vx_, manual_max_vx_);
                                  tw.linear.y  = manual_holonomic_ ? std::clamp(vy, -manual_max_vy_, manual_max_vy_) : 0.0;
                                  tw.angular.z = std::clamp(w, -manual_max_w_, manual_max_w_);
                                }
                                const bool nonzero = (std::abs(tw.linear.x) > 1e-4 || std::abs(tw.linear.y) > 1e-4 ||
                                                      std::abs(tw.angular.z) > 1e-4);
                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  manual_cmd_active_    = nonzero;
                                  last_manual_cmd_time_ = std::chrono::steady_clock::now();
                                }
                                if (manual_cmd_pub_) manual_cmd_pub_->publish(tw);
                                respond(true, "");
                              });

      // 6. Optional slam_explorer control (start / pause / stop / return_home)
      server_->registerAction(
          {"explorer_control", "Explorer Control", "primary", "system"},
          [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
            const std::string cmd = extractJsonStringField(raw_json, "cmd");
            rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cli;
            std::string srv_name;
            if (cmd == "start") {
              {
                std::lock_guard<std::mutex> lock(nav_mtx_);
                if (ems_active_) {
                  respond(false, "非常停止 (E-STOP) が有効なため自動探索を開始できません。先に解除してください。");
                  return;
                }
                active_twist_source_ = auto_cmd_vel_topic_;
                manual_cmd_active_   = false;
              }
              if (twist_switch_pub_) {
                std_msgs::msg::String sw_msg;
                sw_msg.data = auto_cmd_vel_topic_;
                twist_switch_pub_->publish(sw_msg);
              }
              cli      = explorer_start_cli_;
              srv_name = "/slam_explorer/start";
            } else if (cmd == "pause") {
              cli      = explorer_pause_cli_;
              srv_name = "/slam_explorer/pause";
            } else if (cmd == "stop") {
              cli      = explorer_stop_cli_;
              srv_name = "/slam_explorer/stop";
            } else if (cmd == "return_home") {
              cli      = explorer_return_home_cli_;
              srv_name = "/slam_explorer/return_home";
            } else {
              respond(false, "Unsupported explorer command: " + cmd);
              return;
            }

            if (!cli || !cli->service_is_ready()) {
              respond(false, "Service '" + srv_name + "' is not available. Start SLAM with slam_explorer enabled.");
              return;
            }

            auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
            cli->async_send_request(
                req, [this, cmd, respond](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture fut) {
                  try {
                    auto res = fut.get();
                    if (res->success) {
                      std::lock_guard<std::mutex> lock(explorer_mtx_);
                      if (cmd == "stop") explorer_state_ = "idle";
                      else if (cmd == "pause") explorer_state_ = "paused";
                      else if (cmd == "return_home") explorer_state_ = "returning_home";
                      else if (cmd == "start" && (explorer_state_ == "idle" || explorer_state_ == "paused" || explorer_state_ == "completed")) {
                        explorer_state_ = "exploring";
                      }
                    }
                    if (!shutting_down_) publishSystemState();
                    respond(res->success, res->message.empty() ? ("Explorer " + cmd + " executed.") : res->message);
                  } catch (const std::exception& e) {
                    respond(false, std::string("Explorer control failed: ") + e.what());
                  }
                });
          });
    }

    /**
     * @brief Register system control web actions for SLAM launch, rosbag, maps, configs, diagnostics, and shutdown
     */
    void registerSystemActions() {
      // 1. SLAM Launch 起動（simple_localization との排他制御付き）
      server_->registerAction({"slam_start", "Start SLAM", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string launch_file = extractJsonStringField(raw_json, "launch_file");
                                bool stop_peer          = extractJsonBoolField(raw_json, "stop_peer", false);
                                if (launch_file.empty()) {
                                  respond(false, "Launch file is not specified.");
                                  return;
                                }

                                auto conflict = detectPeerConflict();
                                if (conflict.active && !stop_peer) {
                                  std::string payload = "{\"type\":\"launch_conflict\",\"target_launch\":\"" +
                                                        escapeJsonString(launch_file) + "\",\"conflict\":" +
                                                        serializeConflictJson(conflict) + "}";
                                  server_->broadcastJson(payload);
                                  respond(false, "simple_localization が起動中のため SLAM を起動できません。先に停止してください。");
                                  return;
                                }

                                if (conflict.active && stop_peer) {
                                  std::thread([this, launch_file, respond]() {
                                    std::string stop_msg;
                                    if (!stopPeerLocalization(stop_msg)) {
                                      if (!shutting_down_) publishSystemState();
                                      respond(false, stop_msg);
                                      return;
                                    }
                                    std::string err;
                                    bool ok = startManagedSlamLaunch(launch_file, err);
                                    respond(ok, ok ? ("Stopped Localization & started SLAM: " + launch_file) : err);
                                  }).detach();
                                  return;
                                }

                                std::string err;
                                bool ok = startManagedSlamLaunch(launch_file, err);
                                respond(ok, ok ? ("Started SLAM: " + launch_file) : err);
                              });

      // 1.5 競合中の simple_localization を停止
      server_->registerAction({"stop_peer_launch", "Stop Localization", "danger", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                std::thread([this, respond]() {
                                  std::string msg;
                                  bool ok = stopPeerLocalization(msg);
                                  if (!shutting_down_) publishSystemState();
                                  respond(ok, msg);
                                }).detach();
                              });

      // 2. SLAM Launch 停止
      server_->registerAction({"slam_stop", "Stop SLAM", "danger", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                std::thread([this, respond]() {
                                  bool stopped = false;
                                  {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    stopped = slam_proc_.stop(5000);
                                  }
                                  if (!shutting_down_) {
                                    publishSystemState();
                                  }
                                  if (stopped) {
                                    RCLCPP_INFO(this->get_logger(), "Stopped SLAM launch process.");
                                    respond(true, "SLAM stopped.");
                                  } else {
                                    respond(false, "SLAM is not currently running.");
                                  }
                                }).detach();
                              });

      // 3. Launch ファイル一覧更新 / ディレクトリ変更
      server_->registerAction({"refresh_launch_files", "Refresh Launch", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string new_dir = extractJsonStringField(raw_json, "launch_dir");
                                if (raw_json.find("\"launch_dir\"") != std::string::npos) {
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  custom_launch_dir_ = new_dir;
                                }
                                publishSystemState();
                                auto files = scanLaunchFiles(getLaunchSearchDirs());
                                respond(true, "Found " + std::to_string(files.size()) + " launch file(s).");
                              });

      // 3.5 Viewer リセット（表示中の点群・マップ・パス・TF・ログを全消去）
      server_->registerAction({"viewer_reset", "Clear Viewer", "default", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                global_pt_count_  = 0;
                                local_pt_count_   = 0;
                                current_pt_count_ = 0;
                                path_pt_count_    = 0;
                                if (tf_buffer_) {
                                  tf_buffer_->clear();
                                }
                                {
                                  std::lock_guard<std::mutex> lock(diag_mtx_);
                                  diagnostics_map_.clear();
                                }
                                publishDiagnosticsSnapshot(true);
                                server_->clearVisualState();
                                RCLCPP_INFO(this->get_logger(), "Web Viewer display state cleared.");
                                respond(true, "Viewer cleared.");
                              });

      // 3.6 診断ステータス履歴クリア
      server_->registerAction({"diagnostics_clear", "Clear Diagnostics", "default", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                {
                                  std::lock_guard<std::mutex> lock(diag_mtx_);
                                  diagnostics_map_.clear();
                                }
                                publishDiagnosticsSnapshot(true);
                                respond(true, "Diagnostics cleared.");
                              });

      // 4. Rosbag 記録開始
      server_->registerAction({"rosbag_start", "Start Rosbag", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string dir_raw  = extractJsonStringField(raw_json, "dir");
                                std::string bag_name = sanitizeBagPrefix(extractJsonStringField(raw_json, "bag_name"));
                                bool record_all      = extractJsonBoolField(raw_json, "record_all", false);
                                auto topics          = extractJsonStringArrayField(raw_json, "topics");

                                if (dir_raw.empty()) {
                                  dir_raw = default_rosbag_dir_;
                                }
                                std::string expanded_dir = expandHomePath(dir_raw);

                                std::error_code ec;
                                std::filesystem::create_directories(expanded_dir, ec);
                                if (ec) {
                                  respond(false, "Failed to create directory '" + expanded_dir + "': " + ec.message());
                                  return;
                                }

                                std::string prefix      = bag_name.empty() ? "rosbag" : bag_name;
                                std::string output_path = (std::filesystem::path(expanded_dir) / (prefix + "_" + makeTimestampString())).string();

                                std::vector<std::string> args = {"ros2", "bag", "record", "--disable-keyboard-controls", "-o", output_path};
                                size_t valid_topic_count      = 0;

                                if (record_all) {
                                  args.push_back("-a");
                                } else {
                                  for (const auto& t : topics) {
                                    if (t.empty() || t[0] != '/' || t.find_first_of(" \t\r\n") != std::string::npos) continue;
                                    args.push_back(t);
                                    ++valid_topic_count;
                                  }
                                  if (valid_topic_count == 0) {
                                    respond(false, "No topics selected for rosbag recording.");
                                    return;
                                  }
                                }

                                std::string err;
                                bool ok = false;
                                {
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  active_rosbag_dir_         = dir_raw;
                                  active_rosbag_topic_count_ = valid_topic_count;
                                  ok                         = rosbag_proc_.start(args, output_path, dir_raw, err);
                                }
                                publishSystemState();
                                if (!ok) {
                                  RCLCPP_WARN(this->get_logger(), "Failed to start rosbag recording: %s", err.c_str());
                                  respond(false, err);
                                  return;
                                }

                                RCLCPP_INFO(this->get_logger(), "Started rosbag recording -> %s (%zu topics)", output_path.c_str(),
                                            valid_topic_count);
                                // Check briefly whether ros2 bag record exited immediately (e.g., missing rosbag2 or bad arg)
                                std::thread([this, output_path, respond]() {
                                  std::this_thread::sleep_for(std::chrono::milliseconds(500));
                                  if (!rosbag_proc_.isRunning()) {
                                    std::string detail = rosbag_proc_.getLastOutput();
                                    if (!shutting_down_) publishSystemState();
                                    std::string msg = "ros2 bag record exited immediately.";
                                    if (!detail.empty()) msg += " (" + detail + ")";
                                    RCLCPP_ERROR(this->get_logger(), "%s", msg.c_str());
                                    respond(false, msg);
                                  } else {
                                    respond(true, "Recording rosbag to " + output_path);
                                  }
                                }).detach();
                              });

      // 5. Rosbag 記録停止
      server_->registerAction({"rosbag_stop", "Stop Rosbag", "danger", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                std::thread([this, respond]() {
                                  std::string saved_path;
                                  bool stopped = false;
                                  {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    auto st    = rosbag_proc_.getStatus();
                                    saved_path = st.label;
                                    stopped    = rosbag_proc_.stop(8000);
                                  }
                                  if (!shutting_down_) {
                                    publishSystemState();
                                    publishRosbagList();
                                  }
                                  if (!stopped) {
                                    respond(false, "Rosbag is not currently recording.");
                                    return;
                                  }

                                  namespace fs = std::filesystem;
                                  std::error_code ec;
                                  if (!saved_path.empty() && fs::exists(saved_path, ec) && fs::is_directory(saved_path, ec)) {
                                    uint64_t total_bytes = 0;
                                    size_t file_cnt      = 0;
                                    for (const auto& sub : fs::recursive_directory_iterator(saved_path, ec)) {
                                      if (sub.is_regular_file(ec)) {
                                        file_cnt++;
                                        total_bytes += sub.file_size(ec);
                                      }
                                    }
                                    std::ostringstream ss;
                                    ss << std::fixed << std::setprecision(1) << "Rosbag saved: " << saved_path << " (" << file_cnt << " files, "
                                       << (static_cast<double>(total_bytes) / (1024.0 * 1024.0)) << " MB)";
                                    RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
                                    respond(true, ss.str());
                                  } else {
                                    std::string detail = rosbag_proc_.getLastOutput();
                                    std::string msg    = "Rosbag stopped, but no files were saved at " + saved_path;
                                    if (!detail.empty()) msg += " (" + detail + ")";
                                    RCLCPP_WARN(this->get_logger(), "%s", msg.c_str());
                                    respond(false, msg);
                                  }
                                }).detach();
                              });

      // 5.5 Rosbag 一覧取得
      server_->registerAction({"rosbag_list", "List Rosbags", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string dir = extractJsonStringField(raw_json, "dir");
                                publishRosbagList(dir);
                                respond(true, "Rosbag list updated.");
                              });

      // 5.6 Rosbag 削除（確認フラグ必須・複数削除対応）
      server_->registerAction({"rosbag_delete", "Delete Rosbags", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (!extractJsonBoolField(raw_json, "confirm", false)) {
                                  respond(false, "Deletion requires confirmation.");
                                  return;
                                }
                                std::string dir = extractJsonStringField(raw_json, "dir");
                                auto names      = extractJsonStringArrayField(raw_json, "names");
                                if (names.empty()) {
                                  std::string single = extractJsonStringField(raw_json, "name");
                                  if (!single.empty()) names.push_back(single);
                                }
                                if (names.empty()) {
                                  respond(false, "No rosbag selected for deletion.");
                                  return;
                                }

                                std::thread([this, dir, names = std::move(names), respond]() {
                                  std::string target_dir = dir;
                                  if (target_dir.empty()) {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    target_dir = active_rosbag_dir_.empty() ? default_rosbag_dir_ : active_rosbag_dir_;
                                  }
                                  auto bag_st              = rosbag_proc_.getStatus();
                                  std::string active_path  = bag_st.running ? bag_st.label : "";

                                  size_t deleted_cnt       = 0;
                                  uint64_t total_freed     = 0;
                                  std::vector<std::string> errors;

                                  for (const auto& name : names) {
                                    uint64_t freed = 0;
                                    std::string err;
                                    if (deleteRosbagDirectory(target_dir, name, active_path, freed, err)) {
                                      deleted_cnt++;
                                      total_freed += freed;
                                      RCLCPP_INFO(this->get_logger(), "Deleted rosbag: %s (freed %llu bytes)", name.c_str(),
                                                  static_cast<unsigned long long>(freed));
                                    } else {
                                      RCLCPP_WARN(this->get_logger(), "Failed to delete rosbag '%s': %s", name.c_str(), err.c_str());
                                      errors.push_back(err);
                                    }
                                  }

                                  if (!shutting_down_) {
                                    {
                                      std::lock_guard<std::mutex> lock(sys_mtx_);
                                      last_metrics_time_ = {};
                                    }
                                    publishSystemState();
                                    publishRosbagList(target_dir);
                                  }

                                  std::ostringstream msg;
                                  double freed_mb = static_cast<double>(total_freed) / (1024.0 * 1024.0);
                                  msg << std::fixed << std::setprecision(1);
                                  if (deleted_cnt > 0) {
                                    msg << "Deleted " << deleted_cnt << " rosbag(s)";
                                    if (freed_mb >= 1024.0) {
                                      msg << " (freed " << (freed_mb / 1024.0) << " GB)";
                                    } else {
                                      msg << " (freed " << freed_mb << " MB)";
                                    }
                                  }
                                  if (!errors.empty()) {
                                    if (deleted_cnt > 0) msg << ". Errors: ";
                                    msg << errors.front();
                                  }
                                  respond(deleted_cnt > 0 && errors.empty(), msg.str());
                                }).detach();
                              });

      // 5.7 保存済みマップ一覧取得
      server_->registerAction({"map_list", "List Saved Maps", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string dir = extractJsonStringField(raw_json, "dir");
                                if (!dir.empty()) {
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  active_map_dir_ = dir;
                                }
                                publishMapList(dir);
                                respond(true, "Saved map list updated.");
                              });

      // 5.8 保存済みマップ削除（確認フラグ必須・複数削除対応）
      server_->registerAction({"map_delete", "Delete Saved Maps", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (!extractJsonBoolField(raw_json, "confirm", false)) {
                                  respond(false, "Deletion requires confirmation.");
                                  return;
                                }
                                std::string dir = extractJsonStringField(raw_json, "dir");
                                auto names      = extractJsonStringArrayField(raw_json, "names");
                                if (names.empty()) {
                                  std::string single = extractJsonStringField(raw_json, "name");
                                  if (!single.empty()) names.push_back(single);
                                }
                                if (names.empty()) {
                                  respond(false, "No saved map selected for deletion.");
                                  return;
                                }

                                std::thread([this, dir, names = std::move(names), respond]() {
                                  std::string target_dir = dir;
                                  if (target_dir.empty()) {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    target_dir = active_map_dir_.empty() ? default_map_dir_ : active_map_dir_;
                                  }

                                  size_t deleted_cnt   = 0;
                                  uint64_t total_freed = 0;
                                  std::vector<std::string> errors;

                                  for (const auto& name : names) {
                                    uint64_t freed = 0;
                                    std::string err;
                                    if (deleteSavedMapDirectory(target_dir, name, freed, err)) {
                                      deleted_cnt++;
                                      total_freed += freed;
                                      RCLCPP_INFO(this->get_logger(), "Deleted saved map: %s (freed %llu bytes)", name.c_str(),
                                                  static_cast<unsigned long long>(freed));
                                    } else {
                                      RCLCPP_WARN(this->get_logger(), "Failed to delete saved map '%s': %s", name.c_str(), err.c_str());
                                      errors.push_back(err);
                                    }
                                  }

                                  if (!shutting_down_) {
                                    {
                                      std::lock_guard<std::mutex> lock(sys_mtx_);
                                      last_metrics_time_ = {};
                                    }
                                    publishSystemState();
                                    publishMapList(target_dir);
                                  }

                                  std::ostringstream msg;
                                  double freed_mb = static_cast<double>(total_freed) / (1024.0 * 1024.0);
                                  msg << std::fixed << std::setprecision(1);
                                  if (deleted_cnt > 0) {
                                    msg << "Deleted " << deleted_cnt << " map(s)";
                                    if (freed_mb >= 1024.0) {
                                      msg << " (freed " << (freed_mb / 1024.0) << " GB)";
                                    } else {
                                      msg << " (freed " << freed_mb << " MB)";
                                    }
                                  }
                                  if (!errors.empty()) {
                                    if (deleted_cnt > 0) msg << ". Errors: ";
                                    msg << errors.front();
                                  }
                                  respond(deleted_cnt > 0 && errors.empty(), msg.str());
                                }).detach();
                              });

      // 6. ROS トピック一覧更新
      server_->registerAction({"refresh_topics", "Refresh Topics", "default", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                publishSystemState();
                                respond(true, "Topic list refreshed.");
                              });

      // 6.5 YAML パラメータファイル一覧取得 / ディレクトリ変更
      server_->registerAction({"config_list", "List Configs", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (raw_json.find("\"config_dir\"") != std::string::npos) {
                                  std::string new_dir = extractJsonStringField(raw_json, "config_dir");
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  custom_config_dir_ = new_dir;
                                }
                                publishConfigList();
                                auto files = scanConfigFiles(getConfigSearchDirs());
                                respond(true, "Found " + std::to_string(files.size()) + " YAML file(s).");
                              });

      // 6.6 YAML パラメータ読み込み
      server_->registerAction({"config_read", "Read Config", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string file = extractJsonStringField(raw_json, "file");
                                std::string err;
                                if (publishConfigData(file, err)) {
                                  respond(true, "Loaded " + file);
                                } else {
                                  respond(false, err);
                                }
                              });

      // 6.7 YAML パラメータ一括保存 (コメント・書式保持)
      server_->registerAction({"config_save_params", "Save Config Params", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string file = extractJsonStringField(raw_json, "file");
                                auto keys        = extractJsonStringArrayField(raw_json, "keys");
                                auto values      = extractJsonStringArrayField(raw_json, "values");

                                std::string full_path = resolveConfigFilePath(file);
                                if (full_path.empty()) {
                                  respond(false, "Config file not found: " + file);
                                  return;
                                }
                                if (keys.empty() || keys.size() != values.size()) {
                                  respond(false, "No parameter updates specified.");
                                  return;
                                }

                                std::vector<std::pair<std::string, std::string>> updates;
                                updates.reserve(keys.size());
                                for (size_t i = 0; i < keys.size(); ++i) {
                                  updates.emplace_back(keys[i], values[i]);
                                }

                                size_t updated_cnt = 0;
                                std::string err;
                                if (!updateYamlParametersInPlace(full_path, updates, updated_cnt, err)) {
                                  respond(false, err);
                                  return;
                                }

                                RCLCPP_INFO(this->get_logger(), "Updated %zu parameter(s) in %s", updated_cnt, full_path.c_str());
                                publishConfigData(file, err);
                                std::string msg = "Saved " + std::to_string(updated_cnt) + " change(s) to " + file;
                                if (slam_proc_.isRunning()) {
                                  msg += " (Restart SLAM to apply)";
                                }
                                respond(true, msg);
                              });

      // 6.8 YAML 生テキスト保存
      server_->registerAction({"config_save_raw", "Save Raw YAML", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string file      = extractJsonStringField(raw_json, "file");
                                std::string raw_text  = extractJsonStringField(raw_json, "raw");
                                std::string full_path = resolveConfigFilePath(file);
                                if (full_path.empty()) {
                                  respond(false, "Config file not found: " + file);
                                  return;
                                }

                                std::ofstream ofs(full_path, std::ios::trunc);
                                if (!ofs) {
                                  respond(false, "Failed to write file: " + full_path);
                                  return;
                                }
                                ofs << raw_text;
                                if (!raw_text.empty() && raw_text.back() != '\n') ofs << "\n";
                                ofs.close();

                                RCLCPP_INFO(this->get_logger(), "Saved raw YAML: %s", full_path.c_str());
                                std::string err;
                                publishConfigData(file, err);
                                std::string msg = "Saved " + file;
                                if (slam_proc_.isRunning()) {
                                  msg += " (Restart SLAM to apply)";
                                }
                                respond(true, msg);
                              });

      // 7. PC シャットダウン (確認フラグ必須)
      server_->registerAction({"system_shutdown", "Shutdown", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (!extractJsonBoolField(raw_json, "confirm", false)) {
                                  respond(false, "Shutdown rejected: confirmation is required.");
                                  return;
                                }
                                RCLCPP_WARN(this->get_logger(), "Host PC shutdown requested from Web Viewer!");
                                std::thread([this, respond]() {
                                  {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    rosbag_proc_.stop(5000);
                                    slam_proc_.stop(5000);
                                  }
                                  if (!shutting_down_) {
                                    publishSystemState();
                                  }
                                  std::string msg;
                                  bool ok = executeShutdownCommand(shutdown_command_, msg);
                                  if (ok) {
                                    RCLCPP_WARN(this->get_logger(), "%s", msg.c_str());
                                  } else {
                                    RCLCPP_ERROR(this->get_logger(), "%s", msg.c_str());
                                  }
                                  respond(ok, msg);
                                }).detach();
                              });
    }

    /**
     * @brief Register HTTP GET endpoints for downloading saved 3D point cloud and 2D occupancy grid maps
     */
    void registerMapHttpEndpoints() {
      // GET /api/maps/cloud?dir=~/map&name=20261229_211032 -> binary point cloud frame (same layout as WebBinaryType::GLOBAL_MAP)
      server_->registerHttpGetHandler("/api/maps/cloud", [this](const std::string& query) -> web_http_response_t {
        web_http_response_t resp;
        std::string dir  = extractUrlQueryParam(query, "dir");
        std::string name = extractUrlQueryParam(query, "name");
        if (dir.empty()) {
          std::lock_guard<std::mutex> lock(sys_mtx_);
          dir = active_map_dir_.empty() ? default_map_dir_ : active_map_dir_;
        }

        std::filesystem::path map_dir;
        std::string err;
        if (!resolveSavedMapDir(dir, name, map_dir, err)) {
          resp.status       = 404;
          resp.content_type = "text/plain; charset=utf-8";
          resp.body         = err;
          return resp;
        }

        std::string pcd_file, yaml_file, pgm_file;
        detectMapFilesInDir(map_dir, pcd_file, yaml_file, pgm_file);
        if (pcd_file.empty()) {
          resp.status       = 404;
          resp.content_type = "text/plain; charset=utf-8";
          resp.body         = "No 3D PCD map found in " + name;
          return resp;
        }

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        if (pcl::io::loadPCDFile<pcl::PointXYZ>((map_dir / pcd_file).string(), *cloud) != 0) {
          resp.status       = 500;
          resp.content_type = "text/plain; charset=utf-8";
          resp.body         = "Failed to load PCD file: " + pcd_file;
          return resp;
        }

        const size_t total  = cloud->points.size();
        const size_t stride = (max_global_points_ > 0 && total > max_global_points_) ? ((total + max_global_points_ - 1) / max_global_points_) : 1;
        std::vector<float> xyz;
        xyz.reserve(((total + stride - 1) / stride) * 3);
        for (size_t i = 0; i < total; i += stride) {
          const auto& pt = cloud->points[i];
          if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
          xyz.push_back(pt.x);
          xyz.push_back(pt.y);
          xyz.push_back(pt.z);
        }

        uint32_t sent_pts = static_cast<uint32_t>(xyz.size() / 3);
        auto frame        = packPointCloudFrame(WebBinaryType::GLOBAL_MAP, xyz.data(), sent_pts);
        resp.status       = 200;
        resp.content_type = "application/octet-stream";
        resp.headers.emplace_back("X-Map-Total-Points", std::to_string(total));
        resp.headers.emplace_back("X-Map-Sent-Points", std::to_string(sent_pts));
        resp.headers.emplace_back("X-Map-File", pcd_file);
        resp.body.assign(reinterpret_cast<const char*>(frame.data()), frame.size());
        return resp;
      });

      // GET /api/maps/grid?dir=~/map&name=20261229_211032 -> binary occupancy grid frame (same layout as WebBinaryType::GRID_MAP)
      server_->registerHttpGetHandler("/api/maps/grid", [this](const std::string& query) -> web_http_response_t {
        web_http_response_t resp;
        std::string dir  = extractUrlQueryParam(query, "dir");
        std::string name = extractUrlQueryParam(query, "name");
        if (dir.empty()) {
          std::lock_guard<std::mutex> lock(sys_mtx_);
          dir = active_map_dir_.empty() ? default_map_dir_ : active_map_dir_;
        }

        std::filesystem::path map_dir;
        std::string err;
        if (!resolveSavedMapDir(dir, name, map_dir, err)) {
          resp.status       = 404;
          resp.content_type = "text/plain; charset=utf-8";
          resp.body         = err;
          return resp;
        }

        saved_grid_map_t grid;
        if (!loadSaved2DMap(map_dir, grid, err)) {
          resp.status       = 404;
          resp.content_type = "text/plain; charset=utf-8";
          resp.body         = err;
          return resp;
        }

        auto frame        = packGridMapFrame(grid.width, grid.height, grid.resolution, grid.origin_x, grid.origin_y, grid.origin_z,
                                             grid.data.data(), grid.data.size());
        resp.status       = 200;
        resp.content_type = "application/octet-stream";
        resp.headers.emplace_back("X-Map-Width", std::to_string(grid.width));
        resp.headers.emplace_back("X-Map-Height", std::to_string(grid.height));
        resp.headers.emplace_back("X-Map-File", grid.file_name);
        resp.body.assign(reinterpret_cast<const char*>(frame.data()), frame.size());
        return resp;
      });
    }

    /**
     * @brief Collect system metrics, process states, ROS topics, and peer viewers and publish the state snapshot
     */
    void publishSystemState() {
      auto search_dirs  = getLaunchSearchDirs();
      auto launch_files = scanLaunchFiles(search_dirs);
      auto slam_st      = slam_proc_.getStatus();
      auto bag_st       = rosbag_proc_.getStatus();

      std::string bag_dir;
      std::string current_launch_dir;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        bag_dir            = active_rosbag_dir_.empty() ? default_rosbag_dir_ : active_rosbag_dir_;
        current_launch_dir = custom_launch_dir_.empty() ? default_launch_dir_ : custom_launch_dir_;
      }

      auto topics_map = this->get_topic_names_and_types();

      system_metrics_t metrics;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        auto now = std::chrono::steady_clock::now();
        if (last_metrics_time_.time_since_epoch().count() == 0 ||
            std::chrono::duration<double>(now - last_metrics_time_).count() >= 0.5) {
          last_metrics_      = sys_monitor_.sample(bag_dir);
          last_metrics_time_ = now;
        }
        metrics = last_metrics_;
      }

      // Detect whether SLAM nodes are active (either managed by slam_proc_ or started externally)
      bool slam_nodes_active = slam_st.running;
      if (!slam_nodes_active) {
        try {
          for (const auto& full : this->get_node_names()) {
            std::string base = full;
            auto slash       = base.find_last_of('/');
            if (slash != std::string::npos) base = base.substr(slash + 1);
            if (base == "pose_graph_optimizer" || base == "map_builder" || base == "loop_closure") {
              slam_nodes_active = true;
              break;
            }
          }
        } catch (const std::exception&) {
        }
      }

      if (viewer_registry_pub_) {
        std_msgs::msg::String reg_msg;
        reg_msg.data = "{\"id\":\"simple_slam\",\"label\":\"simple_slam\",\"description\":\"SLAM / Mapping\",\"port\":" +
                       std::to_string(server_port_) + ",\"launch_running\":" + (slam_nodes_active ? "true" : "false") +
                       ",\"launch_file\":\"" + escapeJsonString(slam_st.label) + "\"}";
        viewer_registry_pub_->publish(reg_msg);
      }

      const auto conflict   = detectPeerConflict();
      const auto nav_av     = detectMpcNavigation();
      const bool exp_av     = detectExplorer();
      std::string exp_state = "idle";
      {
        std::lock_guard<std::mutex> lock(explorer_mtx_);
        exp_state = exp_av ? explorer_state_ : "idle";
      }
      const char* act_mode  = slam_nodes_active ? "slam" : (conflict.active ? "localization" : "none");
      std::string twist_mode;
      bool ems_now = false;
      {
        std::lock_guard<std::mutex> lock(nav_mtx_);
        twist_mode = (active_twist_source_ == manual_cmd_vel_topic_) ? "manual" : "auto";
        ems_now    = ems_active_;
      }

      std::vector<peer_viewer_info_t> active_peers;
      {
        std::lock_guard<std::mutex> lock(peer_mtx_);
        auto now = std::chrono::steady_clock::now();
        for (auto it = peer_viewers_.begin(); it != peer_viewers_.end();) {
          if (std::chrono::duration<double>(now - it->second.last_seen).count() > 4.0) {
            it = peer_viewers_.erase(it);
          } else {
            active_peers.push_back(it->second);
            ++it;
          }
        }
      }

      std::ostringstream ss;
      ss << "{\"type\":\"system_state\",\"launch_dir\":\"" << escapeJsonString(current_launch_dir)
         << "\",\"default_launch_file\":\"" << escapeJsonString(default_launch_file_)
         << "\",\"active_mode\":\"" << act_mode
         << "\",\"conflict\":" << serializeConflictJson(conflict)
         << ",\"nav\":{\"available\":" << (nav_av.available ? "true" : "false")
         << ",\"can_manual\":" << (nav_av.can_manual ? "true" : "false")
         << ",\"can_goal\":" << (nav_av.can_goal ? "true" : "false")
         << ",\"twist_mode\":\"" << twist_mode
         << "\",\"ems\":" << (ems_now ? "true" : "false")
         << ",\"max_vx\":" << manual_max_vx_
         << ",\"max_vy\":" << manual_max_vy_
         << ",\"max_w\":" << manual_max_w_
         << ",\"holonomic\":" << (manual_holonomic_ ? "true" : "false") << "}"
         << ",\"explorer\":{\"available\":" << (exp_av ? "true" : "false")
         << ",\"state\":\"" << escapeJsonString(exp_state) << "\"}"
         << ",\"launch_files\":[";
      for (size_t i = 0; i < launch_files.size(); ++i) {
        if (i > 0) ss << ",";
        ss << "{\"name\":\"" << escapeJsonString(launch_files[i].name) << "\",\"path\":\"" << escapeJsonString(launch_files[i].path) << "\"}";
      }
      ss << "],\"slam\":{\"running\":" << (slam_st.running ? "true" : "false") << ",\"launch_file\":\"" << escapeJsonString(slam_st.label)
         << "\",\"uptime_sec\":" << slam_st.elapsed_sec << "},\"rosbag\":{\"recording\":" << (bag_st.running ? "true" : "false")
         << ",\"default_dir\":\"" << escapeJsonString(default_rosbag_dir_) << "\",\"dir\":\"" << escapeJsonString(bag_dir)
         << "\",\"output_path\":\"" << escapeJsonString(bag_st.label) << "\",\"duration_sec\":" << bag_st.elapsed_sec
         << ",\"topic_count\":" << active_rosbag_topic_count_.load() << "},\"maps\":{\"default_dir\":\""
         << escapeJsonString(default_map_dir_) << "\"},\"metrics\":{";
      ss << std::fixed << std::setprecision(1);
      ss << "\"cpu\":" << metrics.cpu_percent << ",\"cores\":[";
      for (size_t i = 0; i < metrics.cpu_cores.size(); ++i) {
        if (i > 0) ss << ",";
        ss << metrics.cpu_cores[i];
      }
      ss << "],\"mem_used_mb\":" << metrics.mem_used_mb << ",\"mem_total_mb\":" << metrics.mem_total_mb << ",\"mem_pct\":" << metrics.mem_percent
         << ",\"has_temp\":" << (metrics.has_temp ? "true" : "false") << ",\"temp_c\":" << metrics.cpu_temp_c
         << ",\"disk_free_gb\":" << metrics.disk_free_gb << ",\"disk_total_gb\":" << metrics.disk_total_gb
         << ",\"disk_pct\":" << metrics.disk_used_percent;
      ss << std::setprecision(2);
      ss << ",\"load\":[" << metrics.load_1m << "," << metrics.load_5m << "," << metrics.load_15m << "]},\"topics\":[";

      bool first_topic = true;
      for (const auto& kv : topics_map) {
        if (!first_topic) ss << ",";
        first_topic           = false;
        std::string type_name = kv.second.empty() ? "" : kv.second.front();
        ss << "{\"name\":\"" << escapeJsonString(kv.first) << "\",\"type\":\"" << escapeJsonString(type_name) << "\"}";
      }
      ss << "],\"viewers\":[{\"id\":\"simple_slam\",\"label\":\"simple_slam\",\"description\":\"SLAM / Mapping\",\"port\":" << server_port_
         << ",\"online\":true,\"current\":true,\"launch_running\":" << (slam_nodes_active ? "true" : "false")
         << ",\"launch_file\":\"" << escapeJsonString(slam_st.label) << "\"}";
      for (const auto& pv : active_peers) {
        const bool pv_run = pv.launch_running || (pv.id == "simple_localization" && conflict.active) ||
                            (pv.id == "mpc_navigation" && nav_av.available);
        ss << ",{\"id\":\"" << escapeJsonString(pv.id) << "\",\"label\":\"" << escapeJsonString(pv.label) << "\",\"description\":\""
           << escapeJsonString(pv.description) << "\",\"port\":" << pv.port << ",\"online\":true,\"current\":false,\"launch_running\":"
           << (pv_run ? "true" : "false") << ",\"launch_file\":\"" << escapeJsonString(pv.launch_file) << "\"}";
      }
      ss << "]}";

      server_->updateSystemStateJson(ss.str());
      publishDiagnosticsSnapshot(false);
    }

    /**
     * @brief Handle incoming ROS 2 diagnostic array messages and update the cached diagnostics map
     * @param msg Incoming DiagnosticArray message
     */
    void diagnosticsCallback(const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) {
      if (shutting_down_ || !server_ || !msg) return;
      auto now           = std::chrono::steady_clock::now();
      bool level_changed = false;
      {
        std::lock_guard<std::mutex> lock(diag_mtx_);
        for (const auto& st : msg->status) {
          if (st.name.empty()) continue;
          auto it = diagnostics_map_.find(st.name);
          if (it == diagnostics_map_.end() || it->second.level != st.level || it->second.message != st.message) {
            level_changed = true;
          }
          diag_item_t item;
          item.level       = static_cast<uint8_t>(st.level);
          item.name        = st.name;
          item.hardware_id = st.hardware_id;
          item.message     = st.message;
          item.values.reserve(st.values.size());
          for (const auto& kv : st.values) {
            item.values.emplace_back(kv.key, kv.value);
          }
          item.last_seen           = now;
          diagnostics_map_[st.name] = std::move(item);
        }
      }
      publishDiagnosticsSnapshot(level_changed);
    }

    /**
     * @brief Serialize and publish the current diagnostics snapshot to web clients
     * @param force If true, bypass the minimum broadcast interval throttling
     */
    void publishDiagnosticsSnapshot(bool force) {
      if (!server_) return;
      auto now = std::chrono::steady_clock::now();
      std::vector<diag_item_t> items;
      {
        std::lock_guard<std::mutex> lock(diag_mtx_);
        if (!force && last_diag_broadcast_.time_since_epoch().count() > 0 &&
            std::chrono::duration<double>(now - last_diag_broadcast_).count() < 0.5) {
          return;
        }
        last_diag_broadcast_ = now;
        items.reserve(diagnostics_map_.size());
        for (const auto& kv : diagnostics_map_) {
          items.push_back(kv.second);
        }
      }

      std::ostringstream ss;
      ss << std::fixed << std::setprecision(1);
      ss << "{\"type\":\"diagnostics\",\"stale_timeout_sec\":" << diag_stale_timeout_sec_ << ",\"items\":[";
      for (size_t i = 0; i < items.size(); ++i) {
        if (i > 0) ss << ",";
        const auto& it   = items[i];
        double age_sec   = std::max(0.0, std::chrono::duration<double>(now - it.last_seen).count());
        bool is_stale    = (it.level == 3) || (age_sec > diag_stale_timeout_sec_);
        uint8_t eff_lvl  = is_stale ? 3 : it.level;
        ss << "{\"name\":\"" << escapeJsonString(it.name) << "\",\"hardware_id\":\"" << escapeJsonString(it.hardware_id)
           << "\",\"level\":" << static_cast<int>(eff_lvl) << ",\"raw_level\":" << static_cast<int>(it.level)
           << ",\"stale\":" << (is_stale ? "true" : "false") << ",\"age_sec\":" << age_sec << ",\"message\":\""
           << escapeJsonString(it.message) << "\",\"values\":[";
        for (size_t j = 0; j < it.values.size(); ++j) {
          if (j > 0) ss << ",";
          ss << "{\"k\":\"" << escapeJsonString(it.values[j].first) << "\",\"v\":\"" << escapeJsonString(it.values[j].second) << "\"}";
        }
        ss << "]}";
      }
      ss << "]}";
      server_->updateDiagnosticsJson(ss.str());
    }

    /**
     * @brief Scan the rosbag directory and broadcast the list of rosbags and disk stats to web clients
     * @param dir_override Optional directory path overriding the active rosbag directory
     */
    void publishRosbagList(const std::string& dir_override = "") {
      std::string target_dir = dir_override;
      if (target_dir.empty()) {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        target_dir = active_rosbag_dir_.empty() ? default_rosbag_dir_ : active_rosbag_dir_;
      }

      auto bag_st             = rosbag_proc_.getStatus();
      std::string active_path = bag_st.running ? bag_st.label : "";
      auto bags               = scanRosbags(target_dir, active_path);

      std::string expanded = expandHomePath(target_dir);
      std::error_code ec;
      bool dir_exists = std::filesystem::exists(expanded, ec) && std::filesystem::is_directory(expanded, ec);

      uint64_t total_bytes = 0;
      for (const auto& b : bags) total_bytes += b.size_bytes;

      // Disk free space for this directory
      std::filesystem::path sp_target(expanded);
      while (!sp_target.empty() && !std::filesystem::exists(sp_target, ec)) {
        auto parent = sp_target.parent_path();
        if (parent == sp_target) break;
        sp_target = parent;
      }
      if (sp_target.empty() || !std::filesystem::exists(sp_target, ec)) sp_target = "/";
      auto si              = std::filesystem::space(sp_target, ec);
      double disk_free_gb  = (!ec && si.capacity > 0) ? (static_cast<double>(si.available) / (1024.0 * 1024.0 * 1024.0)) : 0.0;
      double disk_total_gb = (!ec && si.capacity > 0) ? (static_cast<double>(si.capacity) / (1024.0 * 1024.0 * 1024.0)) : 0.0;

      std::ostringstream ss;
      ss << "{\"type\":\"rosbag_list\",\"dir\":\"" << escapeJsonString(target_dir) << "\",\"resolved_dir\":\"" << escapeJsonString(expanded)
         << "\",\"exists\":" << (dir_exists ? "true" : "false") << ",\"total_bytes\":" << total_bytes;
      ss << std::fixed << std::setprecision(1) << ",\"disk_free_gb\":" << disk_free_gb << ",\"disk_total_gb\":" << disk_total_gb << ",\"bags\":[";
      for (size_t i = 0; i < bags.size(); ++i) {
        if (i > 0) ss << ",";
        const auto& b = bags[i];
        ss << "{\"name\":\"" << escapeJsonString(b.name) << "\",\"storage\":\"" << escapeJsonString(b.storage_type) << "\",\"modified\":\""
           << escapeJsonString(b.modified_str) << "\",\"size_bytes\":" << b.size_bytes << ",\"file_count\":" << b.file_count
           << ",\"has_metadata\":" << (b.has_metadata ? "true" : "false") << ",\"is_recording\":" << (b.is_recording ? "true" : "false") << "}";
      }
      ss << "]}";

      server_->broadcastJson(ss.str());
    }

    /**
     * @brief Scan the saved map directory and broadcast the list of maps and disk stats to web clients
     * @param dir_override Optional directory path overriding the active map directory
     */
    void publishMapList(const std::string& dir_override = "") {
      std::string target_dir = dir_override;
      if (target_dir.empty()) {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        target_dir = active_map_dir_.empty() ? default_map_dir_ : active_map_dir_;
      }

      auto maps            = scanSavedMaps(target_dir);
      std::string expanded = expandHomePath(target_dir);
      std::error_code ec;
      bool dir_exists = std::filesystem::exists(expanded, ec) && std::filesystem::is_directory(expanded, ec);

      uint64_t total_bytes = 0;
      for (const auto& m : maps) total_bytes += m.size_bytes;

      std::filesystem::path sp_target(expanded);
      while (!sp_target.empty() && !std::filesystem::exists(sp_target, ec)) {
        auto parent = sp_target.parent_path();
        if (parent == sp_target) break;
        sp_target = parent;
      }
      if (sp_target.empty() || !std::filesystem::exists(sp_target, ec)) sp_target = "/";
      auto si              = std::filesystem::space(sp_target, ec);
      double disk_free_gb  = (!ec && si.capacity > 0) ? (static_cast<double>(si.available) / (1024.0 * 1024.0 * 1024.0)) : 0.0;
      double disk_total_gb = (!ec && si.capacity > 0) ? (static_cast<double>(si.capacity) / (1024.0 * 1024.0 * 1024.0)) : 0.0;

      std::ostringstream ss;
      ss << "{\"type\":\"map_list\",\"dir\":\"" << escapeJsonString(target_dir) << "\",\"resolved_dir\":\"" << escapeJsonString(expanded)
         << "\",\"exists\":" << (dir_exists ? "true" : "false") << ",\"total_bytes\":" << total_bytes;
      ss << std::fixed << std::setprecision(1) << ",\"disk_free_gb\":" << disk_free_gb << ",\"disk_total_gb\":" << disk_total_gb << ",\"maps\":[";
      for (size_t i = 0; i < maps.size(); ++i) {
        if (i > 0) ss << ",";
        const auto& m = maps[i];
        ss << "{\"name\":\"" << escapeJsonString(m.name) << "\",\"has_3d\":" << (m.has_3d ? "true" : "false")
           << ",\"has_2d\":" << (m.has_2d ? "true" : "false") << ",\"pcd_file\":\"" << escapeJsonString(m.pcd_file)
           << "\",\"pgm_file\":\"" << escapeJsonString(m.pgm_file) << "\",\"yaml_file\":\"" << escapeJsonString(m.yaml_file)
           << "\",\"modified\":\"" << escapeJsonString(m.modified_str) << "\",\"size_bytes\":" << m.size_bytes
           << ",\"pcd_bytes\":" << m.pcd_bytes << ",\"pgm_bytes\":" << m.pgm_bytes << ",\"file_count\":" << m.file_count
           << std::setprecision(3) << ",\"grid_resolution\":" << m.grid_resolution << std::setprecision(1) << "}";
      }
      ss << "]}";

      server_->broadcastJson(ss.str());
    }

    /**
     * @brief Look up the latest transform from the odom frame to the map frame
     * @return 4x4 homogeneous transform matrix from odom to map, or identity if unavailable
     */
    Eigen::Matrix4f lookupMapToOdom() const {
      try {
        geometry_msgs::msg::TransformStamped t = tf_buffer_->lookupTransform(map_frame_id_, odom_frame_id_, tf2::TimePointZero);
        return tf2::transformToEigen(t.transform).matrix().cast<float>();
      } catch (const tf2::TransformException&) {
        return Eigen::Matrix4f::Identity();
      }
    }

    /**
     * @brief Extract finite XYZ coordinates from a PointCloud2 message with optional downsampling and transformation
     * @param msg Input PointCloud2 message
     * @param max_points Maximum number of points to retain (0 for unlimited)
     * @param transform Optional 4x4 transform matrix applied to each extracted point
     * @return Flat vector of interleaved x, y, z float coordinates
     */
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

    /**
     * @brief Handle global map PointCloud2 updates and push them to the web viewer binary layer
     * @param msg Incoming global map PointCloud2 message
     */
    void globalMapCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      auto xyz          = extractPoints(msg, max_global_points_, nullptr);
      uint32_t pt_count = static_cast<uint32_t>(xyz.size() / 3);
      global_pt_count_  = pt_count;
      auto frame        = packPointCloudFrame(WebBinaryType::GLOBAL_MAP, xyz.data(), pt_count);
      server_->updateBinaryLayer(WebBinaryType::GLOBAL_MAP, std::move(frame));
    }

    /**
     * @brief Handle local map PointCloud2 updates, transform to map frame, and push to the web viewer
     * @param msg Incoming local map PointCloud2 message
     */
    void localMapCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      if (server_->clientCount() == 0) return;
      Eigen::Matrix4f map_to_odom = lookupMapToOdom();
      auto xyz                    = extractPoints(msg, max_local_points_, &map_to_odom);
      uint32_t pt_count           = static_cast<uint32_t>(xyz.size() / 3);
      local_pt_count_             = pt_count;
      auto frame                  = packPointCloudFrame(WebBinaryType::LOCAL_MAP, xyz.data(), pt_count);
      server_->updateBinaryLayer(WebBinaryType::LOCAL_MAP, std::move(frame));
    }

    /**
     * @brief Handle rate-limited current scan PointCloud2 updates, transform to map frame, and push to the web viewer
     * @param msg Incoming current scan PointCloud2 message
     */
    void currentCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      if (server_->clientCount() == 0) return;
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

    /**
     * @brief Handle optimized trajectory Path updates and push polyline points to the web viewer
     * @param msg Incoming Path message
     */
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

    /**
     * @brief Handle 2D OccupancyGrid map updates and push the packed grid frame to the web viewer
     * @param msg Incoming OccupancyGrid message
     */
    void gridMapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
      const uint32_t w = msg->info.width;
      const uint32_t h = msg->info.height;
      if (w == 0 || h == 0 || msg->data.size() < static_cast<size_t>(w) * h) return;

      auto frame = packGridMapFrame(w, h, msg->info.resolution, static_cast<float>(msg->info.origin.position.x),
                                    static_cast<float>(msg->info.origin.position.y), static_cast<float>(msg->info.origin.position.z),
                                    msg->data.data(), static_cast<size_t>(w) * h);
      server_->updateBinaryLayer(WebBinaryType::GRID_MAP, std::move(frame));
    }

    /**
     * @brief Forward ROS 2 /rosout log messages to the web viewer log stream
     * @param msg Incoming ROS 2 Log message
     */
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

    /**
     * @brief Append a 4x4 column-major matrix as a JSON array of 16 floats
     * @param ss Output string stream to append to
     * @param m 4x4 matrix to serialize
     */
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

    /**
     * @brief Look up current robot map and odometry poses via TF and publish pose and point count stats
     */
    void publishPoseAndStats() {
      // Deadman safety timeout for manual joystick commands
      {
        bool need_zero = false;
        {
          std::lock_guard<std::mutex> lock(nav_mtx_);
          if (manual_cmd_active_ && last_manual_cmd_time_.time_since_epoch().count() > 0 &&
              std::chrono::duration<double>(std::chrono::steady_clock::now() - last_manual_cmd_time_).count() > manual_timeout_sec_) {
            manual_cmd_active_ = false;
            need_zero          = true;
          }
        }
        if (need_zero && manual_cmd_pub_) {
          manual_cmd_pub_->publish(geometry_msgs::msg::Twist{});
        }
      }

      if (server_->clientCount() == 0) return;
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

      bool has_goal_now = false;
      Eigen::Vector4d goal_now(0.0, 0.0, 0.0, 0.0);
      bool ems_now = false;
      std::string twist_mode_now;
      {
        std::lock_guard<std::mutex> lock(nav_mtx_);
        has_goal_now   = has_goal_;
        goal_now       = goal_pose_;
        ems_now        = ems_active_;
        twist_mode_now = (active_twist_source_ == manual_cmd_vel_topic_) ? "manual" : "auto";
      }

      std::ostringstream ss;
      ss << std::fixed << std::setprecision(4);
      ss << "{\"type\":\"pose\",\"has_pose\":" << (has_pose ? "true" : "false") << ",\"source\":\"" << escapeJsonString(pose_source)
         << "\",\"map_pose\":";
      appendMat4Json(ss, latest_pose);
      ss << ",\"has_odom\":" << (has_odom ? "true" : "false") << ",\"odom_pose\":";
      appendMat4Json(ss, odom_pose);
      if (has_goal_now) {
        ss << ",\"goal\":[" << goal_now.x() << "," << goal_now.y() << "," << goal_now.z() << "," << goal_now.w() << "]";
      } else {
        ss << ",\"goal\":null";
      }
      ss << ",\"ems\":" << (ems_now ? "true" : "false") << ",\"twist_mode\":\"" << twist_mode_now
         << "\",\"counts\":{\"global\":" << global_pt_count_.load() << ",\"local\":" << local_pt_count_.load()
         << ",\"current\":" << current_pt_count_.load() << ",\"path\":" << path_pt_count_.load()
         << "},\"clients\":" << server_->clientCount() << "}";

      server_->updatePoseJson(ss.str());
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::WebViewer)
