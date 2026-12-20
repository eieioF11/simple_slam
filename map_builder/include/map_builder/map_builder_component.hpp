#pragma once

#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/map_builder_core.hpp"
#include "simple_slam/core/ros_cloud_utils.hpp"

namespace simple_slam {

  class MapBuilder : public ext_rclcpp::ExtensionNode {
  public:
    MapBuilder(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : ext_rclcpp::ExtensionNode("map_builder", options) {
      RCLCPP_INFO(this->get_logger(), "Starting Lightweight 2D Map Builder Node...");

      map_builder_config_t cfg;
      cfg.global_voxel_size = param<double>("map_builder.global_voxel_size", 0.05);
      cfg.grid_resolution   = param<double>("map_builder.grid_resolution", 0.05);
      cfg.grid_padding      = param<double>("map_builder.grid_padding", 1.0);
      cfg.max_ray_range     = param<double>("map_builder.max_ray_range", 20.0);

      core_ = std::make_unique<MapBuilderCore>(cfg);

      global_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_builder/global_map", rclcpp::QoS(1).transient_local());
      grid_map_pub_   = this->create_publisher<nav_msgs::msg::OccupancyGrid>("map", rclcpp::QoS(1).transient_local());

      path_sub_ = this->create_subscription<nav_msgs::msg::Path>("optimized_path", rclcpp::QoS(10),
                                                                 std::bind(&MapBuilder::pathCallback, this, std::placeholders::_1));

      odom_sub_.subscribe(this, "scan_matcher/keyframe_odom");
      cloud_sub_.subscribe(this, "scan_matcher/out_points");

      sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(20), odom_sub_, cloud_sub_);
      sync_->registerCallback(std::bind(&MapBuilder::keyframeCallback, this, std::placeholders::_1, std::placeholders::_2));

      save_map_srv_ = this->create_service<std_srvs::srv::Trigger>(
          "save_map", std::bind(&MapBuilder::saveMapService, this, std::placeholders::_1, std::placeholders::_2));
    }

  private:
    std::unique_ptr<MapBuilderCore> core_;

    using SyncPolicy = message_filters::sync_policies::ExactTime<nav_msgs::msg::Odometry, sensor_msgs::msg::PointCloud2>;
    message_filters::Subscriber<nav_msgs::msg::Odometry> odom_sub_;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> cloud_sub_;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr global_map_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_map_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_map_srv_;

    void saveMapService(const std::shared_ptr<std_srvs::srv::Trigger::Request> req, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
      (void)req;
      map_save_result_t save_res = core_->saveMaps();
      res->success               = save_res.success;
      res->message               = save_res.message;

      for (const auto& err : save_res.errors) {
        RCLCPP_ERROR(this->get_logger(), "%s", err.c_str());
      }

      if (res->success) {
        RCLCPP_INFO(this->get_logger(), "%s", res->message.c_str());
      } else {
        RCLCPP_ERROR(this->get_logger(), "%s", res->message.c_str());
      }
    }

    void keyframeCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg, const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg) {
      int kf_id = -1;
      try {
        kf_id = std::stoi(odom_msg->child_frame_id);
      } catch (const std::exception&) {
        return;
      }

      Pose2D pose        = poseMsgToPose2D(odom_msg->pose.pose);
      PointCloud2D cloud = rosMsgToPointCloud2D(*cloud_msg);
      core_->addKeyframe(kf_id, pose, cloud);
    }

    void pathCallback(const nav_msgs::msg::Path::SharedPtr path_msg) {
      std::vector<std::pair<int, Pose2D>> optimized_poses;
      optimized_poses.reserve(path_msg->poses.size());

      for (const auto& pose_stamped : path_msg->poses) {
        int id = -1;
        try {
          id = std::stoi(pose_stamped.header.frame_id);
        } catch (const std::exception&) {
          continue;
        }
        optimized_poses.emplace_back(id, poseMsgToPose2D(pose_stamped.pose));
      }

      map_build_result_t res = core_->buildMap(optimized_poses);
      if (!res.updated) {
        return;
      }

      if (!res.global_cloud.empty()) {
        global_map_pub_->publish(pointCloud2DToRosMsg(res.global_cloud, path_msg->header.frame_id, path_msg->header.stamp));
      }

      if (!res.grid_map.empty()) {
        nav_msgs::msg::OccupancyGrid grid;
        grid.header                    = path_msg->header;
        grid.info.resolution           = static_cast<float>(res.grid_map.resolution);
        grid.info.width                = static_cast<uint32_t>(res.grid_map.width);
        grid.info.height               = static_cast<uint32_t>(res.grid_map.height);
        grid.info.origin.position.x    = res.grid_map.origin_x;
        grid.info.origin.position.y    = res.grid_map.origin_y;
        grid.info.origin.position.z    = res.grid_map.origin_z;
        grid.info.origin.orientation.w = 1.0;
        grid.data                      = std::move(res.grid_map.data);
        grid_map_pub_->publish(grid);
      }
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::MapBuilder)
