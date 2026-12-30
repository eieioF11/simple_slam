#pragma once

#include <cstdint>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include <geometry_msgs/msg/pose.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/map_builder_core.hpp"

namespace simple_slam {

  class MapBuilder : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct MapBuilder node, load parameters, and initialize map publishers, subscribers, and services
     * @param options ROS 2 node configuration options
     */
    MapBuilder(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : ext_rclcpp::ExtensionNode("map_builder", options) {
      RCLCPP_INFO(this->get_logger(), "Starting Map Builder Node...");

      map_builder_config_t cfg;
      cfg.global_voxel_size     = param<double>("map_builder.global_voxel_size", 0.2);
      cfg.grid_resolution       = param<double>("map_builder.grid_resolution", 0.05);
      cfg.z_min_filter          = param<double>("map_builder.z_min_filter", 0.1);
      cfg.z_max_filter          = param<double>("map_builder.z_max_filter", 1.5);
      cfg.use_relative_z_filter = param<bool>("map_builder.use_relative_z_filter", true);

      core_ = std::make_unique<MapBuilderCore>(cfg);

      global_map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_builder/global_map", rclcpp::QoS(1).transient_local());
      grid_map_pub_   = this->create_publisher<nav_msgs::msg::OccupancyGrid>("map", rclcpp::QoS(1).transient_local());

      path_sub_ = this->create_subscription<nav_msgs::msg::Path>("optimized_path", rclcpp::QoS(10),
                                                                 std::bind(&MapBuilder::pathCallback, this, std::placeholders::_1));

      odom_sub_.subscribe(this, "scan_matcher/keyframe_odom");
      cloud_sub_.subscribe(this, "scan_matcher/out_points");

      sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(50), odom_sub_, cloud_sub_);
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

    /**
     * @brief Convert a ROS geometry_msgs Pose into a 4x4 Eigen homogeneous transformation matrix
     * @param p ROS pose message
     * @return 4x4 homogeneous transformation matrix
     */
    static Eigen::Matrix4d toEigenPose(const geometry_msgs::msg::Pose& p) {
      Eigen::Matrix4d pose   = Eigen::Matrix4d::Identity();
      pose.block<3, 3>(0, 0) = Eigen::Quaterniond(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z).normalized().toRotationMatrix();
      pose(0, 3)             = p.position.x;
      pose(1, 3)             = p.position.y;
      pose(2, 3)             = p.position.z;
      return pose;
    }

    /**
     * @brief Service callback to save the global 3D point cloud and 2D occupancy grid maps to disk
     * @param req Trigger service request (unused)
     * @param res Trigger service response populated with save status and message
     */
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

    /**
     * @brief Store synchronized keyframe poses and point clouds in the map builder core
     * @param odom_msg Keyframe odometry message
     * @param cloud_msg Synchronized keyframe point cloud message
     */
    void keyframeCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& odom_msg, const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg) {
      int kf_id = -1;
      try {
        kf_id = std::stoi(odom_msg->child_frame_id);
      } catch (const std::exception&) {
        return;
      }

      // Skip invalid/fallback odometry scans so blurred clouds do not pollute the global map
      if (odom_msg->pose.covariance[0] >= 100.0) {
        return;
      }

      Eigen::Matrix4d pose = toEigenPose(odom_msg->pose.pose);
      pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::fromROSMsg(*cloud_msg, *cloud);

      core_->addKeyframe(kf_id, pose, cloud);
    }

    /**
     * @brief Rebuild and publish global 3D point cloud and 2D occupancy grid maps from the optimized path
     * @param path_msg Optimized trajectory path message
     */
    void pathCallback(const nav_msgs::msg::Path::SharedPtr path_msg) {
      std::vector<std::pair<int, Eigen::Matrix4d>> optimized_poses;
      optimized_poses.reserve(path_msg->poses.size());

      for (const auto& pose_stamped : path_msg->poses) {
        int id = -1;
        try {
          id = std::stoi(pose_stamped.header.frame_id);
        } catch (const std::exception&) {
          continue;
        }
        optimized_poses.emplace_back(id, toEigenPose(pose_stamped.pose));
      }

      map_build_result_t res = core_->buildMap(optimized_poses);
      if (!res.updated) {
        return;
      }

      if (res.global_cloud && !res.global_cloud->empty()) {
        sensor_msgs::msg::PointCloud2 map_msg;
        pcl::toROSMsg(*res.global_cloud, map_msg);
        map_msg.header = path_msg->header;
        global_map_pub_->publish(map_msg);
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