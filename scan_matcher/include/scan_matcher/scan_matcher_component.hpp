#pragma once

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include <Eigen/Dense>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <laser_geometry/laser_geometry.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "extension_node/extension_node.hpp"
#include "simple_slam/core/scan_matcher_core.hpp"

using namespace std::chrono_literals;

namespace simple_slam {

  class ScanMatcher : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct ScanMatcher node with ROS 2 node options
     * @param options ROS 2 node configuration options
     */
    ScanMatcher(const rclcpp::NodeOptions& options) : ScanMatcher("", options) {}

    /**
     * @brief Construct ScanMatcher node, load registration parameters, and initialize ROS 2 interfaces
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node configuration options
     */
    ScanMatcher(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("scan_matcher", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "Starting Scan Matcher Node...");

      odom_frame_id_             = param<std::string>("scan_matcher.odom_frame_id", "odom");
      base_frame_id_             = param<std::string>("scan_matcher.base_frame_id", "base_link");
      double smap_publish_rate   = param<double>("scan_matcher.storage_map.publish_rate", 1.0);
      if (smap_publish_rate <= 0.0) {
        smap_publish_rate = 1.0;
      }

      scan_matcher_config_t cfg;
      cfg.voxel_grid_size   = param<double>("scan_matcher.voxel_grid.size", 0.2);
      cfg.ror_radius        = param<double>("scan_matcher.radius_outlier_removal.radius", 0.5);
      cfg.ror_min_neighbors = param<int>("scan_matcher.radius_outlier_removal.min_neighbors", 2);

      cfg.kf_min_trans          = param<double>("scan_matcher.keyframe.min_trans", 0.5);
      cfg.kf_min_rot            = param<double>("scan_matcher.keyframe.min_rot", 0.3);
      cfg.local_map_window_size = static_cast<size_t>(param<int>("scan_matcher.local_map.window_size", 10));

      cfg.stop_velocity_trans = param<double>("scan_matcher.stop_velocity.trans", 0.01);
      cfg.stop_velocity_rot   = param<double>("scan_matcher.stop_velocity.rot", 0.008);

      cfg.icp_max_iterations                 = param<int>("scan_matcher.icp.max_iterations", 50);
      cfg.icp_transformation_epsilon         = param<double>("scan_matcher.icp.transformation_epsilon", 1e-6);
      cfg.icp_max_correspondence_distance    = param<double>("scan_matcher.icp.max_correspondence_distance", 1.0);
      cfg.ndt_resolution                     = param<double>("scan_matcher.ndt.resolution", 1.0);
      cfg.ndt_max_iterations                 = param<int>("scan_matcher.ndt.max_iterations", 35);
      cfg.ndt_transformation_epsilon         = param<double>("scan_matcher.ndt.transformation_epsilon", 0.01);
      cfg.ndt_step_size                      = param<double>("scan_matcher.ndt.step_size", 0.1);
      cfg.gicp_max_iterations                = param<int>("scan_matcher.gicp.max_iterations", 50);
      cfg.gicp_transformation_epsilon        = param<double>("scan_matcher.gicp.transformation_epsilon", 1e-6);
      cfg.gicp_max_correspondence_distance   = param<double>("scan_matcher.gicp.max_correspondence_distance", 1.0);
      cfg.sgicp_num_threads                  = param<int>("scan_matcher.sgicp.num_threads", 4);
      cfg.sgicp_max_iterations               = param<int>("scan_matcher.sgicp.max_iterations", 50);
      cfg.sgicp_correspondence_randomness    = param<int>("scan_matcher.sgicp.correspondence_randomness", 20);
      cfg.sgicp_max_correspondence_distance  = param<double>("scan_matcher.sgicp.max_correspondence_distance", 1.0);
      cfg.sgicp_voxel_resolution             = param<double>("scan_matcher.sgicp.voxel_resolution", 1.0);
      cfg.sgicp_registration_type            = param<std::string>("scan_matcher.sgicp.registration_type", "VGICP");

      int matcher_type_int = param<int>("scan_matcher.type", 0);
      if (!ScanMatcherCore::isValidType(matcher_type_int)) {
        RCLCPP_ERROR(this->get_logger(), "Invalid scan matcher type: %d", matcher_type_int);
        throw std::runtime_error("Invalid scan matcher type");
      }
      cfg.type = static_cast<ScanMatcherType>(matcher_type_int);
      RCLCPP_INFO(this->get_logger(), "Scan Matcher Type = %s", ScanMatcherCore::typeToString(cfg.type).c_str());

      core_ = std::make_unique<ScanMatcherCore>(cfg);

      tf_broadcaster_    = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      out_cloud_pub_     = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_matcher/out_points", rclcpp::QoS(10));
      map_pub_           = this->create_publisher<sensor_msgs::msg::PointCloud2>("scan_matcher/local_map", rclcpp::QoS(1));
      keyframe_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("scan_matcher/keyframe_odom", rclcpp::QoS(10));

      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>("in_points", rclcpp::SensorDataQoS(),
                                                                            std::bind(&ScanMatcher::cloudCallback, this, std::placeholders::_1));
      scan_sub_  = this->create_subscription<sensor_msgs::msg::LaserScan>("in_scan", rclcpp::SensorDataQoS(),
                                                                          std::bind(&ScanMatcher::scanCallback, this, std::placeholders::_1));

      timer_ = this->create_wall_timer(1s * (1.0 / smap_publish_rate), [this]() {
        auto local_map = core_->getLocalMap();
        if (local_map && !local_map->empty()) {
          sensor_msgs::msg::PointCloud2 map_msg;
          pcl::toROSMsg(*local_map, map_msg);
          map_msg.header.frame_id = odom_frame_id_;
          map_msg.header.stamp    = this->now();
          map_pub_->publish(map_msg);
        }
      });
    }

  private:
    std::string odom_frame_id_;
    std::string base_frame_id_;
    int keyframe_id_counter_ = 0;

    std::unique_ptr<ScanMatcherCore> core_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr out_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr keyframe_odom_pub_;

    laser_geometry::LaserProjection projector_;

    /**
     * @brief Project an incoming 2D LaserScan to a PointCloud2 and run 2D scan matching
     * @param msg Incoming 2D LaserScan message
     */
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
      auto cloud_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
      projector_.projectLaser(*msg, *cloud_msg);
      processCloud(cloud_msg, true);
    }

    /**
     * @brief Handle incoming 3D PointCloud2 messages and run 3D scan matching
     * @param msg Incoming PointCloud2 message
     */
    void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) { processCloud(msg, false); }

    /**
     * @brief Register an input point cloud against the local map and publish pose, TF, and aligned cloud
     * @param msg Input PointCloud2 message to align
     * @param is_2d_mode Whether to constrain scan matching to 2D planar motion
     */
    void processCloud(const sensor_msgs::msg::PointCloud2::SharedPtr& msg, bool is_2d_mode) {
      pcl::PointCloud<pcl::PointXYZ>::Ptr current_cloud(new pcl::PointCloud<pcl::PointXYZ>);
      pcl::fromROSMsg(*msg, *current_cloud);

      scan_matcher_result_t res = core_->processCloud(current_cloud, is_2d_mode);
      if (!res.success) {
        RCLCPP_WARN(this->get_logger(), "Scan matching failed. Using previous pose as current pose.");
        return;
      }

      if (res.is_init) {
        RCLCPP_INFO(this->get_logger(), "Initialized local map with first frame. (2D Mode: %s)", is_2d_mode ? "True" : "False");
      } else {
        RCLCPP_DEBUG(this->get_logger(), "Scan matching successful. Fitness score: %f", res.fitness_score);
      }

      publishTf(msg->header.stamp, res.pose);

      if (res.aligned_cloud && !res.aligned_cloud->empty()) {
        sensor_msgs::msg::PointCloud2 out_msg;
        pcl::toROSMsg(*res.aligned_cloud, out_msg);
        out_msg.header.frame_id = odom_frame_id_;
        out_msg.header.stamp    = msg->header.stamp;
        out_cloud_pub_->publish(out_msg);
      }

      if (res.is_keyframe) {
        publishKeyframeOdom(msg->header.stamp, res.pose, res.success);
      }
    }

    /**
     * @brief Broadcast the odom-to-base TF transform for the estimated pose
     * @param stamp Timestamp to attach to the transform
     * @param pose 4x4 homogeneous transformation matrix in the odometry frame
     */
    void publishTf(const rclcpp::Time& stamp, const Eigen::Matrix4d& pose) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp    = stamp;
      t.header.frame_id = odom_frame_id_;
      t.child_frame_id  = base_frame_id_;

      t.transform.translation.x = pose(0, 3);
      t.transform.translation.y = pose(1, 3);
      t.transform.translation.z = pose(2, 3);

      Eigen::Quaterniond q(pose.block<3, 3>(0, 0));
      q.normalize();
      t.transform.rotation.x = q.x();
      t.transform.rotation.y = q.y();
      t.transform.rotation.z = q.z();
      t.transform.rotation.w = q.w();

      tf_broadcaster_->sendTransform(t);
    }

    /**
     * @brief Publish keyframe odometry with an incremented keyframe ID and validity indicator
     * @param stamp Timestamp of the keyframe
     * @param pose 4x4 homogeneous transformation matrix of the keyframe
     * @param is_valid Whether scan matching succeeded for this keyframe
     */
    void publishKeyframeOdom(const rclcpp::Time& stamp, const Eigen::Matrix4d& pose, bool is_valid) {
      nav_msgs::msg::Odometry odom_msg;
      odom_msg.header.stamp    = stamp;
      odom_msg.header.frame_id = odom_frame_id_;
      odom_msg.child_frame_id  = std::to_string(keyframe_id_counter_++);

      odom_msg.pose.pose.position.x = pose(0, 3);
      odom_msg.pose.pose.position.y = pose(1, 3);
      odom_msg.pose.pose.position.z = pose(2, 3);

      Eigen::Quaterniond q(pose.block<3, 3>(0, 0));
      q.normalize();
      odom_msg.pose.pose.orientation.x = q.x();
      odom_msg.pose.pose.orientation.y = q.y();
      odom_msg.pose.pose.orientation.z = q.z();
      odom_msg.pose.pose.orientation.w = q.w();
      odom_msg.pose.covariance[0]      = is_valid ? 0.0 : 9999.0;

      keyframe_odom_pub_->publish(odom_msg);
    }
  };

} // namespace simple_slam

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(simple_slam::ScanMatcher)
