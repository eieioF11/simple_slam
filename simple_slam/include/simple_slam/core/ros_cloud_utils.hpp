#pragma once

#include <cmath>
#include <cstring>
#include <string>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/transform.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "simple_slam/core/types_2d.hpp"

namespace simple_slam {

  inline Pose2D poseMsgToPose2D(const geometry_msgs::msg::Pose& p) {
    return Pose2D(p.position.x, p.position.y, Pose2D::quatToYaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w));
  }

  inline void pose2DToPoseMsg(const Pose2D& pose, geometry_msgs::msg::Pose& out) {
    out.position.x = pose.x;
    out.position.y = pose.y;
    out.position.z = 0.0;
    Pose2D::yawToQuat(pose.theta, out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w);
  }

  inline void pose2DToTransformMsg(const Pose2D& pose, geometry_msgs::msg::Transform& out) {
    out.translation.x = pose.x;
    out.translation.y = pose.y;
    out.translation.z = 0.0;
    Pose2D::yawToQuat(pose.theta, out.rotation.x, out.rotation.y, out.rotation.z, out.rotation.w);
  }

  // Pack PointCloud2D into sensor_msgs::msg::PointCloud2 (x, y, z=0) without PCL
  inline sensor_msgs::msg::PointCloud2 pointCloud2DToRosMsg(const PointCloud2D& cloud, const std::string& frame_id,
                                                            const rclcpp::Time& stamp) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = frame_id;
    msg.header.stamp    = stamp;
    msg.height          = 1;
    msg.width           = static_cast<uint32_t>(cloud.size());
    msg.is_bigendian    = false;
    msg.is_dense        = true;

    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(cloud.size());

    sensor_msgs::PointCloud2Iterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iz(msg, "z");
    for (const auto& pt : cloud) {
      *ix = pt.x();
      *iy = pt.y();
      *iz = 0.0f;
      ++ix;
      ++iy;
      ++iz;
    }
    return msg;
  }

  // Extract 2D (x, y) points from sensor_msgs::msg::PointCloud2 without PCL
  inline PointCloud2D rosMsgToPointCloud2D(const sensor_msgs::msg::PointCloud2& msg) {
    PointCloud2D out;
    const size_t total = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
    if (total == 0) return out;
    out.reserve(total);

    sensor_msgs::PointCloud2ConstIterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iy(msg, "y");
    for (; ix != ix.end(); ++ix, ++iy) {
      const float x = *ix;
      const float y = *iy;
      if (std::isfinite(x) && std::isfinite(y)) {
        out.emplace_back(x, y);
      }
    }
    return out;
  }

} // namespace simple_slam
