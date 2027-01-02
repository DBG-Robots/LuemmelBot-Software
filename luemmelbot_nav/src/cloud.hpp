#pragma once
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

inline Eigen::Matrix3d rotation(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())).toRotationMatrix();
}

inline std::vector<Eigen::Vector3d> points(const sensor_msgs::msg::PointCloud2 & msg)
{
  std::vector<Eigen::Vector3d> out;
  out.reserve(static_cast<size_t>(msg.width) * msg.height);
  sensor_msgs::PointCloud2ConstIterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z)) {
      out.emplace_back(*x, *y, *z);
    }
  }
  return out;
}

inline sensor_msgs::msg::PointCloud2 cloud(const std_msgs::msg::Header & header, const std::vector<Eigen::Vector3f> & pts)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header = header;
  sensor_msgs::PointCloud2Modifier(msg).setPointCloud2FieldsByString(1, "xyz");
  sensor_msgs::PointCloud2Modifier(msg).resize(pts.size());
  sensor_msgs::PointCloud2Iterator<float> x(msg, "x"), y(msg, "y"), z(msg, "z");
  for (const auto & p : pts) {
    *x = p.x(); *y = p.y(); *z = p.z();
    ++x; ++y; ++z;
  }
  return msg;
}
