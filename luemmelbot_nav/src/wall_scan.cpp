// Wall-only, tilt-compensated 2D scan from the 3D LiDAR cloud, for scan-matching odometry in the lanes.
//
// Only the lowest, near-horizontal rings of the Mid-360S ever hit anything in a lane, and most of what they hit is
// floor. Floor gives ICP no in-plane constraint, so it can't say how far the robot moved. This keeps the points in a
// height band around the sensor plane (the lane walls) and bins them by azimuth into a LaserScan, nearest return wins.
//  - The cloud is first turned into the axes of the chassis (`mount`, the LiDAR's pose in base_link), because the LiDAR
//    is tilted or upside down. The band follows the chassis, so it stays right on the 15 deg lane.
//  - Course only: with lateral_gate > 0 only points within that distance of the robot's axis are kept, and returns beyond
//    range_max are dropped, so scenery outside the lane (seen over the 20 cm walls) cannot pull the scan matcher.
//  - Tilt compensation: the IMU orientation is compared with its own slow average (tilt_tau). The deviation, which is the
//    robot rocking or tipping, is rotated out of the points, so a tip does not turn the lane walls into a yaw shift.
//    A steady slope is the baseline and is left alone: the lane is chassis-aligned, and levelling it would turn the
//    rising ramp floor into a phantom wall.
//  - Guard: past tilt_guard_deg of deviation the scan is withheld, because it no longer describes the lane.
// /lidar/points (PointCloud2) + /imu  ->  /wall_scan (LaserScan in base_link), /bahn_cloud (the cloud for the map)
//
// The cloud for the map is cut to what can belong to a course: nothing above the walls (ceiling, people filming from
// above) and nothing far away. With a course area (`area` in course coordinates, `start` where the robot set off, both
// from the course file) everything outside that rectangle is dropped from the scan and the cloud, such as spectators.
#include <algorithm>
#include <limits>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "cloud.hpp"

using sensor_msgs::msg::Imu;
using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;

class WallScan : public rclcpp::Node
{
public:
  WallScan()
  : Node("wall_scan"), tf_(get_clock())
  {
    const auto mount = declare_parameter("mount", std::vector<double>(6, 0.0));   // x y z roll pitch yaw of the LiDAR
    offset_ = {mount[0], mount[1], mount[2]};
    turn_ = rotation(mount[3], mount[4], mount[5]);
    z_min_ = declare_parameter("z_min", -0.12);          // m from the LiDAR, upwards: above the floor returns
    z_max_ = declare_parameter("z_max", 0.05);
    range_min_ = declare_parameter("range_min", 0.2);
    range_max_ = declare_parameter("range_max", 12.0);
    lateral_gate_ = declare_parameter("lateral_gate", 0.0);     // m, 0 = off
    bins_ = declare_parameter("bins", 720);
    compensate_ = declare_parameter("tilt_compensation", true);
    tau_ = declare_parameter("tilt_tau", 3.0);                  // s, the slow baseline
    guard_ = declare_parameter("tilt_guard_deg", 10.0) * M_PI / 180;
    top_ = declare_parameter("map_z_max", 0.55);       // m above base_link, the walls end at 0.6 above the floor
    far_ = declare_parameter("map_range", 4.0);
    area_ = declare_parameter("area", std::vector<double>(4, 0.0));       // x0 y0 x1 y1, all 0 = off
    start_ = declare_parameter("start", std::vector<double>(3, 0.0));     // x y yaw of the robot when SLAM started
    masked_ = std::any_of(area_.begin(), area_.end(), [](double v) {return v != 0.0;});
    if (masked_) {
      listener_ = std::make_shared<tf2_ros::TransformListener>(tf_);
    }
    scan_pub_ = create_publisher<LaserScan>("wall_scan", 10);
    cloud_pub_ = create_publisher<PointCloud2>("bahn_cloud", rclcpp::SensorDataQoS());
    imu_sub_ = create_subscription<Imu>("imu", rclcpp::SensorDataQoS(), [this](const Imu & m) {on_imu(m);});
    cloud_sub_ = create_subscription<PointCloud2>(
      "lidar/points", rclcpp::SensorDataQoS(), [this](const PointCloud2 & m) {on_cloud(m);});
  }

private:
  void on_imu(const Imu & msg)
  {
    const auto & q = msg.orientation;        // roll and pitch of the body, yaw removed; pitch is positive nose down
    const Eigen::Vector2d rp(
      std::atan2(2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y)),
      -std::asin(std::clamp(2 * (q.x * q.z - q.w * q.y), -1.0, 1.0)));
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    if (!imu_) {
      base_ = rp;
    } else {
      base_ += (1.0 - std::exp(-std::max(t - t_imu_, 0.0) / std::max(tau_, 1e-3))) * (rp - base_);
    }
    rp_ = rp;
    t_imu_ = t;
    imu_ = true;
  }

  // course coordinates of the ground frame of base_link: rotation and shift
  void locate(Eigen::Matrix2d & turn, Eigen::Vector2d & shift)
  {
    double x = 0, y = 0, yaw = 0;       // SLAM not up yet: the robot still stands at the start
    try {
      const auto m = tf_.lookupTransform("map", "base_link", tf2::TimePointZero).transform;
      x = m.translation.x;
      y = m.translation.y;
      const auto & q = m.rotation;
      yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
    } catch (const tf2::TransformException &) {
    }
    turn = Eigen::Rotation2Dd(yaw + start_[2]).toRotationMatrix();
    shift = Eigen::Rotation2Dd(start_[2]) * Eigen::Vector2d(x, y) + Eigen::Vector2d(start_[0], start_[1]);
  }

  void on_cloud(const PointCloud2 & msg)
  {
    auto pts = points(msg);
    for (auto & p : pts) {
      p = turn_ * p;
    }
    Eigen::Matrix2d turn;
    Eigen::Vector2d shift;
    if (masked_) {
      locate(turn, shift);
    }
    const auto inside = [&](const Eigen::Vector3d & p) {
        if (!masked_) {
          return true;
        }
        const Eigen::Vector2d c = turn * (p + offset_).head<2>() + shift;
        return c.x() >= area_[0] && c.y() >= area_[1] && c.x() <= area_[2] && c.y() <= area_[3];
      };

    // for the map turned fully level: SLAM works in the plane and doesn't know the tilt, without this the far floor would
    // be a few centimetres too high on a K-rail or a ramp, and with that an obstacle
    const Eigen::Matrix3d level = imu_ ? rotation(rp_.x(), rp_.y(), 0) : Eigen::Matrix3d::Identity();
    const Eigen::Matrix3d back = turn_.transpose();
    std::vector<Eigen::Vector3f> map;
    map.reserve(pts.size());
    for (const auto & p : pts) {
      const Eigen::Vector3d flat = level * (p + offset_) - offset_;
      if (flat.z() + offset_.z() <= top_ && (flat + offset_).head<2>().norm() <= far_ && inside(flat)) {
        map.push_back((back * flat).cast<float>());
      }
    }
    cloud_pub_->publish(cloud(msg.header, map));

    Eigen::Matrix3d upright = Eigen::Matrix3d::Identity();
    if (compensate_ && imu_) {
      const Eigen::Vector2d d = rp_ - base_;
      if (d.cwiseAbs().maxCoeff() > guard_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "tipped %.1f/%.1f deg off its slope: scan withheld",
          d.x() * 180 / M_PI, d.y() * 180 / M_PI);
        return;
      }
      upright = rotation(d.x(), d.y(), 0);
    }
    LaserScan scan;
    scan.header.stamp = msg.header.stamp;
    scan.header.frame_id = "base_link";
    scan.angle_increment = 2 * M_PI / bins_;
    scan.angle_min = -M_PI;
    scan.angle_max = M_PI - scan.angle_increment;
    scan.range_min = range_min_;
    scan.range_max = range_max_;
    scan.scan_time = 0.1;
    scan.ranges.assign(bins_, std::numeric_limits<float>::infinity());
    for (const auto & raw : pts) {
      const Eigen::Vector3d p = upright * raw;
      if (p.z() < z_min_ || p.z() > z_max_ || !inside(p)) {
        continue;
      }
      const Eigen::Vector2d q = (p + offset_).head<2>();
      const double r = q.norm();
      if (r < range_min_ || r > range_max_ || (lateral_gate_ > 0 && std::abs(q.y()) > lateral_gate_)) {
        continue;
      }
      const int i = std::min(static_cast<int>((std::atan2(q.y(), q.x()) + M_PI) / (2 * M_PI) * bins_), bins_ - 1);
      scan.ranges[i] = std::min(scan.ranges[i], static_cast<float>(r));
    }
    scan_pub_->publish(scan);
  }

  Eigen::Vector3d offset_;
  Eigen::Matrix3d turn_;
  double z_min_, z_max_, range_min_, range_max_, lateral_gate_, tau_, guard_, top_, far_, t_imu_ = 0;
  int bins_;
  bool compensate_, masked_, imu_ = false;
  Eigen::Vector2d rp_, base_;
  std::vector<double> area_, start_;
  tf2_ros::Buffer tf_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr cloud_pub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr cloud_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WallScan>());
  rclcpp::shutdown();
}
