// Bewegungsschätzung für das Scan-Matching: Weg von den Rädern, Drehung vom Gyro. Beim Skid-Steering rutschen die Räder
// beim Drehen, und wenn der Roboter festhängt, drehen sie, ohne dass er sich bewegt.
// /odom (nav_msgs/Odometry, nur die Geschwindigkeit) + /imu  ->  TF odom_frame -> base_link
#include <cmath>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>

class GyroOdom : public rclcpp::Node
{
public:
  GyroOdom()
  : Node("gyro_odom"), tf_(this)
  {
    frame_ = declare_parameter("odom_frame", "wheel_odom");
    wheels_ = create_subscription<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry & m) {speed_ = m.twist.twist.linear.x; turning_ = m.twist.twist.angular.z;});
    imu_ = create_subscription<sensor_msgs::msg::Imu>("imu", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu & m) {on_imu(m);});
  }

private:
  void on_imu(const sensor_msgs::msg::Imu & msg)
  {
    const double t = rclcpp::Time(msg.header.stamp).seconds(), dt = t - last_;
    last_ = t;
    if (dt <= 0 || dt > .5) {
      return;
    }
    double rate = msg.angular_velocity.z;
    if (std::abs(speed_) < .005 && std::abs(turning_) < .01) {      // steht: was der Gyro jetzt zeigt, ist sein Nullpunktfehler
      bias_ += std::min(dt / 2.0, 1.0) * (rate - bias_);
    }
    rate -= bias_;
    yaw_ += rate * dt;
    x_ += speed_ * std::cos(yaw_) * dt;
    y_ += speed_ * std::sin(yaw_) * dt;
    if (++n_ % 4) {      // 50 Hz reichen
      return;
    }
    geometry_msgs::msg::TransformStamped out;
    out.header.stamp = msg.header.stamp;
    out.header.frame_id = frame_;
    out.child_frame_id = "base_link";
    out.transform.translation.x = x_;
    out.transform.translation.y = y_;
    out.transform.rotation.z = std::sin(yaw_ / 2);
    out.transform.rotation.w = std::cos(yaw_ / 2);
    tf_.sendTransform(out);
  }

  std::string frame_;
  double speed_ = 0, turning_ = 0, bias_ = 0, yaw_ = 0, x_ = 0, y_ = 0, last_ = 0;
  int n_ = 0;
  tf2_ros::TransformBroadcaster tf_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr wheels_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GyroOdom>());
  rclcpp::shutdown();
}
