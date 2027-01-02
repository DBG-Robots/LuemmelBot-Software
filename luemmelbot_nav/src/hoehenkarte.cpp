// Höhenkarte aus dem LiDAR: je 2-cm-Zelle der Mittelwert aller Treffer, damit sich das Rauschen herausmittelt und
// K-Rails, Rampen und Boden sich unterscheiden.
// /bahn_cloud (schon waagrecht, von wall_scan) + TF map -> base_link  ->  /hoehenkarte (z = Höhe über dem Boden am Start)
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "cloud.hpp"

using sensor_msgs::msg::PointCloud2;

constexpr double CELL = .02;
constexpr int SIZE = 1024;          // 20 m, Start in der Mitte
constexpr int MIN_HITS = 5;

static double median(std::vector<double> & v)
{
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

class HeightMap : public rclcpp::Node
{
public:
  HeightMap()
  : Node("hoehenkarte"), sum_(SIZE * SIZE), hits_(SIZE * SIZE), tf_(get_clock()), listener_(tf_)
  {
    const auto mount = declare_parameter("mount", std::vector<double>(6, 0.0));
    offset_ = {mount[0], mount[1], mount[2]};
    turn_ = rotation(mount[3], mount[4], mount[5]);
    pub_ = create_publisher<PointCloud2>("hoehenkarte", 1);
    sub_ = create_subscription<PointCloud2>(
      "bahn_cloud", rclcpp::SensorDataQoS(), [this](const PointCloud2 & m) {on_cloud(m);});
    timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publish();});
  }

private:
  void on_cloud(const PointCloud2 & msg)
  {
    geometry_msgs::msg::Transform m;
    try {
      m = tf_.lookupTransform("map", "base_link", tf2::TimePointZero).transform;
    } catch (const tf2::TransformException &) {
      return;
    }
    std::vector<Eigen::Vector3d> pts;
    for (const auto & raw : points(msg)) {
      const Eigen::Vector3d p = turn_ * raw + offset_;
      const double r = p.head<2>().norm();
      if (r > .3 && r < 2.0) {      // näher sieht er sich selbst, weiter weg wird die Höhe ungenau
        pts.push_back(p);
      }
    }
    if (pts.size() < 100) {
      return;
    }
    if (std::isnan(floor_)) {
      std::vector<double> low;
      for (const auto & p : pts) {
        if (p.z() < 0) {
          low.push_back(p.z());
        }
      }
      if (low.size() < 100) {
        return;
      }
      floor_ = median(low);
    }
    const auto & q = m.rotation;
    const Eigen::Matrix3d yaw = rotation(0, 0, std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)));
    const Eigen::Vector3d at(m.translation.x, m.translation.y, -floor_);
    std::vector<std::pair<int, double>> hits;
    std::vector<double> off;
    for (const auto & p : pts) {
      const Eigen::Vector3d w = yaw * p + at;
      const int i = static_cast<int>(std::floor(w.x() / CELL)) + SIZE / 2, j = static_cast<int>(std::floor(w.y() / CELL)) + SIZE / 2;
      if (i < 0 || j < 0 || i >= SIZE || j >= SIZE) {
        continue;
      }
      const int cell = i * SIZE + j;
      hits.emplace_back(cell, w.z());
      if (hits_[cell] >= MIN_HITS) {
        off.push_back(w.z() - sum_[cell] / hits_[cell]);
      }
    }
    // wie hoch der Roboter gerade steht, sagt ihm die Lage nicht: an schon bekannten Zellen ablesen
    const double lift = off.size() > 200 ? median(off) : 0.0;
    for (const auto & [cell, z] : hits) {
      sum_[cell] += z - lift;
      ++hits_[cell];
    }
  }

  void publish()
  {
    std::vector<Eigen::Vector3f> out;
    for (int cell = 0; cell < SIZE * SIZE; ++cell) {
      if (hits_[cell] >= MIN_HITS) {
        out.emplace_back((cell / SIZE - SIZE / 2 + .5) * CELL, (cell % SIZE - SIZE / 2 + .5) * CELL, sum_[cell] / hits_[cell]);
      }
    }
    std_msgs::msg::Header header;
    header.frame_id = "map";
    header.stamp = now();
    pub_->publish(cloud(header, out));
  }

  Eigen::Vector3d offset_;
  Eigen::Matrix3d turn_;
  std::vector<double> sum_;
  std::vector<int> hits_;
  double floor_ = std::nan("");          // Boden in Achsen von base_link beim Start
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HeightMap>());
  rclcpp::shutdown();
}
