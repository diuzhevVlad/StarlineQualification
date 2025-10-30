#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <limits>
#include <cmath>

class Pc2ToScanNode : public rclcpp::Node {
public:
  Pc2ToScanNode() : Node("pc2_to_scan") {
    // Parameters (with sensible defaults)
    angle_min_       = declare_parameter("angle_min", -M_PI);    // rad
    angle_max_       = declare_parameter("angle_max",  M_PI);    // rad
    angle_increment_ = declare_parameter("angle_increment", 0.0058); // ~0.33°
    range_min_       = declare_parameter("range_min", 0.3);     // m
    range_max_       = declare_parameter("range_max", 30.0);     // m
    min_height_      = declare_parameter("min_height", 0.0);    // m
    max_height_      = declare_parameter("max_height",  0.2);    // m
    use_inf_         = declare_parameter("use_inf", true);
    inf_epsilon_     = declare_parameter("inf_epsilon", 1e-3);
    output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");

    input_topic_  = declare_parameter<std::string>("input_topic",  "/livox/lidar");
    output_topic_ = declare_parameter<std::string>("output_topic", "/scan");

    // Precompute scan size
    beam_count_ = static_cast<int>(std::floor((angle_max_ - angle_min_) / angle_increment_)) + 1;
    if (beam_count_ <= 0) {
      RCLCPP_FATAL(get_logger(), "Invalid scan configuration: non-positive beam count.");
      rclcpp::shutdown();
      return;
    }

    // QoS: sensor data
    auto qos = rclcpp::SensorDataQoS().best_effort();

    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(output_topic_, qos);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic_, qos,
      std::bind(&Pc2ToScanNode::cloudCb, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "pc2->scan up. Sub: %s  Pub: %s  beams: %d",
                input_topic_.c_str(), output_topic_.c_str(), beam_count_);
  }

private:
  void cloudCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    sensor_msgs::msg::LaserScan scan;
    scan.header = msg->header;
    if (!output_frame_id_.empty()) {
      scan.header.frame_id = output_frame_id_; // optional override
    }

    scan.angle_min = angle_min_;
    scan.angle_max = angle_max_;
    scan.angle_increment = angle_increment_;
    scan.time_increment = 0.0;                // unknown
    scan.scan_time = 0.0;                     // unknown (bag or live)
    scan.range_min = range_min_;
    scan.range_max = range_max_;

    scan.ranges.assign(beam_count_, use_inf_ ? std::numeric_limits<float>::infinity() : scan.range_max + inf_epsilon_);

    // Iterate points (expects x, y, z fields; most LiDAR pc2s have them)
    for (sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x"),
                                                      it_y(*msg, "y"),
                                                      it_z(*msg, "z");
         it_x != it_x.end();
         ++it_x, ++it_y, ++it_z) {

      float x = *it_x;
      float y = *it_y;
      float z = *it_z;

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
      if (z < min_height_ || z > max_height_) continue;

      float range = std::hypot(x, y);
      if (range < range_min_ || range > range_max_) continue;

      float angle = std::atan2(y, x); // radians, [-pi, pi]
      if (angle < angle_min_ || angle > angle_max_) continue;

      int bin = static_cast<int>(std::floor((angle - angle_min_) / angle_increment_));
      if (bin < 0 || bin >= static_cast<int>(scan.ranges.size())) continue;

      // Keep the minimum range per bin (closest obstacle)
      if (use_inf_) {
        if (range < scan.ranges[bin]) scan.ranges[bin] = range;
      } else {
        // If initializing with max+eps, always take min
        if (range < scan.ranges[bin]) scan.ranges[bin] = range;
      }
    }

    pub_->publish(scan);
  }

  // Params
  double angle_min_, angle_max_, angle_increment_;
  double range_min_, range_max_;
  double min_height_, max_height_;
  bool use_inf_;
  double inf_epsilon_;
  std::string output_frame_id_;
  std::string input_topic_, output_topic_;

  int beam_count_{0};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Pc2ToScanNode>());
  rclcpp::shutdown();
  return 0;
}
