#include <chrono>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

class CloudObserver : public rclcpp::Node {
 public:
  CloudObserver() : Node("astra_cloud_observer") {
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/camera/depth/points", rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
          const auto steady_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::steady_clock::now().time_since_epoch()).count();
          const auto stamp_ns = static_cast<int64_t>(msg->header.stamp.sec) * 1000000000LL +
                                msg->header.stamp.nanosec;
          std::cout << now().nanoseconds() << ',' << steady_ns << ',' << stamp_ns << ','
                    << msg->width << ',' << msg->height << ',' << msg->point_step << ','
                    << msg->row_step << ',' << msg->data.size();
          for (const auto &field : msg->fields) std::cout << ',' << field.name;
          std::cout << std::endl;
        });
  }
 private:
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  std::cout << "recv_ros_ns,recv_steady_ns,stamp_ns,width,height,point_step,row_step,data_bytes,fields" << std::endl;
  rclcpp::spin(std::make_shared<CloudObserver>());
  rclcpp::shutdown();
  return 0;
}
