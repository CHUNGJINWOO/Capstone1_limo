// 큰 Image 메시지 수신 진단용 C++ 구독자: 지정 QoS로 N초 동안 받은 개수와 크기를 출력한다(Python 구독자와 비교용).
//   image_probe <topic> <reliable 0|1> <seconds>
#include <chrono>
#include <cstdio>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto n = rclcpp::Node::make_shared("image_probe_cpp");
  const std::string topic = argc > 1 ? argv[1] : "/probe/image";
  const bool rel = argc > 2 && std::string(argv[2]) == "1";
  const double secs = argc > 3 ? std::stod(argv[3]) : 5.0;
  rclcpp::QoS q(10);
  if (rel) {q.reliable();} else {q.best_effort();}
  size_t count = 0, bytes = 0;
  auto sub = n->create_subscription<sensor_msgs::msg::Image>(topic, q, [&](sensor_msgs::msg::Image::ConstSharedPtr m) {++count; bytes = m->data.size();});
  auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(secs);
  while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {rclcpp::spin_some(n); std::this_thread::sleep_for(std::chrono::milliseconds(5));}
  std::printf("CPP_RECEIVED %zu %zu\n", count, bytes);
  rclcpp::shutdown();
  return 0;
}
