// 확인용 수신기: ROS 2 Humble에서 **메시지마다** 발행자 GID가 유효하게 오는지, 그래프의 endpoint GID와 같은지 기록한다.
// 판정은 하지 않고 JSON 한 줄씩만 표준 출력에 남긴다(check_gid_probe.py가 판정). 발행·서비스·파라미터 서비스·rosout 없음.
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
// GID 24바이트를 16진 문자열로. Fast DDS에서 앞 12바이트는 참가자 prefix, 다음 4바이트는 writer 엔티티 ID로 알려져 있으나
// **이 도구는 그 해석을 가정하지 않고** 전체를 그대로 남긴다.
std::string hex(const uint8_t * p, size_t n)
{
  static const char * d = "0123456789abcdef";
  std::string s;
  s.reserve(n * 2);
  for (size_t i = 0; i < n; ++i) {s += d[p[i] >> 4]; s += d[p[i] & 15];}
  return s;
}

// 시험 발행자가 보내는 본문은 영숫자·구분자뿐이다. 그 밖의 문자는 JSON을 깨지 않게 '?'로 바꾼다.
std::string safe(const std::string & in)
{
  std::string out;
  for (char c : in.substr(0, 120)) {
    out += (std::isalnum(static_cast<unsigned char>(c)) || c == ':' || c == '-' || c == '_') ? c : '?';
  }
  return out;
}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // 4C 수신부와 같은 노드 설정: 불필요한 발행·서비스를 만들지 않는다(SROS2 권한을 구독 하나로 좁히기 위함).
  auto options = rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
  auto node = std::make_shared<rclcpp::Node>("gid_probe_sub", options);
  const std::string topic = "/gid_probe/health";

  auto callback = [](std_msgs::msg::String::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
      const rmw_message_info_t & m = info.get_rmw_message_info();
      std::printf(
        "{\"kind\":\"msg\",\"gid\":\"%s\",\"impl\":\"%s\",\"source_ts\":%lld,\"received_ts\":%lld,\"body\":\"%s\"}\n",
        hex(m.publisher_gid.data, RMW_GID_STORAGE_SIZE).c_str(),
        m.publisher_gid.implementation_identifier ? m.publisher_gid.implementation_identifier : "null",
        static_cast<long long>(m.source_timestamp), static_cast<long long>(m.received_timestamp), safe(msg->data).c_str());
      std::fflush(stdout);
    };
  auto sub = node->create_subscription<std_msgs::msg::String>(topic, rclcpp::QoS(5).reliable(), callback);

  // 그래프가 보는 발행자 목록(0.2 s마다). 메시지의 GID와 대조할 기준이다.
  auto timer = node->create_wall_timer(
    std::chrono::milliseconds(200), [node, topic]() {
      std::ostringstream out;
      out << "{\"kind\":\"graph\",\"publishers\":[";
      bool first = true;
      for (const auto & p : node->get_publishers_info_by_topic(topic)) {
        out << (first ? "" : ",") << "{\"node\":\"" << safe(p.node_name()) << "\",\"gid\":\""
            << hex(p.endpoint_gid().data(), p.endpoint_gid().size()) << "\"}";
        first = false;
      }
      out << "]}";
      std::printf("%s\n", out.str().c_str());
      std::fflush(stdout);
    });

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
