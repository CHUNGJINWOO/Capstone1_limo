// 확인용 수신기(G-4): G-0~G-3의 gid_probe_sub.cpp에 **두 번째 토픽(프로브 응답)** 구독과 토픽 이름 기록만 더했다.
// 메시지마다 발행자 GID(24 B)·구현 식별자·시각·토픽을, 50 ms마다 토픽별 그래프의 endpoint GID(조회 시각 포함)를 JSON 한 줄로 남긴다.
// 판정은 하지 않는다(check_gid_g4.py가 판정). 발행·서비스·파라미터 서비스·rosout 없음.
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
// GID 24바이트를 16진 문자열로. Fast DDS rmw는 앞 12 B에 참가자 prefix, 다음 4 B에 엔티티 ID를 넣고 나머지를 비운다
// (설치 머리글 guid_utils.hpp 기준). **이 도구는 해석하지 않고** 전체를 그대로 남긴다.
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
  // 4C 수신부와 같은 노드 설정: 불필요한 발행·서비스를 만들지 않는다(SROS2 권한을 구독으로만 좁히기 위함).
  auto options = rclcpp::NodeOptions().enable_rosout(false).start_parameter_services(false).start_parameter_event_publisher(false);
  auto node = std::make_shared<rclcpp::Node>("gid_probe_sub", options);
  // 4C의 두 증거 경로(상태·프로브 응답)에 해당하는 시험 토픽.
  const std::vector<std::string> topics = {"/gid_probe/health", "/gid_probe/probe_resp"};

  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  for (const auto & topic : topics) {
    auto callback = [topic](std_msgs::msg::String::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        const rmw_message_info_t & m = info.get_rmw_message_info();
        std::printf(
          "{\"kind\":\"msg\",\"topic\":\"%s\",\"gid\":\"%s\",\"impl\":\"%s\",\"source_ts\":%lld,\"received_ts\":%lld,\"body\":\"%s\"}\n",
          topic.c_str(), hex(m.publisher_gid.data, RMW_GID_STORAGE_SIZE).c_str(),
          m.publisher_gid.implementation_identifier ? m.publisher_gid.implementation_identifier : "null",
          static_cast<long long>(m.source_timestamp), static_cast<long long>(m.received_timestamp), safe(msg->data).c_str());
        std::fflush(stdout);
      };
    subs.push_back(node->create_subscription<std_msgs::msg::String>(topic, rclcpp::QoS(5).reliable(), callback));
  }

  // 그래프가 보는 토픽별 발행자 목록(50 ms마다). 메시지의 GID와 대조할 기준이며, 4C의 '그래프 확인 유예'를 정하기 위해
  // 조회 시각(벽시계 ns — 메시지의 received_ts와 같은 PC 시계)을 함께 남긴다.
  auto timer = node->create_wall_timer(
    std::chrono::milliseconds(50), [node, topics]() {
      for (const auto & topic : topics) {
        const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
        std::ostringstream out;
        out << "{\"kind\":\"graph\",\"t_ns\":" << static_cast<long long>(now_ns) << ",\"topic\":\"" << topic << "\",\"publishers\":[";
        bool first = true;
        for (const auto & p : node->get_publishers_info_by_topic(topic)) {
          out << (first ? "" : ",") << "{\"node\":\"" << safe(p.node_name()) << "\",\"gid\":\""
              << hex(p.endpoint_gid().data(), p.endpoint_gid().size()) << "\"}";
          first = false;
        }
        out << "]}";
        std::printf("%s\n", out.str().c_str());
      }
      std::fflush(stdout);
    });

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
