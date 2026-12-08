// Nav2 NavigateToPose status의 실제 수신 writer GID를 함께 내보내는 수신부. **빌드·실행 확인 전의 후보다.**
//
// 왜 C++인가: Humble의 rclpy는 수신 메시지의 publisher GID를 콜백에 주지 않는다. rclcpp::MessageInfo의
// rmw_message_info_t.publisher_gid는 그 메시지를 보낸 writer를 가리킨다(rmw_fastrtps_cpp).
// 출력(표준 출력, 부모만 읽는 파이프): 한 줄에 JSON 하나. 100 ms마다 {"v":1,"kind":"alive"}, 상태 메시지마다
// {"v":1,"kind":"status","writer":"<48 hex>","active":[["<32 hex>",status],...]} (끝나지 않은 목표 1·2·3만).
// GID가 유효하지 않거나, 구현이 rmw_fastrtps_cpp가 아니거나, 출력에 실패하면 종료한다(부모는 증거 없음으로 본다).
// GID는 DDS의 writer 식별자이며 서명이 아니다. 발행 권한의 제한은 SROS2 접근 제어의 몫이다.
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>

#include "action_msgs/msg/goal_status_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rmw/rmw.h"

namespace
{
constexpr std::size_t kMaxActive = 64;

std::string hex(const std::uint8_t * data, std::size_t size)
{
  static const char * digits = "0123456789abcdef";
  std::string out;
  out.reserve(size * 2);
  for (std::size_t i = 0; i < size; ++i) {
    out.push_back(digits[data[i] >> 4]);
    out.push_back(digits[data[i] & 0x0f]);
  }
  return out;
}

// 24 B 배치(앞 16 B GUID, 뒤 8 B 0)는 확인된 Fast DDS 구현에 한정한다(clock_ingest와 같은 조건).
bool valid_gid(const char * implementation, const std::uint8_t * data, std::size_t size)
{
  return implementation && std::strcmp(implementation, "rmw_fastrtps_cpp") == 0 && data && size == 24 &&
         std::any_of(data, data + 16, [](std::uint8_t b) {return b != 0;}) &&
         std::all_of(data + 16, data + 24, [](std::uint8_t b) {return b == 0;});
}

class NavStatusIngest : public rclcpp::Node
{
public:
  NavStatusIngest()
  : Node("d5_nav_status_ingest",
      rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false))
  {
    // depth 10: 서버 교체 직전·직후의 두 writer 보관 표본이 서로를 덮어쓰지 않게 한다.
    const auto qos = rclcpp::QoS(10).reliable().transient_local();
    subscription_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      "/d5/nav2/navigate_to_pose/_action/status", qos,
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {on_status(*msg, info);});
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {write("{\"v\":1,\"kind\":\"alive\"}");});
  }

  bool failed() const {return failed_;}

private:
  void on_status(const action_msgs::msg::GoalStatusArray & msg, const rclcpp::MessageInfo & info)
  {
    const auto & gid = info.get_rmw_message_info().publisher_gid;
    if (!valid_gid(gid.implementation_identifier, gid.data, sizeof(gid.data))) {
      fail("INVALID_WRITER_GID");
      return;
    }
    std::string line = "{\"v\":1,\"kind\":\"status\",\"writer\":\"" + hex(gid.data, sizeof(gid.data)) + "\",\"active\":[";
    std::size_t count = 0;
    for (const auto & status : msg.status_list) {
      if (status.status < 1 || status.status > 3) {
        continue;
      }
      if (++count > kMaxActive) {
        fail("TOO_MANY_ACTIVE_GOALS");      // 잘라서 보내면 남은 목표가 없는 것처럼 보인다
        return;
      }
      const auto & uuid = status.goal_info.goal_id.uuid;
      line += std::string(count > 1 ? "," : "") + "[\"" + hex(uuid.data(), uuid.size()) + "\"," +
        std::to_string(static_cast<int>(status.status)) + "]";
    }
    write(line + "]}");
  }

  void write(const std::string & line)
  {
    if (failed_) {
      return;
    }
    std::cout << line << std::endl;
    if (!std::cout) {
      fail("OUTPUT_CLOSED");
    }
  }

  void fail(const char * why)
  {
    failed_ = true;
    std::cerr << "nav_status_ingest: " << why << std::endl;
    rclcpp::shutdown();
  }

  bool failed_ = false;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const char * implementation = rmw_get_implementation_identifier();
  if (!implementation || std::strcmp(implementation, "rmw_fastrtps_cpp") != 0) {
    std::cerr << "nav_status_ingest: UNSUPPORTED_RMW" << std::endl;
    rclcpp::shutdown();
    return 78;
  }
  auto node = std::make_shared<NavStatusIngest>();
  rclcpp::spin(node);
  const bool failed = node->failed();
  rclcpp::shutdown();
  return failed ? 70 : 0;
}
