#include "clock_ingest/frame.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "rmw/rmw.h"
#include "std_msgs/msg/string.hpp"

namespace
{
using namespace std::chrono_literals;
using clock_ingest::Frame;
using clock_ingest::Gid;
using clock_ingest::Kind;
constexpr auto health_topic = "/edge/clock_health";
constexpr auto probe_topic = "/edge/clock_probe_resp";

std::int64_t clock_ns(clockid_t clock)
{
  timespec ts{};
  if (clock_gettime(clock, &ts) != 0) {
    throw std::runtime_error("clock_gettime failed");
  }
  return std::int64_t{ts.tv_sec} * 1000000000 + ts.tv_nsec;
}

std::uint64_t new_instance()
{
  std::uint64_t value = 0;
  ssize_t count;
  do {
    count = getrandom(&value, sizeof(value), 0);
  } while (count < 0 && errno == EINTR);
  if (count != static_cast<ssize_t>(sizeof(value))) {
    throw std::runtime_error("instance entropy unavailable");
  }
  return value;
}

class InheritedSocket
{
public:
  explicit InheritedSocket(int fd) : fd_(fd)
  {
    // 연결된 이름 없는 Unix 스트림만 받는다. 보유자 수와 상속 범위는 실행기의 책임이다.
    int type = 0;
    socklen_t size = sizeof(type);
    if (getsockopt(fd_, SOL_SOCKET, SO_TYPE, &type, &size) != 0 || type != SOCK_STREAM ||
      !unnamed_end(false) || !unnamed_end(true) ||
      fcntl(fd_, F_SETFD, FD_CLOEXEC) == -1 || shutdown(fd_, SHUT_RD) != 0)
    {
      throw std::runtime_error("invalid inherited socket");
    }
  }

  ~InheritedSocket() { close(fd_); }
  InheritedSocket(const InheritedSocket &) = delete;
  InheritedSocket & operator=(const InheritedSocket &) = delete;
  int fd() const {return fd_;}

private:
  bool unnamed_end(bool peer) const
  {
    sockaddr_un addr{};
    socklen_t size = sizeof(addr);
    const int rc = peer ? getpeername(fd_, reinterpret_cast<sockaddr *>(&addr), &size) :
      getsockname(fd_, reinterpret_cast<sockaddr *>(&addr), &size);
    return rc == 0 && addr.sun_family == AF_UNIX && size == offsetof(sockaddr_un, sun_path);
  }

  int fd_;
};

std::string hex(const Gid & gid)
{
  constexpr char digits[] = "0123456789abcdef";
  std::string text;
  text.reserve(gid.size() * 2);
  for (auto byte : gid) {
    text += digits[byte >> 4];
    text += digits[byte & 15];
  }
  return text;
}

std::string json_list(const std::vector<std::string> & items)
{
  std::string result = "[";
  for (const auto & item : items) {
    if (result.size() > 1) {
      result += ',';
    }
    result += '"' + item + '"';
  }
  return result + ']';
}

class Ingest : public rclcpp::Node
{
public:
  Ingest(int fd, bool reliable)
  : Node("clock_ingest", rclcpp::NodeOptions().enable_rosout(false)
      .start_parameter_services(false).start_parameter_event_publisher(false)),
    fd_(fd), instance_(new_instance())
  {
    const auto qos = reliable ? rclcpp::QoS(5).reliable() : rclcpp::QoS(1).best_effort();
    health_ = subscribe(health_topic, Kind::health, qos);
    probe_ = subscribe(probe_topic, Kind::probe, qos);
    // 한 실행기에서 자료와 그래프를 직렬화한다. 주기 사이의 그래프 변경도 관측 즉시 보낸다.
    timer_ = create_wall_timer(10ms, [this]() {tick();});
  }

  bool failed() const {return failed_;}

private:
  using Message = std_msgs::msg::String;
  using Subscription = rclcpp::Subscription<Message>;

  Subscription::SharedPtr subscribe(const char * topic, Kind kind, const rclcpp::QoS & qos)
  {
    return create_subscription<Message>(topic, qos,
      [this, kind](Message::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        const auto mono = clock_ns(CLOCK_MONOTONIC);
        const auto wall = clock_ns(CLOCK_REALTIME);
        if (failed_) {
          return;
        }
        const auto & m = info.get_rmw_message_info();
        const auto & gid = m.publisher_gid;
        if (!clock_ingest::valid_gid(gid.implementation_identifier, gid.data, sizeof(gid.data)) ||
          msg->data.size() > clock_ingest::max_payload)
        {
          fault("INVALID_MESSAGE", mono, wall);
          return;
        }
        Frame frame{kind, instance_, 0, mono, wall, m.source_timestamp, {}, msg->data};
        std::copy_n(gid.data, frame.gid.size(), frame.gid.begin());
        send(std::move(frame));
      });
  }

  bool graph(const char * topic, std::vector<std::string> & result)
  {
    const auto endpoints = get_publishers_info_by_topic(topic);
    if (endpoints.size() > 8) {
      return false;
    }
    for (const auto & endpoint : endpoints) {
      const auto & gid = endpoint.endpoint_gid();
      if (!clock_ingest::valid_gid(rmw_get_implementation_identifier(), gid.data(), gid.size())) {
        return false;
      }
      result.push_back(hex(gid));
    }
    std::sort(result.begin(), result.end());
    return true;
  }

  void tick()
  {
    if (failed_) {
      return;
    }
    // 조회 완료 시각은 그래프 나이 기준이며, 프레임 시각은 큐에 넣기 직전에 따로 찍는다.
    std::vector<std::string> health, probe;
    const auto * implementation = rmw_get_implementation_identifier();
    if (!implementation || std::strcmp(implementation, "rmw_fastrtps_cpp") != 0 ||
      !graph(health_topic, health) || !graph(probe_topic, probe))
    {
      fault("INVALID_GRAPH", clock_ns(CLOCK_MONOTONIC), clock_ns(CLOCK_REALTIME));
      return;
    }
    const auto taken = clock_ns(CLOCK_MONOTONIC);
    if (last_heartbeat_ == 0 || taken - last_heartbeat_ >= 100000000 ||
      health != health_graph_ || probe != probe_graph_)
    {
      // 포화 상태에서 생존 프레임을 넣을 수 있다면 그 순간 버릴 자료 1건도 반영한다.
      const auto dropped = queue_.dropped() + (queue_.size() == clock_ingest::queue_capacity);
      const auto payload = "{\"dropped\":" + std::to_string(dropped) +
        ",\"graph\":{\"taken_mono_ns\":" + std::to_string(taken) +
        ",\"health\":" + json_list(health) + ",\"probe\":" + json_list(probe) + "}}";
      last_heartbeat_ = clock_ns(CLOCK_MONOTONIC);
      send({Kind::heartbeat, instance_, 0, last_heartbeat_, clock_ns(CLOCK_REALTIME), 0, {}, payload});
      health_graph_ = std::move(health);
      probe_graph_ = std::move(probe);
    } else {
      flush();  // 수신이 잠시 없어도 부분 전송된 프레임을 재개한다.
    }
  }

  void send(Frame frame)
  {
    if (!queue_.push(std::move(frame))) {
      stop();
    } else {
      flush();
    }
  }

  void flush()
  {
    if (!queue_.flush([this](const auto * data, std::size_t size) {
        return ::send(fd_, data, size, MSG_DONTWAIT | MSG_NOSIGNAL);
      }))
    {
      stop();
    }
  }

  void fault(const char * code, std::int64_t mono, std::int64_t wall)
  {
    // 즉시 전달 가능한 경우 오류 프레임을 남긴다. 채널이 막혀도 EOF로 닫히도록 종료한다.
    send({Kind::error, instance_, 0, mono, wall, 0, {}, code});
    stop();
  }

  void stop()
  {
    failed_ = true;
    rclcpp::shutdown();
  }

  int fd_;
  std::uint64_t instance_;
  bool failed_ = false;
  clock_ingest::SendQueue queue_;
  std::int64_t last_heartbeat_ = 0;
  std::vector<std::string> health_graph_, probe_graph_;
  Subscription::SharedPtr health_, probe_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  try {
    // 실행기가 FD 외에는 권한을 부여하지 않는다. 나머지 인자는 ROS 옵션으로 넘긴다.
    const auto options = rclcpp::init_and_remove_ros_arguments(argc, argv);
    if (options.size() != 3 || options[1].rfind("--fd=", 0) != 0 ||
      (options[2] != "--clock-qos=reliable" && options[2] != "--clock-qos=best_effort"))
    {
      throw std::runtime_error("use --fd=N --clock-qos=reliable|best_effort");
    }
    std::size_t end = 0;
    const auto text = options[1].substr(5);
    const auto fd = std::stoi(text, &end);
    if (fd < 3 || end != text.size()) {
      throw std::runtime_error("invalid descriptor number");
    }
    InheritedSocket socket(fd);
    auto node = std::make_shared<Ingest>(socket.fd(), options[2] == "--clock-qos=reliable");
    rclcpp::spin(node);
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return node->failed() ? 2 : 0;
  } catch (const std::exception &) {
    // ROS 인자나 인증 경로가 예외에 포함될 수 있어 원문은 표준 오류로 옮기지 않는다.
    std::cerr << "clock_ingest: initialization or transport failure\n";
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 2;
  }
}
