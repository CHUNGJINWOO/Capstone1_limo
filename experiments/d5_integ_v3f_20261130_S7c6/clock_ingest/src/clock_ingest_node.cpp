#include "clock_ingest/frame.hpp"
#include "clock_ingest/runtime_identity.hpp"

#include <csignal>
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
    // Node 생성 뒤에는 RMW가 적재돼 있다. 수신 등록이나 생존 프레임 전에 매핑된 ELF를 검사한다.
    const auto identity = clock_ingest::runtime_identity_problem(
      rmw_get_implementation_identifier(), clock_ingest::loaded_clock_libraries());
    if (!identity.empty()) {
      fault("RUNTIME_IDENTITY:" + identity, clock_ns(CLOCK_MONOTONIC), clock_ns(CLOCK_REALTIME));
      return;
    }
    std::cerr << "clock_ingest: runtime identity verified (Fast DDS 2.6.12, RMW 6.2.11)\n";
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
      const auto payload = "{\"dropped\":0,\"graph\":{\"taken_mono_ns\":" + std::to_string(taken) +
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
      fault("QUEUE_OVERFLOW dropped=" + std::to_string(queue_.dropped()),
        clock_ns(CLOCK_MONOTONIC), clock_ns(CLOCK_REALTIME));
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

  void fault(const std::string & code, std::int64_t mono, std::int64_t wall)
  {
    queue_.terminate({Kind::error, instance_, 0, mono, wall, 0, {}, code},
      [this](const auto * data, std::size_t size) {
        return ::send(fd_, data, size, MSG_DONTWAIT | MSG_NOSIGNAL);
      });
    stop();
    std::cerr << "clock_ingest: " << code << '\n';
  }

  void stop()
  {
    failed_ = true;
    // ROS 종료 처리 지연과 무관하게 Central에 EOF를 먼저 전달한다.
    shutdown(fd_, SHUT_WR);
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

namespace
{
volatile std::sig_atomic_t g_stop_signal = 0;   // [V3f] 신호 처리기에서는 표시만 한다(비동기 신호 안전)
void on_stop_signal(int) {g_stop_signal = 1;}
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
    // [V3f 2026-11-30] 정렬된 종료: rclcpp 기본 신호 처리기(신호 즉시 컨텍스트 종료)를 해제하고, 신호는 표시만 한다. 실행 루프를 빠져나온 뒤
    // 컨텍스트가 살아 있을 때 노드를 먼저 해제하고 컨텍스트를 닫는다. 정리 단계 'unaligned tcache chunk'(약 2/10)의 원인은 확정하지 못했다
    // (ASan·UBSan 10회 재현 없음) — 효과는 반복 실행으로만 판단한다.
    rclcpp::uninstall_signal_handlers();
    std::signal(SIGINT, on_stop_signal);
    std::signal(SIGTERM, on_stop_signal);
    auto node = std::make_shared<Ingest>(socket.fd(), options[2] == "--clock-qos=reliable");
    const bool failed_at_start = node->failed();
    if (!failed_at_start) {
      rclcpp::executors::SingleThreadedExecutor executor;
      executor.add_node(node);
      while (rclcpp::ok() && !g_stop_signal && !node->failed()) {
        executor.spin_once(std::chrono::milliseconds(50));
      }
      executor.remove_node(node);
    }
    const bool failed = node->failed();
    node.reset();
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return failed ? 2 : 0;
  } catch (const std::exception &) {
    // ROS 인자나 인증 경로가 예외에 포함될 수 있어 원문은 표준 오류로 옮기지 않는다.
    std::cerr << "clock_ingest: initialization or transport failure\n";
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 2;
  }
}
