// 취소 응답의 실제 송신자를 확인하는 시제품. **격리 확인용이며 제품에 연결하지 않았다.**
//
// 표준 API(rclpy·rclcpp·rmw)는 응답한 writer를 주지 않는다. 그래서 rcl client로 전체 취소를 보내고, 응답은 executor에 맡기지 않고
// rmw_fastrtps의 native response DataReader에서 직접 가져와 SampleInfo.sample_identity(그 표본을 보낸 writer)를 읽는다.
// status는 rclcpp::MessageInfo.publisher_gid로 writer를 읽는다. 판정은 proof.cpp.
// 사용: nav_proof_node [--timeout-ms N] [--settle-ms N]   표준 입력 한 줄 "req <표시>" → 표준 출력 JSON 한 줄. EOF면 종료.
// 이 노드의 전체 취소는 정지 방향 요청이다. 판정이 어떻든 요청은 보낸다(증거가 없다고 정지 요청을 막지 않는다).
// 시작 때 적재 라이브러리의 판본·Build ID를 확인한다(clock_ingest와 같은 확인). 내부 구조(SerializedData)는 그 판본에 묶인다.
#include <poll.h>
#include <sys/resource.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "action_msgs/msg/goal_status_array.hpp"
#include "action_msgs/srv/cancel_goal.hpp"
#include "fastcdr/FastBuffer.h"
#include "fastdds/dds/publisher/DataWriter.hpp"
#include "fastdds/dds/subscriber/DataReader.hpp"
#include "fastdds/dds/subscriber/SampleInfo.hpp"
#include "nav_cancel_proof/proof.hpp"
#include "nav_cancel_proof/runtime_identity.hpp"
#include "rcl/client.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/serialization.hpp"
#include "rclcpp/serialized_message.hpp"
#include "rmw/rmw.h"
#include "rmw_fastrtps_cpp/get_client.hpp"
#include "rmw_fastrtps_shared_cpp/TypeSupport.hpp"

namespace
{
using nav_proof::Guid;
const char * const kStatusTopic = "/d5/nav2/navigate_to_pose/_action/status";
const char * const kCancelService = "/d5/nav2/navigate_to_pose/_action/cancel_goal";
const char * const kReplyDdsTopic = "rr/d5/nav2/navigate_to_pose/_action/cancel_goalReply";

Guid to_guid(const eprosima::fastrtps::rtps::GUID_t & g)
{
  Guid out{};
  std::copy_n(g.guidPrefix.value, 12, out.begin());
  std::copy_n(g.entityId.value, 4, out.begin() + 12);
  return out;
}

std::string quoted_list(const std::vector<Guid> & guids)
{
  std::string out = "[";
  for (std::size_t i = 0; i < guids.size(); ++i) {
    out += std::string(i ? "," : "") + "\"" + nav_proof::hex(guids[i]) + "\"";
  }
  return out + "]";
}

class Prober : public rclcpp::Node
{
public:
  Prober()
  : Node("d5_nav_cancel_proof",
      rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false).enable_rosout(false))
  {
    const auto qos = rclcpp::QoS(10).reliable().transient_local();
    subscription_ = create_subscription<action_msgs::msg::GoalStatusArray>(
      kStatusTopic, qos,
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr, const rclcpp::MessageInfo & info) {
        const auto & gid = info.get_rmw_message_info().publisher_gid;
        std::copy_n(gid.data, status_writer_.size(), status_writer_.begin());
        status_received_ = true;
      });
    node_handle_ = get_node_base_interface()->get_rcl_node_handle();
    client_ = rcl_get_zero_initialized_client();
    const auto options = rcl_client_get_default_options();
    const auto * type = rosidl_typesupport_cpp::get_service_type_support_handle<action_msgs::srv::CancelGoal>();
    if (rcl_client_init(&client_, node_handle_, type, kCancelService, &options) != RCL_RET_OK) {
      throw std::runtime_error(std::string("CLIENT_INIT: ") + rcl_get_error_string().str);
    }
    rmw_client_t * rmw_client = rcl_client_get_rmw_handle(&client_);
    reader_ = rmw_client ? rmw_fastrtps_cpp::get_response_datareader(rmw_client) : nullptr;
    auto * writer = rmw_client ? rmw_fastrtps_cpp::get_request_datawriter(rmw_client) : nullptr;
    if (!reader_ || !writer) {
      throw std::runtime_error("NATIVE_HANDLE_UNAVAILABLE");
    }
    request_writer_ = to_guid(writer->guid());
    response_reader_ = to_guid(reader_->guid());
    std::cout << "{\"kind\":\"ready\",\"request_writer\":\"" << nav_proof::hex(request_writer_) <<
      "\",\"response_reader\":\"" << nav_proof::hex(response_reader_) << "\"}" << std::endl;
  }

  ~Prober() override
  {
    if (node_handle_ && rcl_client_fini(&client_, node_handle_) != RCL_RET_OK) {
      rcl_reset_error();
    }
  }

  std::vector<Guid> graph(const std::string & topic, bool raw) const
  {
    std::vector<Guid> out;
    for (const auto & endpoint : get_publishers_info_by_topic(topic, raw)) {
      Guid g{};
      std::copy_n(endpoint.endpoint_gid().begin(), g.size(), g.begin());
      out.push_back(g);
    }
    std::sort(out.begin(), out.end());
    return out;
  }

  // 응답 reader에 쌓인 표본을 모두 가져온다. 읽을 수 없는 표본도 응답 수에 넣는다(모르는 응답이 있으면 하나뿐이라고 말하지 않는다).
  void drain(std::vector<nav_proof::Reply> & out)
  {
    for (int guard = 0; guard < 64; ++guard) {
      eprosima::fastcdr::FastBuffer buffer;
      rmw_fastrtps_shared_cpp::SerializedData data;
      data.is_cdr_buffer = true;
      data.data = &buffer;
      data.impl = nullptr;
      eprosima::fastdds::dds::SampleInfo info;
      if (reader_->take_next_sample(&data, &info) != ReturnCode_t::RETCODE_OK) {
        return;
      }
      if (!info.valid_data) {
        continue;
      }
      nav_proof::Reply reply;
      reply.related_writer = to_guid(info.related_sample_identity.writer_guid());
      const auto sn = info.related_sample_identity.sequence_number();
      reply.related_sequence = (static_cast<std::int64_t>(sn.high) << 32) | sn.low;
      reply.reply_writer = to_guid(info.sample_identity.writer_guid());
      try {
        rclcpp::SerializedMessage raw(buffer.getBufferSize());
        auto & rcl_message = raw.get_rcl_serialized_message();
        std::memcpy(rcl_message.buffer, buffer.getBuffer(), buffer.getBufferSize());
        rcl_message.buffer_length = buffer.getBufferSize();
        action_msgs::srv::CancelGoal::Response response;
        rclcpp::Serialization<action_msgs::srv::CancelGoal::Response> serialization;
        serialization.deserialize_message(&raw, &response);
        reply.return_code = response.return_code;
        for (const auto & goal : response.goals_canceling) {
          Guid id{};
          std::copy_n(goal.goal_id.uuid.begin(), id.size(), id.begin());
          reply.goals_canceling.push_back(id);
        }
      } catch (const std::exception & error) {
        std::cerr << "nav_proof: BAD_REPLY_PAYLOAD " << error.what() << std::endl;
        reply.return_code = -1;
      }
      out.push_back(reply);
    }
  }

  void probe(const std::string & token, int timeout_ms, int settle_ms)
  {
    using Clock = std::chrono::steady_clock;
    nav_proof::Observation o;
    o.request_writer = request_writer_;
    o.response_reader = response_reader_;
    std::vector<nav_proof::Reply> stale;
    drain(stale);                                    // 앞 요청의 늦은 응답은 이번 관측에 넣지 않는다(기록만)
    o.status_graph_before = graph(kStatusTopic, false);
    o.reply_graph_before = graph(kReplyDdsTopic, true);
    action_msgs::srv::CancelGoal::Request request;   // 0 UUID·0 stamp = 모든 목표 취소
    std::int64_t sequence = 0;
    const bool sent = rcl_send_request(&client_, &request, &sequence) == RCL_RET_OK;
    if (!sent) {
      rcl_reset_error();
    }
    o.request_sequence = sent ? sequence : -1;
    const auto start = Clock::now();
    auto deadline = start + std::chrono::milliseconds(timeout_ms);
    bool answered = false;
    while (rclcpp::ok() && Clock::now() < deadline) {
      rclcpp::spin_some(shared_from_this());
      drain(o.replies);
      if (!answered && std::any_of(o.replies.begin(), o.replies.end(),
          [&o](const nav_proof::Reply & r) {return nav_proof::answers_request(r, o);}))
      {
        answered = true;                             // 첫 응답 뒤에도 잠시 더 본다(두 번째 응답자를 놓치지 않게)
        deadline = std::min(deadline, Clock::now() + std::chrono::milliseconds(settle_ms));
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    rclcpp::spin_some(shared_from_this());
    o.status_received = status_received_;
    o.status_writer = status_writer_;
    o.status_graph_after = graph(kStatusTopic, false);
    o.reply_graph_after = graph(kReplyDdsTopic, true);
    const auto result = nav_proof::evaluate(o);
    std::string line = "{\"kind\":\"verdict\",\"token\":\"" + token + "\",\"verdict\":\"" +
      (sent ? nav_proof::name(result.verdict) : "REQUEST_NOT_SENT") + "\",\"sequence\":" + std::to_string(o.request_sequence) +
      ",\"status_writer\":" + (o.status_received ? "\"" + nav_proof::hex(o.status_writer) + "\"" : std::string("null")) +
      ",\"status_graph\":" + quoted_list(o.status_graph_after) + ",\"reply_graph\":" + quoted_list(o.reply_graph_after) +
      ",\"stale_replies\":" + std::to_string(stale.size()) + ",\"replies\":[";
    for (std::size_t i = 0; i < o.replies.size(); ++i) {
      const auto & r = o.replies[i];
      line += std::string(i ? "," : "") + "{\"mine\":" + (nav_proof::answers_request(r, o) ? "true" : "false") +
        ",\"related_sequence\":" + std::to_string(r.related_sequence) + ",\"related_writer\":\"" + nav_proof::hex(r.related_writer) +
        "\",\"reply_writer\":\"" + nav_proof::hex(r.reply_writer) + "\",\"return_code\":" + std::to_string(r.return_code) +
        ",\"goals_canceling\":" + quoted_list(r.goals_canceling) + "}";
    }
    std::cout << line << "]}" << std::endl;
  }

private:
  rcl_node_t * node_handle_{nullptr};
  rcl_client_t client_;
  eprosima::fastdds::dds::DataReader * reader_{nullptr};
  Guid request_writer_{}, response_reader_{}, status_writer_{};
  bool status_received_{false};
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr subscription_;
};

bool token_ok(const std::string & token)
{
  return !token.empty() && token.size() <= 40 && std::all_of(token.begin(), token.end(), [](char c) {
             return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-' || c == '_';
           });
}
}  // namespace

int main(int argc, char ** argv)
{
  const rlimit no_core{0, 0};                        // core에는 신원 키가 담길 수 있다
  setrlimit(RLIMIT_CORE, &no_core);
  int timeout_ms = 1500, settle_ms = 300;
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::string(argv[i]) == "--timeout-ms") {
      timeout_ms = std::atoi(argv[i + 1]);
    } else if (std::string(argv[i]) == "--settle-ms") {
      settle_ms = std::atoi(argv[i + 1]);
    }
  }
  if (timeout_ms < 100 || timeout_ms > 10000 || settle_ms < 0 || settle_ms > timeout_ms) {
    std::cerr << "nav_proof: BAD_ARGUMENT" << std::endl;
    return 2;
  }
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    const auto identity = nav_proof::runtime_identity_problem(rmw_get_implementation_identifier(), nav_proof::loaded_libraries());
    if (!identity.empty()) {
      std::cerr << "nav_proof: RUNTIME_IDENTITY " << identity << std::endl;
      rclcpp::shutdown();
      return 78;
    }
    auto node = std::make_shared<Prober>();
    std::string pending;
    while (rclcpp::ok()) {
      pollfd input{STDIN_FILENO, POLLIN, 0};
      rclcpp::spin_some(node);
      if (poll(&input, 1, 20) <= 0) {
        continue;
      }
      char chunk[256];
      const auto n = read(STDIN_FILENO, chunk, sizeof(chunk));
      if (n <= 0) {
        break;                                       // 부모가 닫으면 끝낸다
      }
      pending.append(chunk, static_cast<std::size_t>(n));
      for (auto cut = pending.find('\n'); cut != std::string::npos; cut = pending.find('\n')) {
        const auto line = pending.substr(0, cut);
        pending.erase(0, cut + 1);
        if (line.rfind("req ", 0) != 0 || !token_ok(line.substr(4))) {
          std::cerr << "nav_proof: BAD_REQUEST_LINE" << std::endl;
          continue;
        }
        node->probe(line.substr(4), timeout_ms, settle_ms);
      }
      if (pending.size() > 4096) {
        break;
      }
    }
  } catch (const std::exception & error) {
    std::cerr << "nav_proof: " << error.what() << std::endl;
    code = 70;
  }
  rclcpp::shutdown();
  return code;
}
