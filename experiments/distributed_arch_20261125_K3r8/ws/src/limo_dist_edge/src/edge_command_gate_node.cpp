/**
 * @file edge_command_gate_node.cpp
 * @brief EdgeGateCore를 ROS 2(rclcpp) 노드로 감싼 LIMO 측 명령 게이트. (실험 패키지, 실차 미배포)
 *
 * 데이터 흐름 (설계안, docs/PHASE1_DESIGN.md §5)
 *   노트북 Nav2 → (CmdEnvelope, 경계 브리지) → [edge_command_gate] → output_topic(기본 /fleet/nav_cmd_vel)
 *     → 기존 fleet_motion_watchdog → /cmd_vel_raw → 기존 Safety Gate(stall_detector_node) → 모터 드라이버
 *   이 노드는 기존 Watchdog·Gate를 **대체하지 않고 앞에 붙는** 계층이다. 최종 모터 writer는 여전히 기존 Gate 하나다.
 *
 * ROS 2 구성 요소
 *   Subscriber  input_topic (CmdEnvelope)  : QoS BestEffort, KeepLast(1) — 최신 명령만 의미가 있고, 재전송으로 늦게 온
 *                                            명령은 어차피 seq·토큰 검사로 버려지므로 Reliable 재전송 대기를 피한다.
 *   Publisher   output_topic (Twist)       : Reliable, KeepLast(1) — 같은 LIMO 안의 하위 Watchdog으로 가는 로컬 경로.
 *   Publisher   heartbeat_topic (EdgeHeartbeat) : 20 Hz, 신선도 토큰 발급.
 *   Publisher   status_topic (std_msgs/String JSON) : 기존 /stall_detector/status_json과 같은 관측 방식.
 *   Service     open_session (OpenSession), reset_latch (std_srvs/Trigger, 로컬 운영자용)
 *   Timer       output_rate_hz(50 Hz)로 output()을 호출 — 명령이 안 와도 주기적으로 0 또는 현재 값을 내보내
 *               하위 Watchdog이 "입력 끊김"과 "0 명령"을 구분할 수 있게 한다.
 * 시간: rclcpp::Clock(RCL_STEADY_TIME) — 벽시계(NTP 보정으로 점프 가능) 대신 단조 시계. use_sim_time과 무관.
 * Executor: 기본 단일 스레드 → 모든 콜백이 순차 실행되어 EdgeGateCore에 별도 mutex가 필요 없다.
 *
 * Writer 충돌 검사: 매 주기 output_topic의 publisher 수가 1(자기 자신)을 넘으면 FAULT_LATCHED.
 *   한계 — 그래프 정보는 discovery 지연이 있고 이름·개수 기반이라 인증이 아니다. 경계 allowlist·SROS2가 실제 접근 제어 수단이다.
 */
#include <chrono>
#include <memory>
#include <random>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "limo_dist_edge/edge_gate_core.hpp"
#include "limo_dist_msgs/msg/cmd_envelope.hpp"
#include "limo_dist_msgs/msg/edge_heartbeat.hpp"
#include "limo_dist_msgs/srv/open_session.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace limo_dist_edge
{

class EdgeCommandGateNode : public rclcpp::Node
{
public:
  EdgeCommandGateNode()
  : Node("edge_command_gate"), steady_(RCL_STEADY_TIME), rng_(std::random_device{}())
  {
    Config c;
    c.cmd_timeout_ns = ms_param("cmd_timeout_ms", 250);
    c.max_ttl_ns = ms_param("max_ttl_ms", 300);
    c.max_cmd_age_ns = ms_param("max_cmd_age_ms", 400);
    c.latch_after_ns = ms_param("latch_after_ms", 2000);
    c.max_vx = declare_parameter("max_vx", 0.15);
    c.min_vx = declare_parameter("min_vx", 0.0);
    c.max_wz = declare_parameter("max_wz", 0.5);
    c.max_ax = declare_parameter("max_ax", 0.5);
    c.max_aw = declare_parameter("max_aw", 1.5);
    core_ = std::make_unique<EdgeGateCore>(c);

    const auto input = declare_parameter<std::string>("input_topic", "/edge/cmd_envelope");
    output_topic_ = declare_parameter<std::string>("output_topic", "/fleet/nav_cmd_vel");
    const double out_hz = declare_parameter("output_rate_hz", 50.0);
    const double hb_hz = declare_parameter("heartbeat_rate_hz", 20.0);

    out_pub_ = create_publisher<geometry_msgs::msg::Twist>(output_topic_, rclcpp::QoS(1).reliable());
    hb_pub_ = create_publisher<limo_dist_msgs::msg::EdgeHeartbeat>("/edge/heartbeat", rclcpp::QoS(1).best_effort());
    status_pub_ = create_publisher<std_msgs::msg::String>("/edge/status_json", rclcpp::QoS(10).reliable());
    sub_ = create_subscription<limo_dist_msgs::msg::CmdEnvelope>(
      input, rclcpp::QoS(1).best_effort(),
      [this](limo_dist_msgs::msg::CmdEnvelope::ConstSharedPtr m) {on_cmd(*m);});
    open_srv_ = create_service<limo_dist_msgs::srv::OpenSession>(
      "/edge/open_session",
      [this](const std::shared_ptr<limo_dist_msgs::srv::OpenSession::Request> req,
      std::shared_ptr<limo_dist_msgs::srv::OpenSession::Response> res) {
        std::uniform_int_distribution<uint64_t> d(1, UINT64_MAX);  // nonce 0은 "없음"이라 제외
        const auto r = core_->open_session(req->session_id, d(rng_), now_ns());
        res->accepted = r.accepted; res->generation = r.generation; res->nonce = r.nonce; res->reason = r.reason;
        RCLCPP_INFO(get_logger(), "open_session %s gen=%u (%s)", r.accepted ? "accepted" : "rejected", r.generation, r.reason.c_str());
      });
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/edge/reset_latch",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>, std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        std::string why;
        res->success = core_->reset_latch(&why);
        res->message = why;
      });
    out_timer_ = create_wall_timer(period(out_hz), [this]() {tick();});
    hb_timer_ = create_wall_timer(period(hb_hz), [this]() {heartbeat();});
    RCLCPP_INFO(get_logger(), "edge_command_gate: %s -> %s (BOOT_STOPPED, zero output)", input.c_str(), output_topic_.c_str());
  }

private:
  int64_t ms_param(const std::string & name, int64_t def)
  {
    return declare_parameter<int64_t>(name, def) * 1'000'000;
  }
  static std::chrono::nanoseconds period(double hz)
  {
    return std::chrono::nanoseconds(static_cast<int64_t>(1e9 / hz));
  }
  int64_t now_ns() {return steady_.now().nanoseconds();}

  void on_cmd(const limo_dist_msgs::msg::CmdEnvelope & m)
  {
    Envelope e;
    e.session_id = m.session_id; e.generation = m.generation; e.seq = m.seq; e.echo_token = m.echo_token;
    e.nonce = m.nonce; e.ttl_ms = m.ttl_ms;
    e.twist = Twist6{m.twist.linear.x, m.twist.linear.y, m.twist.linear.z, m.twist.angular.x, m.twist.angular.y, m.twist.angular.z};
    const auto d = core_->on_command(e, now_ns());
    if (d.accepted) {++accepted_;} else {++rejected_;}
    last_decision_ = d.reason;
    publish_status(-1.0, 0.0);  // 판정마다 즉시 상태를 알린다(주기 상태만으로는 관측 쪽이 낡은 값을 읽을 수 있음)
  }

  void tick()
  {
    // count_publishers는 discovery된 writer 수(자기 포함). 1을 넘으면 다른 프로세스도 같은 출력 토픽에 쓰는 중.
    if (core_->state() != State::FAULT_LATCHED && count_publishers(output_topic_) > 1) {
      core_->fault("FOREIGN_WRITER_ON_OUTPUT");
    }
    const auto [vx, wz] = core_->output(now_ns());
    geometry_msgs::msg::Twist t;
    t.linear.x = vx;
    t.angular.z = wz;
    out_pub_->publish(t);
    if (++ticks_ % 10 == 0) {publish_status(vx, wz);}
  }

  void heartbeat()
  {
    limo_dist_msgs::msg::EdgeHeartbeat hb;
    hb.token = core_->issue_token(now_ns());
    hb.generation = core_->generation();
    hb.session_id = core_->session_id();
    hb.state = static_cast<uint8_t>(core_->state());
    hb.reason = core_->last_reason();
    hb_pub_->publish(hb);
  }

  void publish_status(double vx, double wz)
  {
    std::ostringstream s;
    s << "{\"state\":\"" << to_string(core_->state()) << "\",\"reason\":\"" << core_->last_reason()
      << "\",\"last_decision\":\"" << last_decision_
      << "\",\"generation\":" << core_->generation() << ",\"accepted\":" << accepted_ << ",\"rejected\":" << rejected_
      << ",\"out_vx\":" << vx << ",\"out_wz\":" << wz << "}";  // out_vx=-1: 판정 이벤트(출력 주기가 아님)
    std_msgs::msg::String m;
    m.data = s.str();
    status_pub_->publish(m);
  }

  rclcpp::Clock steady_;
  std::mt19937_64 rng_;
  std::unique_ptr<EdgeGateCore> core_;
  std::string output_topic_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr out_pub_;
  rclcpp::Publisher<limo_dist_msgs::msg::EdgeHeartbeat>::SharedPtr hb_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<limo_dist_msgs::msg::CmdEnvelope>::SharedPtr sub_;
  rclcpp::Service<limo_dist_msgs::srv::OpenSession>::SharedPtr open_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr out_timer_, hb_timer_;
  uint64_t accepted_{0}, rejected_{0}, ticks_{0};
  std::string last_decision_{"NONE"};
};

}  // namespace limo_dist_edge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<limo_dist_edge::EdgeCommandGateNode>());
  rclcpp::shutdown();
  return 0;
}
