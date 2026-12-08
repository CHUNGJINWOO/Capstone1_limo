/**
 * @file edge_gate_core.cpp
 * @brief EdgeGateCore 구현. 설계 설명은 edge_gate_core.hpp 상단 주석 참조.
 *
 * 판정 순서를 "싼 검사 → 비싼 검사", "구조적 문제 → 값 문제" 순으로 두었다. 순서 자체가 거부 사유 코드의 우선순위가 되므로
 * 시험(test_edge_gate_core.cpp)이 사유 코드까지 확인한다.
 */
#include "limo_dist_edge/edge_gate_core.hpp"

#include <algorithm>
#include <cmath>

namespace limo_dist_edge
{

const char * to_string(State s)
{
  switch (s) {
    case State::BOOT_STOPPED: return "BOOT_STOPPED";
    case State::SESSION_PENDING: return "SESSION_PENDING";
    case State::ARMED: return "ARMED";
    case State::DRIVING: return "DRIVING";
    case State::TIMEOUT_STOPPED: return "TIMEOUT_STOPPED";
    case State::FAULT_LATCHED: return "FAULT_LATCHED";
  }
  return "UNKNOWN";
}

EdgeGateCore::EdgeGateCore(const Config & cfg)
: cfg_(cfg) {}

uint64_t EdgeGateCore::issue_token(int64_t now_ns)
{
  const uint64_t t = next_token_++;
  tokens_.emplace_back(t, now_ns);
  // 창(window) 크기를 넘으면 가장 오래된 토큰을 잊는다. 잊힌 토큰을 실은 명령은 UNKNOWN_TOKEN으로 거부되는데,
  // 그런 토큰은 어차피 max_cmd_age보다 훨씬 오래된 것이어야 한다(창 12.8 s ≫ 0.4 s).
  while (tokens_.size() > cfg_.token_window) {
    tokens_.pop_front();
  }
  return t;
}

bool EdgeGateCore::token_age(uint64_t token, int64_t now_ns, int64_t * age_ns) const
{
  // 토큰은 증가 순서로 저장되므로 이진 탐색이 가능하지만, 창이 256개라 선형 탐색으로도 충분히 싸다(가독성 우선).
  for (auto it = tokens_.rbegin(); it != tokens_.rend(); ++it) {
    if (it->first == token) {
      *age_ns = now_ns - it->second;
      return true;
    }
  }
  return false;
}

bool EdgeGateCore::finite_twist(const Twist6 & t)
{
  return std::isfinite(t.vx) && std::isfinite(t.vy) && std::isfinite(t.vz) &&
         std::isfinite(t.wx) && std::isfinite(t.wy) && std::isfinite(t.wz);
}

bool EdgeGateCore::is_zero(const Twist6 & t)
{
  return t.vx == 0.0 && t.vy == 0.0 && t.vz == 0.0 && t.wx == 0.0 && t.wy == 0.0 && t.wz == 0.0;
}

Decision EdgeGateCore::reject(const std::string & why)
{
  last_reason_ = why;
  return Decision{false, why};
}

OpenResult EdgeGateCore::open_session(uint64_t session_id, uint64_t nonce, int64_t /*now_ns*/)
{
  if (state_ == State::FAULT_LATCHED) {
    return OpenResult{false, generation_, 0, "LATCHED_RESET_REQUIRED"};
  }
  if (state_ == State::DRIVING || state_ == State::ARMED || state_ == State::TIMEOUT_STOPPED) {
    // 이미 다른(또는 같은) 세션이 제어권을 갖고 있다. 두 노트북 프로세스가 번갈아 세션을 빼앗는 "제어권 충돌"을 막는다.
    // 연결이 정말 끊겼다면 latch_after 뒤 FAULT_LATCHED → 로컬 reset을 거쳐야 새 세션이 열린다.
    return OpenResult{false, generation_, 0, "SESSION_ACTIVE"};
  }
  if (session_id == 0 || nonce == 0) {
    return OpenResult{false, generation_, 0, "INVALID_SESSION_OR_NONCE"};
  }
  if (session_id == session_id_) {
    return OpenResult{false, generation_, 0, "SESSION_ID_REUSED"};
  }
  ++generation_;
  session_id_ = session_id;
  pending_nonce_ = nonce;
  last_seq_ = 0;
  target_vx_ = target_wz_ = 0.0;
  state_ = State::SESSION_PENDING;
  last_reason_ = "SESSION_OPENED";
  return OpenResult{true, generation_, nonce, "SESSION_OPENED"};
}

Decision EdgeGateCore::on_command(const Envelope & env, int64_t now_ns)
{
  if (state_ == State::FAULT_LATCHED) {
    // 래치 원인(LINK_LOST, FOREIGN_WRITER…)을 last_reason_에 보존한다: 래치 뒤 들어오는 명령의 거부 사유로 덮어쓰면
    // 운영자가 "왜 멈췄는지"를 잃는다(격리 ROS 시험에서 발견).
    return Decision{false, "LATCHED"};
  }
  if (state_ == State::BOOT_STOPPED) {
    return reject("NO_SESSION");
  }
  // 1) 세션·세대: 이전 세션(재연결 전) 명령을 구조적으로 차단
  if (env.session_id != session_id_ || env.generation != generation_) {
    return reject("OLD_SESSION");
  }
  // 2) 순서 번호: 같거나 작으면 중복·역순·재전송
  if (env.seq <= last_seq_) {
    return reject("STALE_SEQ");
  }
  // 3) 값 자체가 비정상(NaN/Inf)이면 송신 측 버그 가능성 → 단순 거부가 아니라 래치
  if (!finite_twist(env.twist)) {
    state_ = State::FAULT_LATCHED;
    target_vx_ = target_wz_ = 0.0;
    out_vx_ = out_wz_ = 0.0;
    return reject("NON_FINITE");
  }
  // 4) 신선도: 에코 토큰 기준 명령 나이(LIMO 시계만 사용)
  int64_t age = 0;
  if (env.echo_token == 0 || env.echo_token >= next_token_) {
    return reject("UNKNOWN_TOKEN");  // 발급한 적 없는 토큰(위조·다른 LIMO 재시작 전 토큰)
  }
  if (!token_age(env.echo_token, now_ns, &age)) {
    return reject("UNKNOWN_TOKEN");  // 창 밖으로 밀려난 아주 오래된 토큰
  }
  if (age > cfg_.max_cmd_age_ns) {
    return reject("STALE_TOKEN");
  }
  if (env.ttl_ms == 0) {
    return reject("ZERO_TTL");
  }
  // 5) 차동 구동에 없는 축은 0이어야 한다
  if (env.twist.vy != 0.0 || env.twist.vz != 0.0 || env.twist.wx != 0.0 || env.twist.wy != 0.0) {
    return reject("UNSUPPORTED_AXIS");
  }
  // 6) 상태별 진입 조건
  if (state_ == State::SESSION_PENDING) {
    if (env.nonce != pending_nonce_ || !is_zero(env.twist)) {
      return reject("ARM_REQUIRES_ZERO_AND_NONCE");
    }
    last_seq_ = env.seq;
    pending_nonce_ = 0;  // 1회용
    state_ = State::ARMED;
    last_reason_ = "ARMED";
    return Decision{true, "ARMED"};
  }
  if (state_ == State::TIMEOUT_STOPPED) {
    // 정지 이후에 발급된 토큰을 실은 0 속도 명령만 재무장을 허용한다:
    // "노트북이 정지 사실 이후의 LIMO 상태를 보고 다시 시작한다"는 증거가 된다. 정지 전 명령의 자동 재실행을 막는 핵심.
    int64_t tok_age = 0;
    token_age(env.echo_token, now_ns, &tok_age);
    const int64_t token_emitted_at = now_ns - tok_age;
    if (!is_zero(env.twist) || token_emitted_at <= stopped_at_ns_) {
      return reject("REARM_REQUIRED");
    }
    last_seq_ = env.seq;
    state_ = State::ARMED;
    last_reason_ = "REARMED";
    return Decision{true, "REARMED"};
  }
  // 7) 속도 범위: 상한을 넘는 명령은 잘라서(clamp) 받지 않고 거부한다. 잘라 받으면 상위 계획기는 자기 명령이
  //    실행된 줄 알고 경로 추종 오차를 엉뚱한 곳에서 찾게 된다. 거부하면 이전 목표가 만료돼 정지한다.
  if (env.twist.vx > cfg_.max_vx || env.twist.vx < cfg_.min_vx || std::fabs(env.twist.wz) > cfg_.max_wz) {
    return reject("OUT_OF_RANGE");
  }
  const int64_t ttl_ns = std::min<int64_t>({static_cast<int64_t>(env.ttl_ms) * 1'000'000, cfg_.max_ttl_ns, cfg_.cmd_timeout_ns});
  last_seq_ = env.seq;
  target_vx_ = env.twist.vx;
  target_wz_ = env.twist.wz;
  deadline_ns_ = now_ns + ttl_ns;
  state_ = State::DRIVING;
  last_reason_ = "ACCEPTED";
  return Decision{true, "ACCEPTED"};
}

namespace
{
/// 속도 크기가 커지는 쪽만 a_max·dt로 제한하고, 줄어드는 쪽(감속·정지)과 부호 반전은 즉시 0 쪽으로 보낸다.
/// 이유: 정지 명령이 늦게 반영되면 위험하지만, 급가속은 바퀴 미끄러짐·오도메트리 오차를 키운다.
double limit_step(double cur, double target, double a_max, double dt)
{
  if (cur * target < 0.0) {
    return 0.0;  // 부호 반전: 이번 주기는 0으로, 다음 주기부터 반대 방향 가속
  }
  if (std::fabs(target) <= std::fabs(cur)) {
    return target;  // 감속은 제한 없음
  }
  const double step = a_max * dt;
  return target > cur ? std::min(target, cur + step) : std::max(target, cur - step);
}
}  // namespace

std::pair<double, double> EdgeGateCore::output(int64_t now_ns)
{
  if (state_ == State::DRIVING && now_ns > deadline_ns_) {
    // 유효기간 만료: 목표를 0으로 지운다(이전 명령 재사용 금지).
    state_ = State::TIMEOUT_STOPPED;
    stopped_at_ns_ = now_ns;
    target_vx_ = target_wz_ = 0.0;
    last_reason_ = "CMD_TIMEOUT";
  }
  if (state_ == State::TIMEOUT_STOPPED && now_ns - stopped_at_ns_ > cfg_.latch_after_ns) {
    state_ = State::FAULT_LATCHED;
    last_reason_ = "LINK_LOST";
  }
  if (state_ != State::DRIVING) {
    target_vx_ = target_wz_ = 0.0;
  }
  const double dt = last_output_ns_ < 0 ? 0.0 : static_cast<double>(now_ns - last_output_ns_) * 1e-9;
  last_output_ns_ = now_ns;
  out_vx_ = limit_step(out_vx_, target_vx_, cfg_.max_ax, dt);
  out_wz_ = limit_step(out_wz_, target_wz_, cfg_.max_aw, dt);
  return {out_vx_, out_wz_};
}

void EdgeGateCore::fault(const std::string & reason)
{
  state_ = State::FAULT_LATCHED;
  target_vx_ = target_wz_ = 0.0;
  out_vx_ = out_wz_ = 0.0;
  last_reason_ = reason;
}

bool EdgeGateCore::reset_latch(std::string * why)
{
  if (state_ != State::FAULT_LATCHED) {
    if (why) {*why = "NOT_LATCHED";}
    return false;
  }
  state_ = State::BOOT_STOPPED;
  pending_nonce_ = 0;
  last_seq_ = 0;
  // session_id_는 일부러 남겨 둔다: 같은 세션 ID로 다시 여는 것(SESSION_ID_REUSED)을 막아,
  // 래치 이전 세션의 늦은 명령이 새 세션과 섞이지 않게 한다.
  target_vx_ = target_wz_ = out_vx_ = out_wz_ = 0.0;
  last_reason_ = "RESET";
  if (why) {*why = "RESET";}
  return true;
}

}  // namespace limo_dist_edge
