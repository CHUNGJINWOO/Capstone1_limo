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
  advance(now_ns);
  now_ns = clock_ns_;  // 시각이 거꾸로 왔다면 보정된 값을 기록한다(토큰 송신 시각이 되돌아가면 나이 계산이 틀어진다)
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


void EdgeGateCore::clear_approval()
{
  approved_ = false;
  approval_deadline_ns_ = 0;
}

void EdgeGateCore::enter_stop(State s, const std::string & reason, StopCause c, int64_t at_ns)
{
  state_ = s;
  last_reason_ = reason;
  cause_ = c;
  stopped_at_ns_ = at_ns;
  target_vx_ = target_wz_ = 0.0;
  out_vx_ = out_wz_ = 0.0;  // 정지는 가속 제한 없이 즉시 0(감속 제한은 정상 주행 중의 목표 변경에만 적용)
  clear_approval();
  ++fault_epoch_;           // 이 정지 이전에 발급된 모든 승인은 이제 무효다(승인은 fault_epoch에 묶여 있다)
}

void EdgeGateCore::advance(int64_t now_ns)
{
  // 시각 단조성: 호출자가 과거 시각을 넘기면(스케줄링 역전·테스트 실수) 마지막으로 본 시각을 쓴다. 시간이 거꾸로 가서
  // 만료된 권한이 되살아나는 일을 막는다.
  if (!has_clock_ || now_ns > clock_ns_) {
    clock_ns_ = now_ns;
    has_clock_ = true;
  }
  const int64_t now = clock_ns_;

  // 승인 유효기간 만료: 갱신이 없으면 코어가 스스로 권한을 거둔다. fault_epoch는 올리지 않는다(고장이 아니므로) —
  // 대신 approval_epoch가 유지되어 같은 번호의 재사용은 불가능하다.
  if (approved_ && now >= approval_deadline_ns_) {
    clear_approval();
    if (state_ == State::DRIVING) {
      state_ = State::ARMED;
      target_vx_ = target_wz_ = out_vx_ = out_wz_ = 0.0;
      last_reason_ = "APPROVAL_EXPIRED";
    }
  }
  // 세션 대기 만료: Grant가 유실돼 무장 못 한 세션을 버린다. 아직 어떤 명령도 수락된 적 없는 세션이므로 같은 session_id를
  // 다시 쓰게 해도(session_id_=0) 늦은 명령이 섞일 위험이 없다.
  if (state_ == State::SESSION_PENDING && now - session_opened_ns_ >= cfg_.pending_timeout_ns) {
    state_ = State::BOOT_STOPPED;
    session_id_ = 0;
    pending_nonce_ = 0;
    last_reason_ = "PENDING_TIMEOUT";
  }
  // 주행 중 만료: 입력 정지(안전)가 명령 시한 초과(통신)보다 우선한다. 정지 시각은 실제 만료 시각으로 기록한다.
  if (state_ == State::DRIVING) {
    if (!inputs_ok_) {
      enter_stop(State::TIMEOUT_STOPPED, inputs_reason_.empty() ? std::string("LOCAL_INPUT_STALE") : inputs_reason_,
        StopCause::SAFETY, now);
    } else if (now >= deadline_ns_) {
      enter_stop(State::TIMEOUT_STOPPED, "CMD_TIMEOUT", StopCause::COMMS, deadline_ns_);
    }
  }
  // 무장 유휴 만료(R-2): 세션은 열렸지만 명령이 끊긴 경우. 이전에는 시간 제한이 없어 새 세션도 로컬 reset도 불가능했다.
  if (state_ == State::ARMED && now - last_valid_ns_ >= cfg_.arm_idle_timeout_ns) {
    enter_stop(State::TIMEOUT_STOPPED, "ARMED_IDLE_TIMEOUT", StopCause::COMMS, last_valid_ns_ + cfg_.arm_idle_timeout_ns);
  }
  // 정지가 오래 지속되면 연결 상실로 보고 래치(로컬 운영자 reset 필요).
  if (state_ == State::TIMEOUT_STOPPED && now - stopped_at_ns_ >= cfg_.latch_after_ns) {
    const StopCause keep = cause_;
    enter_stop(State::FAULT_LATCHED, "LINK_LOST", keep, stopped_at_ns_ + cfg_.latch_after_ns);
  }
}

void EdgeGateCore::poll(int64_t now_ns) {advance(now_ns);}

Decision EdgeGateCore::reject(const std::string & why)
{
  last_reason_ = why;
  return Decision{false, why};
}

OpenResult EdgeGateCore::open_session(uint64_t session_id, uint64_t nonce, int64_t now_ns)
{
  advance(now_ns);
  now_ns = clock_ns_;
  if (state_ == State::FAULT_LATCHED) {
    return OpenResult{false, generation_, 0, "LATCHED_RESET_REQUIRED"};
  }
  if (state_ == State::DRIVING || state_ == State::ARMED) {
    // 이미 다른(또는 같은) 세션이 제어권을 갖고 있다. 두 노트북 프로세스가 번갈아 세션을 빼앗는 "제어권 충돌"을 막는다.
    // 연결이 정말 끊겼다면 latch_after 뒤 FAULT_LATCHED → 로컬 reset을 거쳐야 새 세션이 열린다.
    return OpenResult{false, generation_, 0, "SESSION_ACTIVE"};
  }
  if (session_id == 0 || nonce == 0) {
    return OpenResult{false, generation_, 0, "INVALID_SESSION_OR_NONCE"};
  }
  if (state_ == State::SESSION_PENDING && session_id == session_id_) {
    // 같은 요청자의 재전송(Grant 유실 복구, R-12): 같은 세대·nonce로 멱등 응답한다. 새 세대를 만들지 않는다.
    return OpenResult{true, generation_, pending_nonce_, "SESSION_REOPENED_IDEMPOTENT"};
  }
  if (session_id == session_id_) {
    return OpenResult{false, generation_, 0, "SESSION_ID_REUSED"};
  }
  ++generation_;
  session_opened_ns_ = now_ns;
  session_id_ = session_id;
  pending_nonce_ = nonce;
  last_seq_ = 0;
  target_vx_ = target_wz_ = 0.0;
  clear_approval();  // 새 세션 = 새 통신 문맥. 통신이 복구되어 세션이 다시 열려도 승인은 승계되지 않는다(자동 주행 재개 금지).
  cause_ = StopCause::NONE;
  state_ = State::SESSION_PENDING;
  last_reason_ = "SESSION_OPENED";
  return OpenResult{true, generation_, nonce, "SESSION_OPENED"};
}

Decision EdgeGateCore::on_command(const Envelope & env, int64_t now_ns)
{
  // 판정 전에 시간 경과 전이를 먼저 반영한다. 이것이 없으면 만료 직후 명령 콜백이 출력 타이머보다 먼저 실행될 때
  // 만료된 세션이 새 명령으로 되살아난다(codex-02 P0).
  advance(now_ns);
  now_ns = clock_ns_;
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
    enter_stop(State::FAULT_LATCHED, "NON_FINITE", StopCause::SAFETY, now_ns);
    return Decision{false, "NON_FINITE"};
  }
  // 4) 신선도: 에코 토큰 기준 명령 나이(LIMO 시계만 사용)
  int64_t age = 0;
  if (env.echo_token == 0 || env.echo_token >= next_token_) {
    return reject("UNKNOWN_TOKEN");  // 발급한 적 없는 토큰(위조·다른 LIMO 재시작 전 토큰)
  }
  if (!token_age(env.echo_token, now_ns, &age)) {
    return reject("UNKNOWN_TOKEN");  // 창 밖으로 밀려난 아주 오래된 토큰
  }
  if (age >= cfg_.max_cmd_age_ns) {
    return reject("STALE_TOKEN");  // 반열린 구간: 토큰 발급 후 정확히 max_cmd_age 시점에는 이미 만료
  }
  // 토큰을 세션에 묶는다: 이 세션을 열기 전에 발급된 토큰은 "이 세션이 시작된 뒤의 LIMO 상태를 보고 만든 명령"이라는
  // 증거가 될 수 없다(이전 세션 시절 만들어 둔 명령에 아직 신선한 토큰이 붙어 오는 경우 차단).
  if (now_ns - age < session_opened_ns_) {
    return reject("TOKEN_BEFORE_SESSION");
  }
  if (!inputs_ok_) {
    return reject("LOCAL_INPUT_STALE");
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
    last_valid_ns_ = now_ns;
    pending_nonce_ = 0;  // 1회용
    state_ = State::ARMED;
    last_reason_ = "ARMED";
    return Decision{true, "ARMED"};
  }
  if (state_ == State::TIMEOUT_STOPPED && !cfg_.allow_zero_rearm) {
    return reject("NEW_SESSION_REQUIRED");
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
    last_valid_ns_ = now_ns;
    state_ = State::ARMED;
    last_reason_ = "REARMED";
    return Decision{true, "REARMED"};
  }
  // 7) 속도 범위: 상한을 넘는 명령은 잘라서(clamp) 받지 않고 거부한다. 잘라 받으면 상위 계획기는 자기 명령이
  //    실행된 줄 알고 경로 추종 오차를 엉뚱한 곳에서 찾게 된다. 거부하면 이전 목표가 만료돼 정지한다.
  if (env.twist.vx > cfg_.max_vx || env.twist.vx < cfg_.min_vx || std::fabs(env.twist.wz) > cfg_.max_wz) {
    return reject("OUT_OF_RANGE");
  }
  // 비영 속도는 Edge가 직접 확인한 주행 승인이 있어야만 받는다(정지 명령은 승인 없이도 항상 받는다).
  if (!is_zero(env.twist) && !approved_) {
    return reject("NOT_APPROVED");
  }
  const int64_t ttl_ns = std::min<int64_t>({static_cast<int64_t>(env.ttl_ms) * 1'000'000, cfg_.max_ttl_ns, cfg_.cmd_timeout_ns});
  last_seq_ = env.seq;
  last_valid_ns_ = now_ns;
  target_vx_ = env.twist.vx;
  target_wz_ = env.twist.wz;
  // 유효 종료 = min(수락 + TTL, 토큰 발급 + max_cmd_age): 토큰 나이와 TTL이 겹쳐 허용 시간이 늘어나지 않게 한다(R-11).
  token_issued_ns_ = now_ns - age;
  deadline_ns_ = std::min(now_ns + ttl_ns, token_issued_ns_ + cfg_.max_cmd_age_ns);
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
  advance(now_ns);  // 만료·래치 전이는 advance()가 모든 진입점에서 동일하게 처리한다
  now_ns = clock_ns_;
  if (state_ != State::DRIVING) {
    target_vx_ = target_wz_ = 0.0;
  }
  const double dt = last_output_ns_ < 0 ? 0.0 : static_cast<double>(now_ns - last_output_ns_) * 1e-9;
  last_output_ns_ = now_ns;
  out_vx_ = limit_step(out_vx_, target_vx_, cfg_.max_ax, dt);
  out_wz_ = limit_step(out_wz_, target_wz_, cfg_.max_aw, dt);
  return {out_vx_, out_wz_};
}

void EdgeGateCore::set_local_inputs(bool ok, const std::string & reason)
{
  inputs_ok_ = ok;
  inputs_reason_ = ok ? std::string() : reason;
}

void EdgeGateCore::fault(const std::string & reason)
{
  // 외부에서 감지한 고장(출력 토픽 writer 충돌 등)은 안전 원인이다. 시각 인자가 없으므로 마지막으로 본 시각을 쓴다.
  enter_stop(State::FAULT_LATCHED, reason, StopCause::SAFETY, clock_ns_);
}

ApproveResult EdgeGateCore::approve_drive(
  uint64_t issuer_id, uint64_t boot_id, uint32_t fault_epoch, uint64_t approval_epoch, int64_t valid_ns, int64_t now_ns)
{
  advance(now_ns);
  now_ns = clock_ns_;
  // 승인 출처: 통신 상대가 누구든 등록된 승인 주체가 아니면 거부한다(목록이 비어 있으면 모두 거부 — fail-closed).
  if (std::find(cfg_.approval_issuers.begin(), cfg_.approval_issuers.end(), issuer_id) == cfg_.approval_issuers.end()) {
    return {false, "ISSUER_NOT_ALLOWED"};
  }
  if (boot_id != cfg_.boot_id) {return {false, "BOOT_MISMATCH"};}
  if (state_ == State::FAULT_LATCHED) {return {false, "LATCHED"};}
  if (state_ != State::SESSION_PENDING && state_ != State::ARMED && state_ != State::DRIVING) {
    return {false, "NO_ACTIVE_SESSION"};
  }
  // 늦게 도착한 옛 승인: 요청이 본 fault_epoch가 지금과 다르면 그 사이에 정지가 있었다는 뜻이므로 거부한다.
  if (fault_epoch != fault_epoch_) {return {false, "STALE_FAULT_EPOCH"};}
  if (!inputs_ok_) {return {false, "LOCAL_INPUT_STALE"};}
  if (valid_ns <= 0) {return {false, "ZERO_VALIDITY"};}
  if (approval_epoch <= approval_epoch_) {
    if (approved_ && approval_epoch == approval_epoch_) {return {true, "ALREADY_APPROVED"};}  // 재전송: 연장하지 않는다
    return {false, "APPROVAL_REPLAY"};
  }
  approved_ = true;
  approval_issuer_ = issuer_id;
  approval_epoch_ = approval_epoch;
  approval_deadline_ns_ = now_ns + std::min(valid_ns, cfg_.max_approval_ns);
  last_reason_ = "APPROVED";
  return {true, "APPROVED"};
}

bool EdgeGateCore::revoke_drive(int64_t now_ns)
{
  advance(now_ns);
  if (!approved_) {return false;}
  clear_approval();
  if (state_ == State::DRIVING) {
    state_ = State::ARMED;
    target_vx_ = target_wz_ = out_vx_ = out_wz_ = 0.0;
  }
  last_reason_ = "APPROVAL_REVOKED";
  return true;
}

CloseResult EdgeGateCore::close_session(uint64_t boot_id, uint64_t session_id, uint32_t generation, int64_t now_ns)
{
  // 학습 주석: 판정 전에 시간 경과 전이(만료·래치)를 먼저 반영한다. 만료 직전에 보낸 종료 요청이 늦게 도착해도
  // 이미 TIMEOUT_STOPPED·FAULT_LATCHED가 된 상태라면 그 정지·래치는 그대로 남는다(정상 종료로 바꾸지 않는다).
  advance(now_ns);
  if (boot_id != cfg_.boot_id) {return {false, "BOOT_MISMATCH"};}
  if (session_id == 0) {return {false, "INVALID_SESSION"};}
  if (state_ == State::FAULT_LATCHED) {return {false, "LATCHED"};}  // 고장 래치 해제는 로컬 reset만
  // 중복·지연 요청: 같은 세션을 이미 정상 종료했다면 상태를 건드리지 않고 같은 답을 준다(멱등). 그 뒤에 열린 새 세션은
  // session_id·generation이 달라 아래 STALE_SESSION으로 거부되므로 오래된 종료 요청이 새 정상 세션을 닫지 못한다.
  if (session_id == closed_session_id_ && generation == closed_generation_) {
    return {true, "ALREADY_CLOSED"};
  }
  if (session_id != session_id_ || generation != generation_) {return {false, "STALE_SESSION"};}
  if (state_ == State::TIMEOUT_STOPPED || state_ == State::BOOT_STOPPED) {
    // TIMEOUT_STOPPED: 이미 정지했고 원인(통신·안전)에 따라 래치로 가는 중이다. 정상 종료로 바꾸면 연결 상실 래치를 피하게 된다.
    // BOOT_STOPPED(같은 세션 ID): reset 뒤 남아 있는 ID다. 닫을 세션이 없다.
    return {false, "STOPPED_NOT_CLOSABLE"};
  }
  // SESSION_PENDING·ARMED·DRIVING: 정지 방향 전이. enter_stop이 목표·출력을 즉시 0으로, 승인을 지우고 fault_epoch를 올린다
  // (늦게 도착한 옛 승인은 STALE_FAULT_EPOCH). 그다음 래치로 가지 않도록 BOOT_STOPPED로 둔다.
  enter_stop(State::BOOT_STOPPED, "SESSION_CLOSED", StopCause::NONE, clock_ns_);
  pending_nonce_ = 0;      // 1회용 nonce 폐기: 닫힌 세션은 같은 nonce로 다시 무장할 수 없다
  last_seq_ = 0;
  closed_session_id_ = session_id;
  closed_generation_ = generation;
  // session_id_는 일부러 남겨 둔다(reset_latch와 같은 이유: 같은 ID로 다시 열기 SESSION_ID_REUSED 방지).
  return {true, "SESSION_CLOSED"};
}

bool EdgeGateCore::reset_latch(std::string * why)
{
  advance(clock_ns_);
  if (state_ != State::FAULT_LATCHED) {
    if (why) {*why = "NOT_LATCHED";}
    return false;
  }
  state_ = State::BOOT_STOPPED;
  ++fault_epoch_;       // reset 이전에 만들어진 승인 요청은 reset 뒤에도 무효다
  clear_approval();
  cause_ = StopCause::NONE;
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
