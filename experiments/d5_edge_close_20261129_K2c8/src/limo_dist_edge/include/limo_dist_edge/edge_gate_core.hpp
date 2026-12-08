/**
 * @file edge_gate_core.hpp
 * @brief LIMO(Edge) 쪽 명령 게이트의 핵심 상태기계 — ROS에 의존하지 않는 순수 C++17.
 *
 * ## 왜 필요한가
 * 분산 구성에서는 속도 명령이 노트북(Nav2)에서 만들어져 Wi-Fi·Tailscale을 건너온다. 이때 생기는 문제:
 *  - 네트워크가 끊기면 마지막 명령이 계속 유효한 것처럼 남을 수 있다 → 로컬 타임아웃으로 0 출력.
 *  - 지연·재전송으로 **오래된 명령이 늦게 도착**할 수 있다 → 로컬 타임아웃만으로는 못 거른다
 *    (방금 도착했으니 "수신 후 경과 시간"은 0이다). 생성 시각(issued_at)은 노트북 시계라 LIMO 시계와 직접 비교할 수 없다.
 *  - 재연결 후 이전 세션 명령이 섞여 들어올 수 있다 → 세션 ID·세대(generation)·순서 번호(seq)로 거른다.
 *
 * ## 신선도 판단: 에코 토큰(echo token) — 서로 다른 호스트 시계를 비교하지 않는 방법
 * LIMO가 주기적으로 heartbeat token(단순 카운터)을 보내고 "언제 보냈는지"를 **자기 단조 시계(steady clock)** 로 기억한다.
 * 노트북은 마지막으로 받은 토큰을 명령에 실어 보낸다. 명령이 도착하면
 *     명령 나이 상한 = 지금(LIMO) − 토큰 송신 시각(LIMO)
 * 이므로 두 시계 모두 LIMO 것이다. 이 값은 LIMO→노트북 지연 + 노트북 처리 + 노트북→LIMO 지연을 모두 포함하는 보수적 상한이다.
 * 노트북이 오래된 정보로 만든 명령, 네트워크에 오래 갇혀 있다 늦게 온 명령은 모두 이 상한이 커져서 거부된다.
 * (issued_at은 기록·진단용으로만 쓴다.)
 *
 * ## 상태 (State)
 *   BOOT_STOPPED → (OpenSession) → SESSION_PENDING → (0속도 + nonce 명령) → ARMED → (유효 명령) → DRIVING
 *   DRIVING → (유효기간 만료·로컬 입력 정지) → TIMEOUT_STOPPED → (기본) 새 OpenSession 필요
 *                                                  (allow_zero_rearm=true일 때만) 정지 이후 토큰 + 0속도 명령으로 재무장
 *   TIMEOUT_STOPPED → (latch_after 이상 지속 = 연결 상실) → FAULT_LATCHED → (로컬 reset) → BOOT_STOPPED → 새 세션 필요
 *   NaN/Inf, 외부 writer 충돌 → 즉시 FAULT_LATCHED
 * 시작·재시작 기본 상태는 BOOT_STOPPED(0 출력). 정지 후 "이전 명령"이 다시 실행되는 경로는 없다:
 * 만료된 목표는 0으로 지워지고, 재개하려면 정지 이후에 발급된 토큰을 가진 새 명령이 필요하다.
 *
 * ## 시간 경계와 호출 순서 독립성 (2026-11-26 보강, codex-02 P0 재현 후 수정)
 * 시간 경과로 생기는 전이(명령 만료, ARMED 유휴 만료, 세션 대기 만료, 승인 만료, 정지 후 래치)는 **모든 진입점**
 * (on_command / output / open_session / approve_drive / revoke_drive / issue_token / poll)이 시작할 때 `advance(now)` 한 곳에서 처리한다.
 * 그래서 "출력 타이머가 먼저 실행됐는가, 명령 콜백이 먼저 실행됐는가"와 무관하게 같은 시각이면 같은 상태가 된다.
 * 유효기간은 반열린 구간 [수락 시각, 수락 시각+ttl): **정확히 만료 시각에는 이미 만료**다(`>=`). 전이 시각(stopped_at)은 감지 시각이 아니라
 * 실제 만료 시각으로 기록하여 콜백이 늦어도 래치 시각이 밀리지 않게 한다. 호출자가 보낸 시각이 과거로 돌아가면(단조성 위반) 무시하고 마지막 시각을 쓴다.
 *
 * ## 신선도 예산: 토큰 나이와 TTL이 겹쳐 허용 시간이 늘어나지 않게 한다 (2026-11-26, R-11)
 * 명령이 "토큰 발급 시점의 LIMO 상태를 보고 만들어졌다"는 증거는 토큰 발급 후 max_cmd_age(기본 400 ms) 동안만 유효하다.
 * 수락 시점의 토큰 나이가 399 ms여도 TTL 250 ms를 그대로 주면 토큰 발급 후 649 ms까지 그 명령이 출력되어 버린다(이전 동작).
 * 그래서 유효 종료 시각 = min(수락 시각 + TTL, **토큰 발급 시각 + max_cmd_age**). 두 한도가 겹쳐도 어떤 명령도 토큰 발급 후
 * max_cmd_age를 넘겨 출력되지 않는다. 토큰 나이가 max_cmd_age 이상이면 수락 자체를 거부한다(반열린 구간).
 *
 * ## 주행 승인(drive approval)과 정지 세대(fault epoch) — Edge에서 독립적으로 검증
 * 통신(세션)과 움직여도 된다는 승인은 별개다. 코어는 승인 상태를 자기 안에 두고, **비영 속도 명령은 승인이 없으면 거부**(`NOT_APPROVED`)한다.
 *  - `boot_id`: 이 코어(Edge 프로세스) 인스턴스 식별. 승인 요청이 다른 부팅을 겨냥하면 거부(BOOT_MISMATCH).
 *  - `fault_epoch`: **정지 이벤트마다 증가**(TIMEOUT_STOPPED 진입, FAULT_LATCHED 진입, 로컬 reset). 승인은 요청 시점의 fault_epoch에
 *    묶이며, 증가하면 자동으로 소멸한다. 늦게 도착한 옛 승인은 STALE_FAULT_EPOCH로 거부된다(만료된 권한의 부활 금지).
 *  - `issuer_id`(승인 출처): Config::approval_issuers에 등록된 주체만 승인할 수 있다(비어 있으면 모두 거부). 인증된 **통신 주체**(Central 링크)와
 *    실제 주행 승인 **권한**(Mission Admission)을 구분하기 위한 필드이며, 서명 없는 라벨이라 인증은 아니다(R-8 한계).
 *  - `approval_epoch`: 승인 발급자(Mission Admission)가 올리는 단조 증가 번호. 수락된 최댓값보다 크지 않으면 APPROVAL_REPLAY로 거부.
 *  - 승인은 유효기간(valid_ms, 상한 max_approval_ns)이 있다. 갱신하지 않으면 코어가 단조 시계로 소멸시키고 주행 중이면 0으로 정지한다.
 *  - 새 세션을 열면(open_session 수락) 승인도 지운다. **통신이 복구되어 새 세션이 생겨도 자동으로 움직이지 않는다.**
 * 한계: 승인 요청의 **발급자 인증은 코어가 하지 않는다**(서비스에 접근 가능한 프로세스는 누구나 호출 가능). 접근 제어는 로컬 ROS 그래프·경계 allowlist 몫이다.
 *
 * ## 이 계층이 보장하지 않는 것
 * - 이 노드 프로세스가 죽거나 멈추면 0을 낼 수도 없다 → 그 뒤의 기존 Motion Watchdog·Safety Gate의 입력 타임아웃과
 *   STM32 명령 타임아웃(기록상 무부하 약 0.37 s, 실차 지면 정지거리 미측정)이 담당한다. 계층을 중복으로 둔 이유다.
 * - ROS 그래프의 노드 이름 기반 writer 검사는 인증이 아니다(이름 사칭 가능). 접근 제어는 경계 브리지 allowlist·SROS2 몫이다.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace limo_dist_edge
{

/// 게이트 상태. 숫자 값은 EdgeHeartbeat.state로 그대로 나간다(인터페이스 안정성을 위해 값을 바꾸지 말 것).
enum class State : uint8_t
{
  BOOT_STOPPED = 0,
  SESSION_PENDING = 1,
  ARMED = 2,
  DRIVING = 3,
  TIMEOUT_STOPPED = 4,
  FAULT_LATCHED = 5,
};

const char * to_string(State s);

/// 6축 속도. LIMO 차동 구동에서 의미 있는 것은 vx[m/s]와 wz[rad/s]뿐이고, 나머지 4축은 0이어야 한다.
struct Twist6
{
  double vx{0}, vy{0}, vz{0}, wx{0}, wy{0}, wz{0};
};

/// 노트북이 보낸 명령 봉투(ROS 메시지 CmdEnvelope에서 필요한 필드만 옮긴 값 타입 — 코어를 ROS와 분리해 단위 시험 가능하게).
struct Envelope
{
  uint64_t session_id{0};
  uint32_t generation{0};
  uint64_t seq{0};
  uint64_t echo_token{0};
  uint64_t nonce{0};
  uint32_t ttl_ms{0};
  Twist6 twist{};
};

/// 설정값. 시간은 모두 나노초 [ns], LIMO 로컬 단조 시계 기준.
struct Config
{
  int64_t cmd_timeout_ns{250'000'000};   ///< 명령 하나가 유효한 최대 시간(ttl 상한). 지나면 0 출력
  int64_t max_ttl_ns{300'000'000};       ///< 송신자가 요구할 수 있는 ttl 상한
  int64_t max_cmd_age_ns{400'000'000};   ///< 에코 토큰 기준 명령 나이 상한(왕복 지연 포함)
  int64_t latch_after_ns{2'000'000'000}; ///< TIMEOUT_STOPPED가 이만큼 지속되면 연결 상실로 보고 래치
  double max_vx{0.15};   ///< 전진 상한 [m/s] (기존 slow 프로파일 0.15 m/s와 같게 시작)
  double min_vx{0.0};    ///< 후진 하한 [m/s]. 기존 Safety Gate가 후진을 막으므로 기본 0(후진 금지)
  double max_wz{0.5};    ///< 회전 상한 [rad/s] (기존 Gate max_abs_wz 0.5와 같게)
  double max_ax{0.5};    ///< 가속 한계 [m/s²]: 속도 크기가 "커지는" 방향만 제한, 감속·정지는 즉시
  double max_aw{1.5};    ///< 각가속 한계 [rad/s²]
  std::size_t token_window{256};  ///< 기억하는 최근 토큰 수 (20 Hz면 약 12.8 s)
  /// 정지(TIMEOUT) 뒤 재개 정책. false(기본): **새 세션(OpenSession)이 있어야만** 다시 주행 — "0 명령을 받았다"는 사실만으로
  /// 이전 임무가 자동 재개되지 않게 한다. 새 세션을 열지 말지는 Central 임무 계층(운영자·Mission Admission)이 결정한다.
  /// true: 정지 이후 토큰을 실은 0 속도 명령으로 같은 세션 재무장(실험용, 짧은 끊김이 잦은 환경 비교용).
  bool allow_zero_rearm{false};
  int64_t arm_idle_timeout_ns{2'000'000'000};   ///< ARMED에서 유효 명령이 이만큼 없으면 TIMEOUT_STOPPED(Central이 무장 직후 사라진 경우의 교착 방지)
  int64_t pending_timeout_ns{2'000'000'000};    ///< SESSION_PENDING(무장 전)이 이만큼 지속되면 세션 폐기 → BOOT_STOPPED(Grant 유실 복구)
  int64_t max_approval_ns{30'000'000'000};      ///< 승인 한 번의 최대 유효기간(요청이 더 길어도 이 값으로 자른다)
  /// 주행 승인을 발급할 수 있는 주체(승인 출처) 목록. **비어 있으면 아무도 승인할 수 없다(fail-closed)**. 통신 주체(Central 링크 등)와
  /// 승인 권한은 별개다: 링크가 인증된 상대여도 여기에 없으면 승인할 수 없다. 이 목록은 "출처 라벨" 검사일 뿐 암호학적 인증이 아니다
  /// (요청에 서명이 없다) — 라벨을 위조할 수 있는 프로세스는 막지 못한다. 서명·접근 제어는 R-8로 남아 있다.
  std::vector<uint64_t> approval_issuers{};
  uint64_t boot_id{0};                          ///< 이 인스턴스 식별(노드가 부팅마다 난수로 채움; 0이면 "미지정")
};

/// 마지막 정지의 원인 분류(heartbeat로 나가며 Central의 자동 세션 재개 판단에 쓰인다). 승인 소멸 여부와는 무관 — 모든 정지가 승인을 지운다.
enum class StopCause : uint8_t
{
  NONE = 0,    ///< 정지 상태가 아님
  COMMS = 1,   ///< 통신: 명령이 제때 오지 않음(CMD_TIMEOUT, ARMED_IDLE_TIMEOUT, LINK_LOST)
  SAFETY = 2,  ///< 안전: 로컬 입력 정지, 외부 writer 충돌, 비정상 값, 주입된 고장 등
};

/// 승인 요청 결과.
struct ApproveResult
{
  bool accepted{false};
  std::string reason;
};

/// 명령 하나에 대한 판정.
struct Decision
{
  bool accepted{false};
  std::string reason;  ///< 거부·전이 사유 코드 (예: STALE_SEQ, STALE_TOKEN, OLD_SESSION)
};

/// CloseSession 결과(후보 2026-11-29). accepted=true면 그 세션은 닫혔거나 이미 닫혀 있다.
struct CloseResult
{
  bool accepted{false};
  std::string reason;
};

/// OpenSession 결과.
struct OpenResult
{
  bool accepted{false};
  uint32_t generation{0};
  uint64_t nonce{0};
  std::string reason;
};

/**
 * @brief 명령 게이트 상태기계.
 *
 * 스레드 안전하지 않다: ROS 노드에서는 단일 스레드 executor(또는 하나의 mutex)로만 호출한다.
 * 시간은 항상 호출자가 `now_ns`로 넘긴다 — 실제 시계 대신 가짜 시간을 넣어 결정적으로 시험하기 위함이다.
 * 동적 할당은 토큰 deque(크기 상한 token_window)와 reason 문자열뿐이다.
 */
class EdgeGateCore
{
public:
  explicit EdgeGateCore(const Config & cfg);

  /// heartbeat용 새 토큰을 발급하고 송신 시각을 기억한다. 카운터는 1부터 시작(0 = "토큰 없음").
  uint64_t issue_token(int64_t now_ns);

  /// 새 제어 세션을 연다. nonce는 호출자가 난수로 만든다(코어를 결정적으로 유지).
  OpenResult open_session(uint64_t session_id, uint64_t nonce, int64_t now_ns);

  /// 명령을 판정한다. 수락돼도 실제 출력은 output()의 가속 제한을 거친다.
  Decision on_command(const Envelope & env, int64_t now_ns);

  /// 주기적으로 호출: 만료·연결 상실 전이를 처리하고 지금 내보낼 (vx, wz)를 돌려준다.
  std::pair<double, double> output(int64_t now_ns);

  /// [후보 2026-11-29] 정상 세션 종료(정지 방향 전용). boot_id·session_id·generation이 지금 세션과 모두 같을 때만 닫는다.
  /// 닫으면 즉시 0 출력·승인 소멸·fault_epoch 증가 후 BOOT_STOPPED. **래치하지 않는다.** FAULT_LATCHED·TIMEOUT_STOPPED는 닫지 않는다
  /// (고장 래치와 연결 상실 래치를 이 요청으로 피하거나 풀 수 없다). 같은 세션의 중복 요청은 상태를 바꾸지 않고 ALREADY_CLOSED.
  CloseResult close_session(uint64_t boot_id, uint64_t session_id, uint32_t generation, int64_t now_ns);

  /// 외부에서 감지한 고장(예: 출력 토픽에 다른 writer 존재)으로 즉시 래치.
  void fault(const std::string & reason);

  /// LIMO 로컬 필수 입력(예: /scan, /odom)의 신선도. false가 되면 새 명령을 거부하고 주행 중이면 즉시 정지한다.
  /// (Central이 오래된 센서로 계산한 명령을 보내더라도, 로봇 쪽 센서가 멈췄다면 Edge가 막는다.)
  void set_local_inputs(bool ok, const std::string & reason);

  /// 로컬 운영자 reset: FAULT_LATCHED → BOOT_STOPPED. 세션은 폐기되므로 노트북은 새 세션을 열어야 한다. fault_epoch가 증가한다.
  bool reset_latch(std::string * why);

  /// 시간 경과에 따른 전이만 처리한다(멱등). 상태를 읽기 전에(heartbeat·상태 보고) 호출해 낡은 상태를 보고하지 않게 한다.
  void poll(int64_t now_ns);

  /// 주행 승인. issuer_id가 Config::approval_issuers에 있고 boot_id·fault_epoch가 현재와 같고 approval_epoch가 지금까지 수락한 최댓값보다 클 때만 수락한다.
  /// valid_ns는 이 시각부터의 유효기간(상한 max_approval_ns). 같은 approval_epoch의 재전송은 연장 없이 ALREADY_APPROVED로 응답한다.
  ApproveResult approve_drive(
    uint64_t issuer_id, uint64_t boot_id, uint32_t fault_epoch, uint64_t approval_epoch, int64_t valid_ns, int64_t now_ns);

  /// 승인 즉시 철회. 주행 중이면 0 출력으로 ARMED로 내려온다(세션은 유지). 승인이 없었으면 false.
  bool revoke_drive(int64_t now_ns);

  State state() const {return state_;}
  const std::string & last_reason() const {return last_reason_;}
  uint32_t generation() const {return generation_;}
  uint64_t session_id() const {return session_id_;}
  uint64_t last_token() const {return next_token_ - 1;}
  uint64_t boot_id() const {return cfg_.boot_id;}
  uint32_t fault_epoch() const {return fault_epoch_;}
  bool approved() const {return approved_;}
  uint64_t approval_epoch() const {return approval_epoch_;}
  /// 마지막으로 수락된 승인의 출처(승인 소멸 뒤에도 감사 기록용으로 유지).
  uint64_t approval_issuer() const {return approval_issuer_;}
  StopCause cause() const {return cause_;}

private:
  Decision reject(const std::string & why);
  /// 시간 경과 전이의 단일 지점. 모든 공개 진입점이 시작할 때 호출한다.
  void advance(int64_t now_ns);
  /// 정지 상태로 진입: 목표·출력·승인을 지우고 fault_epoch를 올린다. at_ns는 "실제로 정지가 된 시각"(감지 시각이 아님).
  void enter_stop(State s, const std::string & reason, StopCause c, int64_t at_ns);
  void clear_approval();
  bool token_age(uint64_t token, int64_t now_ns, int64_t * age_ns) const;
  static bool finite_twist(const Twist6 & t);
  static bool is_zero(const Twist6 & t);

  Config cfg_;
  State state_{State::BOOT_STOPPED};
  std::string last_reason_{"BOOT"};
  uint32_t generation_{0};
  uint64_t session_id_{0};
  uint64_t pending_nonce_{0};
  uint64_t last_seq_{0};
  uint64_t next_token_{1};
  std::deque<std::pair<uint64_t, int64_t>> tokens_;  ///< (token, 송신 시각 ns), 오래된 것부터
  double target_vx_{0}, target_wz_{0};   ///< 마지막으로 수락한 목표 속도
  double out_vx_{0}, out_wz_{0};         ///< 가속 제한을 거친 실제 출력
  int64_t deadline_ns_{0};               ///< 목표 속도 유효기간 끝
  int64_t stopped_at_ns_{0};             ///< TIMEOUT_STOPPED 진입 시각
  int64_t last_output_ns_{-1};
  int64_t clock_ns_{0};                  ///< 지금까지 본 가장 늦은 시각(시각이 거꾸로 오면 이 값을 쓴다)
  bool has_clock_{false};
  int64_t last_valid_ns_{0};             ///< 마지막으로 수락한 명령(0 속도 포함) 시각 — ARMED 유휴 판정
  uint32_t fault_epoch_{1};              ///< 정지 이벤트마다 증가(1부터 — 0은 "없음"으로 남긴다)
  bool approved_{false};
  uint64_t approval_issuer_{0};
  int64_t token_issued_ns_{0};           ///< 마지막으로 수락한 명령이 에코한 토큰의 발급 시각 — 허용 시간 예산의 기준점
  uint64_t approval_epoch_{0};           ///< 지금까지 수락한 가장 큰 승인 번호(소멸·철회 뒤에도 유지 → 재사용 금지)
  int64_t approval_deadline_ns_{0};
  StopCause cause_{StopCause::NONE};
  int64_t session_opened_ns_{0};         ///< 현재 세션을 연 시각: 그 이전에 발급된 토큰은 이 세션 명령에 쓸 수 없다
  bool inputs_ok_{true};
  std::string inputs_reason_;
  uint64_t closed_session_id_{0};        ///< 마지막으로 정상 종료한 세션(중복 종료 요청의 멱등 응답용, 0 = 없음)
  uint32_t closed_generation_{0};
};

}  // namespace limo_dist_edge
