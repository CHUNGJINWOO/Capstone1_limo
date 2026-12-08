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
 *   DRIVING → (유효기간 만료) → TIMEOUT_STOPPED → (새 토큰을 실은 0속도 명령으로 재무장) → ARMED
 *   TIMEOUT_STOPPED → (latch_after 이상 지속 = 연결 상실) → FAULT_LATCHED → (로컬 reset) → BOOT_STOPPED → 새 세션 필요
 *   NaN/Inf, 외부 writer 충돌 → 즉시 FAULT_LATCHED
 * 시작·재시작 기본 상태는 BOOT_STOPPED(0 출력). 정지 후 "이전 명령"이 다시 실행되는 경로는 없다:
 * 만료된 목표는 0으로 지워지고, 재개하려면 정지 이후에 발급된 토큰을 가진 새 명령이 필요하다.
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
};

/// 명령 하나에 대한 판정.
struct Decision
{
  bool accepted{false};
  std::string reason;  ///< 거부·전이 사유 코드 (예: STALE_SEQ, STALE_TOKEN, OLD_SESSION)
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

  /// 외부에서 감지한 고장(예: 출력 토픽에 다른 writer 존재)으로 즉시 래치.
  void fault(const std::string & reason);

  /// 로컬 운영자 reset: FAULT_LATCHED → BOOT_STOPPED. 세션은 폐기되므로 노트북은 새 세션을 열어야 한다.
  bool reset_latch(std::string * why);

  State state() const {return state_;}
  const std::string & last_reason() const {return last_reason_;}
  uint32_t generation() const {return generation_;}
  uint64_t session_id() const {return session_id_;}
  uint64_t last_token() const {return next_token_ - 1;}

private:
  Decision reject(const std::string & why);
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
};

}  // namespace limo_dist_edge
