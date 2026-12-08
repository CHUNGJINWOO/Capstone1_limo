// EdgeGateCore 안전 계약 시험 (2026-11-26): 주행 승인·fault epoch·시간 경계·호출 순서 독립성.
//
// 두 종류로 나눈다.
//  (1) 시나리오 시험: 계약의 각 문장을 하나씩 확인한다(왜 막아야 하는지를 시험 이름에 적었다).
//  (2) 속성(property) 시험: 무작위 사건열(고정 시드, 결정적)을 코어에 넣고 **어떤 순서로 들어와도 깨지면 안 되는 불변식**을 매 단계 확인한다.
// 시간은 전부 가상 단조 시각(ns)이라 실제 대기가 없다.
#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <vector>

#include "limo_dist_edge/edge_gate_core.hpp"

using namespace limo_dist_edge;  // NOLINT: 시험 파일 한정

namespace
{
constexpr int64_t MS = 1'000'000;
constexpr uint64_t BOOT = 0xB007;
constexpr uint64_t ISS = 77;  // 등록된 승인 출처(Mission Admission 역할)

Config cfg()
{
  Config c;
  c.boot_id = BOOT;
  c.approval_issuers = {ISS};
  return c;
}

struct Fx
{
  explicit Fx(Config c = cfg()) : g(c) {}
  EdgeGateCore g;
  uint64_t seq{0}, sid{100}, ap{0};
  uint32_t gen{0};
  uint64_t nonce{777};

  Envelope env(double vx, uint64_t token, uint32_t ttl = 200)
  {
    Envelope e;
    e.session_id = sid; e.generation = gen; e.seq = ++seq; e.echo_token = token; e.ttl_ms = ttl;
    e.twist.vx = vx;
    return e;
  }
  // 새 세션 열고 무장(승인은 하지 않음). 반환: 무장 성공 여부
  bool open_and_arm(int64_t t)
  {
    ++sid;
    seq = 0;
    nonce += 1;
    const auto r = g.open_session(sid, nonce, t);
    if (!r.accepted) {return false;}
    gen = r.generation;
    Envelope e = env(0, g.issue_token(t), 200);
    e.nonce = r.nonce;
    return g.on_command(e, t).accepted;
  }
  ApproveResult approve(int64_t t, int64_t valid_ms = 5000)
  {
    return g.approve_drive(ISS, BOOT, g.fault_epoch(), ++ap, valid_ms * MS, t);
  }
  Decision cmd(int64_t t, double vx, uint32_t ttl = 200)
  {
    return g.on_command(env(vx, g.issue_token(t - 1 > 0 ? t - 1 : t), ttl), t);
  }
};
}  // namespace

// ------------------------------------------------------------------ 승인

TEST(Approval, NonzeroNeedsApprovalZeroDoesNot)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  EXPECT_EQ(f.cmd(20 * MS, 0.1).reason, "NOT_APPROVED");
  EXPECT_TRUE(f.cmd(30 * MS, 0.0).accepted) << "정지 명령은 승인 없이도 항상 받는다";
  EXPECT_EQ(f.g.output(40 * MS).first, 0.0);
  ASSERT_TRUE(f.approve(50 * MS).accepted);
  EXPECT_TRUE(f.cmd(60 * MS, 0.1).accepted);
}

TEST(Approval, BootMismatchRejected)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT + 1, f.g.fault_epoch(), 1, 1000 * MS, 20 * MS).reason, "BOOT_MISMATCH");
}

TEST(Approval, NoApprovalWithoutSessionOrWhileLatched)
{
  Fx f;
  EXPECT_EQ(f.approve(1 * MS).reason, "NO_ACTIVE_SESSION");
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  f.g.fault("X");
  EXPECT_EQ(f.approve(20 * MS).reason, "LATCHED");
}

// 정지 이벤트마다 fault_epoch가 오르고 승인이 지워진다 → 정지 전에 만든 승인(요청)은 정지 뒤에 도착해도 거부된다.
TEST(Approval, StopRaisesFaultEpochAndKillsEarlierApproval)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  const uint32_t old_epoch = f.g.fault_epoch();
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  ASSERT_TRUE(f.cmd(30 * MS, 0.1).accepted);
  // 명령이 끊겨 만료
  (void)f.g.output(500 * MS);
  EXPECT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
  EXPECT_GT(f.g.fault_epoch(), old_epoch);
  EXPECT_FALSE(f.g.approved());
  // 정지 전 fault_epoch로 만든 승인(네트워크에 갇혔다 늦게 도착)
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT, old_epoch, 99, 1000 * MS, 510 * MS).reason, "NO_ACTIVE_SESSION");
}

TEST(Approval, StaleFaultEpochRejectedInActiveSession)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  const uint32_t e = f.g.fault_epoch();
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT, e - 1, 5, 1000 * MS, 20 * MS).reason, "STALE_FAULT_EPOCH");
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT, e + 1, 5, 1000 * MS, 20 * MS).reason, "STALE_FAULT_EPOCH");
}

TEST(Approval, ReplayAndReuseOfExpiredAuthorityForbidden)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.g.approve_drive(ISS, BOOT, f.g.fault_epoch(), 7, 100 * MS, 20 * MS).accepted);  // 120 ms에 만료
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT, f.g.fault_epoch(), 7, 100 * MS, 30 * MS).reason, "ALREADY_APPROVED");  // 재전송은 연장 안 함
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT, f.g.fault_epoch(), 6, 100 * MS, 30 * MS).reason, "APPROVAL_REPLAY");
  f.g.poll(200 * MS);
  EXPECT_FALSE(f.g.approved()) << "유효기간이 지나면 코어가 스스로 거둔다";
  // 만료된 번호 7을 다시 쓰는 요청 → 거부(만료된 권한의 부활 금지). 더 큰 번호만 새 권한.
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT, f.g.fault_epoch(), 7, 100 * MS, 210 * MS).reason, "APPROVAL_REPLAY");
  EXPECT_TRUE(f.g.approve_drive(ISS, BOOT, f.g.fault_epoch(), 8, 100 * MS, 210 * MS).accepted);
}

TEST(Approval, ExpiryWhileDrivingStopsOutputAndKeepsSession)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.g.approve_drive(ISS, BOOT, f.g.fault_epoch(), 1, 100 * MS, 20 * MS).accepted);  // 120 ms에 만료
  ASSERT_TRUE(f.cmd(30 * MS, 0.1, 250).accepted);
  (void)f.g.output(60 * MS);
  EXPECT_GT(f.g.output(100 * MS).first, 0.0);
  EXPECT_EQ(f.g.output(120 * MS).first, 0.0) << "승인 만료 경계(>=)에서 출력 0";
  EXPECT_EQ(f.g.state(), State::ARMED);
  EXPECT_EQ(f.cmd(130 * MS, 0.1).reason, "NOT_APPROVED");
}

// 승인 철회와 명령 수신의 경합: 어느 쪽이 먼저든 철회 이후 출력은 0이고 철회 이후 비영 명령은 수락되지 않는다.
TEST(Approval, RevokeVsCommandRaceBothOrders)
{
  for (int order = 0; order < 2; ++order) {
    Fx f;
    ASSERT_TRUE(f.open_and_arm(10 * MS));
    ASSERT_TRUE(f.approve(20 * MS).accepted);
    ASSERT_TRUE(f.cmd(30 * MS, 0.1).accepted);
    if (order == 0) {
      EXPECT_TRUE(f.g.revoke_drive(100 * MS));
      EXPECT_EQ(f.cmd(100 * MS, 0.1).reason, "NOT_APPROVED");  // 철회 뒤 도착한 명령
    } else {
      EXPECT_TRUE(f.cmd(100 * MS, 0.1).accepted);              // 명령이 먼저 처리됨(그 순간엔 유효)
      EXPECT_TRUE(f.g.revoke_drive(100 * MS));
    }
    EXPECT_EQ(f.g.output(100 * MS).first, 0.0) << "order " << order;
    EXPECT_EQ(f.g.output(110 * MS).first, 0.0) << "order " << order;
    EXPECT_FALSE(f.g.approved());
  }
}

// 통신이 복구되어 새 세션이 열려도 자동으로 움직이지 않는다(자동 재무장은 세션·0 속도 무장까지만).
TEST(Approval, NewSessionAfterCommsLossDoesNotInheritApproval)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  ASSERT_TRUE(f.cmd(30 * MS, 0.1).accepted);
  (void)f.g.output(600 * MS);  // 통신 단절 → CMD_TIMEOUT
  ASSERT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
  EXPECT_EQ(f.g.cause(), StopCause::COMMS);
  ASSERT_TRUE(f.open_and_arm(700 * MS)) << "세션 재개설과 0 속도 무장은 자동으로 가능";
  EXPECT_EQ(f.cmd(710 * MS, 0.1).reason, "NOT_APPROVED") << "그러나 비영 속도는 새 승인 전에는 불가";
  ASSERT_TRUE(f.approve(720 * MS).accepted);
  EXPECT_TRUE(f.cmd(730 * MS, 0.1).accepted);
}

TEST(Approval, ResetLatchInvalidatesPreResetApproval)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  f.g.fault("INJECTED");
  const uint32_t before = f.g.fault_epoch();
  std::string why;
  ASSERT_TRUE(f.g.reset_latch(&why));
  EXPECT_GT(f.g.fault_epoch(), before);
  ASSERT_TRUE(f.open_and_arm(100 * MS));
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT, before, 50, 1000 * MS, 110 * MS).reason, "STALE_FAULT_EPOCH");
  EXPECT_TRUE(f.approve(120 * MS).accepted);
}

// ------------------------------------------------------------------ 승인 출처 · 일시적 통신 손실 · 신선도 예산 (2026-11-26 추가 결정)

// 인증된 통신 주체(Central 링크)와 실제 주행 승인 권한을 구분한다: 등록된 승인 출처만 승인할 수 있다.
TEST(Issuer, UnregisteredIssuerCannotApproveEvenWithCorrectBootAndEpoch)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  const auto r = f.g.approve_drive(ISS + 1, BOOT, f.g.fault_epoch(), 1, 1000 * MS, 20 * MS);
  EXPECT_FALSE(r.accepted);
  EXPECT_EQ(r.reason, "ISSUER_NOT_ALLOWED");
  EXPECT_FALSE(f.g.approved());
  EXPECT_EQ(f.cmd(30 * MS, 0.1).reason, "NOT_APPROVED");
  // 거부된 요청은 승인 번호를 소모하지 않는다(정상 발급자의 같은 번호가 이어서 수락된다)
  EXPECT_TRUE(f.g.approve_drive(ISS, BOOT, f.g.fault_epoch(), 1, 1000 * MS, 40 * MS).accepted);
  EXPECT_EQ(f.g.approval_issuer(), ISS);
}

TEST(Issuer, EmptyAllowlistRejectsEveryone)
{
  Config c;
  c.boot_id = BOOT;  // approval_issuers 비어 있음
  Fx f(c);
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  EXPECT_EQ(f.g.approve_drive(0, BOOT, f.g.fault_epoch(), 1, 1000 * MS, 20 * MS).reason, "ISSUER_NOT_ALLOWED");
  EXPECT_EQ(f.g.approve_drive(ISS, BOOT, f.g.fault_epoch(), 1, 1000 * MS, 20 * MS).reason, "ISSUER_NOT_ALLOWED");
}

TEST(Issuer, RevokeNeedsNoIssuerBecauseStoppingIsAlwaysSafe)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  EXPECT_TRUE(f.g.revoke_drive(30 * MS));
}

// 일시적 통신 손실: 명령 유효기간 안에 끝나면 정지 이벤트가 없으므로 같은 세션·같은 승인이 이어진다(재승인·새 세션 불필요).
// 유효기간을 넘기면 정지 → 승인 소멸(통신이 복구되어도 자동 재개 없음).
TEST(RideThrough, GapWithinCommandValidityKeepsSessionAndApproval)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  ASSERT_TRUE(f.cmd(100 * MS, 0.1).accepted);
  const uint32_t epoch = f.g.fault_epoch();
  // 150 ms 동안 명령이 없다가(유효기간 200 ms 안) 재개
  EXPECT_TRUE(f.cmd(250 * MS, 0.1).accepted);
  EXPECT_EQ(f.g.state(), State::DRIVING);
  EXPECT_TRUE(f.g.approved());
  EXPECT_EQ(f.g.fault_epoch(), epoch) << "정지 이벤트가 없었으므로 정지 세대가 그대로여야 한다";
}

TEST(RideThrough, GapBeyondValidityStopsAndInvalidatesAuthority)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  ASSERT_TRUE(f.cmd(100 * MS, 0.1).accepted);
  EXPECT_EQ(f.cmd(100 * MS + 260 * MS, 0.1).reason, "NEW_SESSION_REQUIRED");  // 유효기간(200 ms) 초과
  EXPECT_FALSE(f.g.approved());
}

// 신선도 예산: 토큰 나이와 TTL이 겹쳐 허용 시간이 늘어나지 않는다(토큰 발급 후 max_cmd_age=400 ms가 절대 상한).
TEST(FreshnessBudget, OldTokenPlusTtlCannotExceedTokenBudget)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  const int64_t t_tok = 500 * MS;
  const uint64_t tok = f.g.issue_token(t_tok);
  // 토큰 나이 399 ms에 도착한 명령(TTL 250): 이전 동작이면 토큰 발급 후 649 ms까지 출력
  Envelope e = f.env(0.1, tok, 250);
  ASSERT_TRUE(f.g.on_command(e, t_tok + 399 * MS).accepted);
  EXPECT_EQ(f.g.output(t_tok + 399 * MS + 1).first >= 0.0, true);
  EXPECT_EQ(f.g.output(t_tok + 400 * MS).first, 0.0) << "토큰 발급 후 400 ms에는 출력이 0이어야 한다";
  EXPECT_NE(f.g.state(), State::DRIVING);
}

TEST(FreshnessBudget, TokenAgeEqualToLimitIsRejectedAndFreshTokenKeepsFullTtl)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  const int64_t t_tok = 500 * MS;
  const uint64_t tok = f.g.issue_token(t_tok);
  EXPECT_EQ(f.g.on_command(f.env(0.1, tok, 250), t_tok + 400 * MS).reason, "STALE_TOKEN") << "반열린 구간: 정확히 한도에서 거부";
  // 신선한 토큰(나이 10 ms)은 TTL을 온전히 쓴다: 수락 + 250 ms에 만료(예산이 정상 주행을 깎지 않는다)
  const uint64_t tok2 = f.g.issue_token(t_tok + 600 * MS);
  ASSERT_TRUE(f.g.on_command(f.env(0.1, tok2, 250), t_tok + 610 * MS).accepted);
  f.g.poll(t_tok + 610 * MS + 249 * MS);
  EXPECT_EQ(f.g.state(), State::DRIVING);
  f.g.poll(t_tok + 610 * MS + 250 * MS);
  EXPECT_NE(f.g.state(), State::DRIVING);
}

// ------------------------------------------------------------------ 세션 수명 (R-2, R-12)

TEST(Session, ArmedIdleExpiresThenNewSessionCanOpen)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  EXPECT_FALSE(f.g.open_session(999, 5, 1000 * MS).accepted) << "무장 직후(1 s)에는 아직 활성 세션이 있다";
  const auto r = f.g.open_session(999, 5, 2100 * MS);  // 마지막 유효 명령 10 ms + 2 s 뒤
  EXPECT_TRUE(r.accepted) << r.reason << " (이전에는 SESSION_ACTIVE로 영구히 막혔다)";
  EXPECT_EQ(f.g.cause(), StopCause::NONE);
}

TEST(Session, ArmedIdleWithoutNewSessionEventuallyLatches)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  f.g.poll(10 * MS + 2000 * MS + 2000 * MS + 1);
  EXPECT_EQ(f.g.state(), State::FAULT_LATCHED);
  EXPECT_EQ(f.g.last_reason(), "LINK_LOST");
}

TEST(Session, PendingGrantLossIsIdempotentThenExpires)
{
  Fx f;
  const auto a = f.g.open_session(500, 11, 10 * MS);
  ASSERT_TRUE(a.accepted);
  const auto b = f.g.open_session(500, 22, 100 * MS);  // Grant를 못 받은 Central의 재전송
  EXPECT_TRUE(b.accepted);
  EXPECT_EQ(b.generation, a.generation) << "새 세대를 만들지 않는다";
  EXPECT_EQ(b.nonce, a.nonce) << "처음 발급한 nonce를 그대로 돌려준다";
  f.g.poll(10 * MS + 2000 * MS);
  EXPECT_EQ(f.g.state(), State::BOOT_STOPPED);
  EXPECT_EQ(f.g.last_reason(), "PENDING_TIMEOUT");
  EXPECT_TRUE(f.g.open_session(500, 33, 2100 * MS).accepted) << "한 번도 무장하지 못한 세션 ID는 다시 쓸 수 있다";
}

TEST(Session, OldSessionAndGenerationNeverRevive)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  const uint64_t old_sid = f.sid;
  const uint32_t old_gen = f.gen;
  ASSERT_TRUE(f.cmd(30 * MS, 0.1).accepted);
  (void)f.g.output(600 * MS);  // 명령 시한 초과 → TIMEOUT_STOPPED(새 세션을 열 수 있는 상태)
  ASSERT_TRUE(f.open_and_arm(700 * MS));
  ASSERT_TRUE(f.approve(710 * MS).accepted);
  Envelope e = f.env(0.1, f.g.issue_token(719 * MS));
  e.session_id = old_sid;
  e.generation = old_gen;
  EXPECT_EQ(f.g.on_command(e, 720 * MS).reason, "OLD_SESSION");
}

// ------------------------------------------------------------------ 시간

TEST(Time, BackwardsClockIsIgnoredAndCannotReviveExpiredAuthority)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  ASSERT_TRUE(f.cmd(30 * MS, 0.1).accepted);
  (void)f.g.output(500 * MS);  // 만료
  ASSERT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
  f.g.poll(40 * MS);           // 시각이 과거로 돌아옴
  EXPECT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
  EXPECT_EQ(f.g.output(41 * MS).first, 0.0);
}

TEST(Time, LateCallbackDoesNotDelayLatch)
{
  // 래치 기준 시각은 감지 시각이 아니라 실제 만료 시각이다. 콜백이 10 s 늦어도 같은 상태가 되어야 한다.
  Fx a, b;
  for (Fx * f : {&a, &b}) {
    ASSERT_TRUE(f->open_and_arm(10 * MS));
    ASSERT_TRUE(f->approve(20 * MS).accepted);
    ASSERT_TRUE(f->cmd(30 * MS, 0.1).accepted);
  }
  a.g.poll(500 * MS);
  a.g.poll(5000 * MS);
  b.g.poll(5000 * MS);  // 중간 poll 없이 한 번에
  EXPECT_EQ(a.g.state(), State::FAULT_LATCHED);
  EXPECT_EQ(b.g.state(), State::FAULT_LATCHED);
  EXPECT_EQ(a.g.last_reason(), b.g.last_reason());
}

// ------------------------------------------------------------------ 속성 시험

namespace
{
enum Op {OPEN, CMD, APPROVE, REVOKE, INPUTS, RESET, FAULT, POLL, OP_COUNT};

struct Event
{
  int64_t t;
  Op op;
  double vx;
  bool flag;
  bool out_first;  // 같은 시각의 output()을 이 연산 앞에 둘지 뒤에 둘지(호출 순서 변경)
};

std::vector<Event> make_events(uint64_t seed, int n)
{
  std::mt19937_64 rng(seed);
  std::vector<Event> v;
  int64_t t = 1000 * MS;
  for (int i = 0; i < n; ++i) {
    // 간격: 대부분 짧고(수 ms~수십 ms), 가끔 유효기간·래치 경계 근처, 가끔 아주 길다
    const int r = static_cast<int>(rng() % 100);
    t += r < 70 ? static_cast<int64_t>(rng() % 30) * MS : r < 90 ? (240 + static_cast<int64_t>(rng() % 20)) * MS
                                                              : static_cast<int64_t>(rng() % 5000) * MS;
    Op op = static_cast<Op>(rng() % OP_COUNT);
    if (op == CMD || op == POLL) {op = (rng() % 3 == 0) ? op : CMD;}  // 명령을 더 자주
    v.push_back({t, op, (rng() % 2) ? 0.1 : 0.0, (rng() % 4) != 0, (rng() % 2) == 0});
  }
  return v;
}

struct Sim
{
  Fx f;
  int64_t last_t{0};
  bool had_approval_since_stop{false};
  uint32_t seen_epoch{1};
  uint64_t seen_gen{0}, seen_ap{0};

  // output() 호출 직후의 코어 상태(불변식 I1은 "출력을 낸 그 순간"의 상태로 검사해야 한다 — 같은 시각의 연산이 뒤에 상태를 바꿀 수 있다)
  bool out_nonzero{false};
  State state_at_out{State::BOOT_STOPPED};
  bool approved_at_out{false};

  // 한 사건 적용. 반환: (수락 여부, 출력이 비영인가)
  std::pair<bool, bool> apply(const Event & e, bool out_before)
  {
    bool ok = false;
    auto out = [&]() {
        const auto o = f.g.output(e.t);
        out_nonzero = o.first != 0.0 || o.second != 0.0;
        state_at_out = f.g.state();
        approved_at_out = f.g.approved();
        return out_nonzero;
      };
    bool nz = false;
    if (out_before) {nz = out();}
    switch (e.op) {
      case OPEN: ok = f.open_and_arm(e.t); break;
      case CMD: ok = f.cmd(e.t, e.vx).accepted; break;
      case APPROVE: ok = f.approve(e.t, e.flag ? 5000 : 300).accepted; break;
      case REVOKE: ok = f.g.revoke_drive(e.t); break;
      case INPUTS: f.g.set_local_inputs(e.flag, "LOCAL_INPUT_STALE"); ok = true; break;
      case RESET: {std::string w; ok = f.g.reset_latch(&w); break;}
      case FAULT: if (!e.flag) {f.g.fault("INJ"); ok = true;} break;
      case POLL: f.g.poll(e.t); ok = true; break;
      default: break;
    }
    if (!out_before) {nz = out();}
    return {ok, nz};
  }
};
}  // namespace

// 불변식: 어떤 사건열·어떤 호출 순서에서도
//  I1 비영 출력 ⇒ DRIVING이고 승인 중
//  I2 fault_epoch·generation·approval_epoch는 줄어들지 않는다
//  I3 정지 이벤트(fault_epoch 증가) 뒤에는 새 approve_drive 수락 전까지 승인 없음
//  I4 비영 명령이 수락되면 그 시점에 승인 중이다
TEST(Property, InvariantsHoldOnRandomSchedules)
{
  for (uint64_t seed = 1; seed <= 40; ++seed) {
    Sim s;
    int64_t prev_t = 0;
    for (const auto & ev : make_events(seed, 3000)) {
      ASSERT_GE(ev.t, prev_t);
      prev_t = ev.t;
      const uint32_t epoch_before = s.f.g.fault_epoch();
      const bool approved_before = s.f.g.approved();
      const auto [ok, nz] = s.apply(ev, ev.out_first);
      const auto & g = s.f.g;
      if (nz) {
        ASSERT_EQ(s.state_at_out, State::DRIVING) << "seed " << seed << " I1";
        ASSERT_TRUE(s.approved_at_out) << "seed " << seed << " I1";
      }
      ASSERT_GE(g.fault_epoch(), s.seen_epoch) << "seed " << seed << " I2";
      ASSERT_GE(g.generation(), s.seen_gen);
      ASSERT_GE(g.approval_epoch(), s.seen_ap);
      s.seen_epoch = g.fault_epoch(); s.seen_gen = g.generation(); s.seen_ap = g.approval_epoch();
      if (g.fault_epoch() > epoch_before && ev.op != APPROVE) {
        ASSERT_FALSE(g.approved() && approved_before && ev.op != OPEN) << "seed " << seed << " I3";
      }
      if (ev.op == CMD && ok && ev.vx != 0.0) {
        ASSERT_TRUE(g.approved()) << "seed " << seed << " I4";
      }
    }
  }
}

// 호출 순서 독립성: 같은 사건열을 (output→연산) 과 (연산→output) 두 순서로 각각 적용해도 연산의 수락 결과와
// 시각 끝의 관측 가능한 상태(상태·fault_epoch·승인)가 같아야 한다.
TEST(Property, OutputBeforeOrAfterOperationGivesSameOutcome)
{
  for (uint64_t seed = 100; seed <= 130; ++seed) {
    Sim a, b;
    for (auto ev : make_events(seed, 2000)) {
      // 외부 사건(입력 정지·승인 철회·주입 고장·reset)은 같은 시각의 output()과 순서가 의미를 가진다(사건 전/후 관측).
      // 이 시험은 "시간 경과 전이"가 호출 순서와 무관한지를 보므로 시간 구동 연산만 비교한다.
      if (ev.op == INPUTS || ev.op == REVOKE || ev.op == FAULT || ev.op == RESET) {ev.op = POLL;}
      const auto ra = a.apply(ev, true);
      const auto rb = b.apply(ev, false);
      ASSERT_EQ(ra.first, rb.first) << "seed " << seed << " op " << ev.op << " t=" << ev.t;
      ASSERT_EQ(a.f.g.state(), b.f.g.state()) << "seed " << seed << " op " << ev.op;
      ASSERT_EQ(a.f.g.fault_epoch(), b.f.g.fault_epoch()) << "seed " << seed;
      ASSERT_EQ(a.f.g.approved(), b.f.g.approved()) << "seed " << seed;
    }
  }
}
