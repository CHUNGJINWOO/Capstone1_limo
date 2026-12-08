// [후보 2026-11-29 Claude-03] close_session(정상 세션 종료, 정지 방향 전용) 단위 시험. 가짜 시간(ns)을 직접 넣어 결정적으로 본다.
// 확인하는 계약:
//  - 결속: boot_id·session_id·generation이 모두 맞을 때만 닫는다. 오래된 종료 요청은 새 정상 세션을 닫지 못한다.
//  - 정지: 닫으면 즉시 0 출력, 승인 소멸, fault_epoch 증가. 래치하지 않는다(시간이 지나도 LINK_LOST 없음).
//  - 고장 래치·정지 상태는 닫지 않는다(래치를 풀거나 피하는 수단이 아니다). 중복 요청은 멱등.
//  - 자동 재무장·재승인 없음: 닫힌 세션의 nonce·명령·옛 승인은 모두 거부된다.
#include <gtest/gtest.h>

#include "limo_dist_edge/edge_gate_core.hpp"

using limo_dist_edge::Config;
using limo_dist_edge::EdgeGateCore;
using limo_dist_edge::Envelope;
using limo_dist_edge::State;

namespace
{
constexpr int64_t MS = 1'000'000;
constexpr uint64_t BOOT = 7;

struct Rig
{
  static Config cfg()
  {
    Config c;
    c.approval_issuers = {1};
    c.boot_id = BOOT;
    return c;
  }
  EdgeGateCore g{cfg()};
  int64_t t{1'000 * MS};
  uint64_t seq{0}, nonce{0}, approval{0};
  uint32_t gen{0};

  void step(int64_t ms) {t += ms * MS;}
  Envelope env(uint64_t sid, double vx)
  {
    Envelope e;
    e.session_id = sid; e.generation = gen; e.seq = ++seq; e.echo_token = g.issue_token(t); e.nonce = nonce; e.ttl_ms = 200;
    e.twist.vx = vx;
    return e;
  }
  void open(uint64_t sid)
  {
    const auto r = g.open_session(sid, 1000 + sid, t);
    ASSERT_TRUE(r.accepted) << r.reason;
    gen = r.generation; nonce = r.nonce; seq = 0;
  }
  void arm(uint64_t sid)
  {
    open(sid);
    step(20);
    const auto d = g.on_command(env(sid, 0.0), t);
    ASSERT_TRUE(d.accepted) << d.reason;
    ASSERT_EQ(g.state(), State::ARMED);
  }
  void drive(uint64_t sid)
  {
    arm(sid);
    const auto a = g.approve_drive(1, BOOT, g.fault_epoch(), ++approval, 20'000 * MS, t);
    ASSERT_TRUE(a.accepted) << a.reason;
    step(20);
    const auto d = g.on_command(env(sid, 0.1), t);
    ASSERT_TRUE(d.accepted) << d.reason;
    // 명령 유효기간(TTL 200 ms) 안에 계속 보내며 가속한다(b1 시험 결함: 명령 없이 200 ms를 흘려 정상적으로 시간초과 정지했다).
    for (int i = 0; i < 10; ++i) {
      step(20);
      const auto k = g.on_command(env(sid, 0.1), t);
      ASSERT_TRUE(k.accepted) << k.reason;
      g.output(t);
    }
    ASSERT_EQ(g.state(), State::DRIVING);
    ASSERT_GT(g.output(t).first, 0.0);
  }
  // 닫힌 뒤 충분히 오래 지나도 래치되지 않는지: 명령을 보내지 않고 10 s 동안 출력 주기를 돌린다.
  void idle_long()
  {
    for (int i = 0; i < 500; ++i) {
      step(20);
      const auto o = g.output(t);
      ASSERT_EQ(o.first, 0.0);
      ASSERT_EQ(o.second, 0.0);
    }
  }
};
}  // namespace

TEST(CloseSession, PendingSessionClosesWithoutLatch)
{
  Rig r;
  r.open(42);
  const uint32_t ep = r.g.fault_epoch();
  const auto c = r.g.close_session(BOOT, 42, r.gen, r.t);
  EXPECT_TRUE(c.accepted) << c.reason;
  EXPECT_EQ(c.reason, "SESSION_CLOSED");
  EXPECT_EQ(r.g.state(), State::BOOT_STOPPED);
  EXPECT_EQ(r.g.fault_epoch(), ep + 1);
  r.idle_long();
  EXPECT_EQ(r.g.state(), State::BOOT_STOPPED);
  EXPECT_EQ(r.g.last_reason(), "SESSION_CLOSED");
}

TEST(CloseSession, ArmedSessionClosesWithoutLinkLostLatch)
{
  Rig r;
  r.arm(42);
  const auto c = r.g.close_session(BOOT, 42, r.gen, r.t);
  ASSERT_TRUE(c.accepted) << c.reason;
  r.idle_long();                                   // 기존 동작이면 2 s 뒤 TIMEOUT_STOPPED, 4 s 뒤 FAULT_LATCHED(LINK_LOST)
  EXPECT_EQ(r.g.state(), State::BOOT_STOPPED);
  EXPECT_NE(r.g.last_reason(), "LINK_LOST");
}

TEST(CloseSession, WithoutCloseArmedIdleStillLatchesAsBefore)
{
  // 대조: 종료 요청 없이 송신만 멈추면 기존대로 래치된다(이 후보가 기존 시간초과·래치를 바꾸지 않았는지).
  Rig r;
  r.arm(42);
  for (int i = 0; i < 250; ++i) {r.step(20); r.g.output(r.t);}
  EXPECT_EQ(r.g.state(), State::FAULT_LATCHED);
  EXPECT_EQ(r.g.last_reason(), "LINK_LOST");
}

TEST(CloseSession, DrivingSessionStopsImmediatelyAndApprovalIsGone)
{
  Rig r;
  r.drive(42);
  const auto c = r.g.close_session(BOOT, 42, r.gen, r.t);
  ASSERT_TRUE(c.accepted) << c.reason;
  const auto o = r.g.output(r.t);                  // 가속 제한 없이 같은 시각에 0
  EXPECT_EQ(o.first, 0.0);
  EXPECT_EQ(o.second, 0.0);
  EXPECT_FALSE(r.g.approved());
  r.idle_long();
}

TEST(CloseSession, BindingMismatchIsRejectedAndChangesNothing)
{
  Rig r;
  r.drive(42);
  const uint32_t ep = r.g.fault_epoch();
  EXPECT_EQ(r.g.close_session(BOOT + 1, 42, r.gen, r.t).reason, "BOOT_MISMATCH");
  EXPECT_EQ(r.g.close_session(BOOT, 43, r.gen, r.t).reason, "STALE_SESSION");
  EXPECT_EQ(r.g.close_session(BOOT, 42, r.gen + 1, r.t).reason, "STALE_SESSION");
  EXPECT_EQ(r.g.close_session(BOOT, 0, r.gen, r.t).reason, "INVALID_SESSION");
  EXPECT_EQ(r.g.state(), State::DRIVING);
  EXPECT_EQ(r.g.fault_epoch(), ep);
  EXPECT_TRUE(r.g.approved());
}

TEST(CloseSession, DuplicateCloseIsIdempotent)
{
  Rig r;
  r.arm(42);
  const uint32_t gen = r.gen;
  ASSERT_TRUE(r.g.close_session(BOOT, 42, gen, r.t).accepted);
  const uint32_t ep = r.g.fault_epoch();
  r.step(500);
  const auto again = r.g.close_session(BOOT, 42, gen, r.t);
  EXPECT_TRUE(again.accepted);
  EXPECT_EQ(again.reason, "ALREADY_CLOSED");
  EXPECT_EQ(r.g.fault_epoch(), ep);                // 두 번째 요청은 정지 세대를 다시 올리지 않는다
}

TEST(CloseSession, LateCloseForOldSessionCannotCloseNewSession)
{
  Rig r;
  r.arm(42);
  const uint32_t old_gen = r.gen;
  ASSERT_TRUE(r.g.close_session(BOOT, 42, old_gen, r.t).accepted);
  r.step(100);
  r.arm(43);                                       // 새 정상 세션
  const auto late = r.g.close_session(BOOT, 42, old_gen, r.t);   // 지연·중복된 옛 요청: 멱등 응답, 새 세션 영향 없음
  EXPECT_EQ(late.reason, "ALREADY_CLOSED");
  EXPECT_EQ(r.g.state(), State::ARMED);
  EXPECT_EQ(r.g.session_id(), 43u);
  const auto older = r.g.close_session(BOOT, 41, old_gen, r.t);  // 본 적 없는 세션
  EXPECT_EQ(older.reason, "STALE_SESSION");
  EXPECT_EQ(r.g.state(), State::ARMED);
}

TEST(CloseSession, LatchedStateIsNotClosedAndStillNeedsLocalReset)
{
  Rig r;
  r.arm(42);
  r.g.fault("FOREIGN_WRITER_ON_OUTPUT");
  const auto c = r.g.close_session(BOOT, 42, r.gen, r.t);
  EXPECT_FALSE(c.accepted);
  EXPECT_EQ(c.reason, "LATCHED");
  EXPECT_EQ(r.g.state(), State::FAULT_LATCHED);
  EXPECT_EQ(r.g.last_reason(), "FOREIGN_WRITER_ON_OUTPUT");   // 래치 원인 보존
  std::string why;
  EXPECT_TRUE(r.g.reset_latch(&why));
}

TEST(CloseSession, TimeoutStoppedIsNotTurnedIntoNormalClose)
{
  // 명령이 끊겨 이미 정지(TIMEOUT_STOPPED)했다면 늦게 온 종료 요청이 연결 상실 래치를 없애지 못한다.
  Rig r;
  r.drive(42);
  for (int i = 0; i < 25; ++i) {r.step(20); r.g.output(r.t);}
  ASSERT_EQ(r.g.state(), State::TIMEOUT_STOPPED);
  const auto c = r.g.close_session(BOOT, 42, r.gen, r.t);
  EXPECT_FALSE(c.accepted);
  EXPECT_EQ(c.reason, "STOPPED_NOT_CLOSABLE");
  for (int i = 0; i < 150; ++i) {r.step(20); r.g.output(r.t);}
  EXPECT_EQ(r.g.state(), State::FAULT_LATCHED);
}

TEST(CloseSession, LocalInputStopIsNotBypassed)
{
  // 안전 원인 정지(로컬 입력 정지)도 TIMEOUT_STOPPED다 → 닫히지 않는다.
  Rig r;
  r.drive(42);
  r.g.set_local_inputs(false, "SCAN_STALE");
  r.step(20); r.g.output(r.t);
  ASSERT_EQ(r.g.state(), State::TIMEOUT_STOPPED);
  EXPECT_EQ(r.g.close_session(BOOT, 42, r.gen, r.t).reason, "STOPPED_NOT_CLOSABLE");
}

TEST(CloseSession, LateCloseAfterExpiryIsRejectedAndExpiryStands)
{
  // 요청이 만료 직전에 만들어졌어도 도착 시각에 이미 만료된 상태면 만료가 우선한다(시간 경과 전이를 먼저 반영).
  Rig r;
  r.arm(42);
  r.step(2'100);                                   // ARMED 유휴 2 s 초과
  const auto c = r.g.close_session(BOOT, 42, r.gen, r.t);
  EXPECT_FALSE(c.accepted);
  EXPECT_EQ(r.g.state(), State::TIMEOUT_STOPPED);
}

TEST(CloseSession, NoAutomaticRearmOrReapprovalAfterClose)
{
  Rig r;
  r.arm(42);
  const uint32_t old_epoch = r.g.fault_epoch();
  ASSERT_TRUE(r.g.close_session(BOOT, 42, r.gen, r.t).accepted);
  r.step(20);
  EXPECT_EQ(r.g.on_command(r.env(42, 0.0), r.t).reason, "NO_SESSION");            // 옛 nonce로 재무장 불가
  EXPECT_EQ(r.g.approve_drive(1, BOOT, old_epoch, ++r.approval, 20'000 * MS, r.t).reason, "NO_ACTIVE_SESSION");
  EXPECT_EQ(r.g.open_session(42, 9, r.t).reason, "SESSION_ID_REUSED");            // 닫힌 세션 ID 재사용 금지
  r.open(43);                                       // 새 세션: 승인은 승계되지 않고 옛 정지 세대의 승인은 거부된다
  EXPECT_FALSE(r.g.approved());
  EXPECT_EQ(r.g.approve_drive(1, BOOT, old_epoch, ++r.approval, 20'000 * MS, r.t).reason, "STALE_FAULT_EPOCH");
  uint64_t stale_seq = r.seq;
  Envelope e = r.env(43, 0.1);                      // 무장 전 비영 명령은 거부
  EXPECT_FALSE(r.g.on_command(e, r.t).accepted);
  (void)stale_seq;
}

TEST(CloseSession, ResetLatchStillRequiredOnlyForLatches)
{
  // 정상 종료는 래치가 아니므로 reset 대상이 아니다(NOT_LATCHED).
  Rig r;
  r.arm(42);
  ASSERT_TRUE(r.g.close_session(BOOT, 42, r.gen, r.t).accepted);
  std::string why;
  EXPECT_FALSE(r.g.reset_latch(&why));
  EXPECT_EQ(why, "NOT_LATCHED");
}
