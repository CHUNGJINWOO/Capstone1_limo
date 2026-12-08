// EdgeGateCore 단위 시험: 가짜 시간(ns)을 직접 넣어 결정적으로 검증한다.
// 각 시험은 "어떤 장애 상황에서 무엇이 차단돼야 하는가"를 하나씩 담는다.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "limo_dist_edge/edge_gate_core.hpp"

using limo_dist_edge::Config;
using limo_dist_edge::EdgeGateCore;
using limo_dist_edge::Envelope;
using limo_dist_edge::State;

namespace
{
constexpr int64_t MS = 1'000'000;

struct Fixture
{
  static Config make_cfg()
  {
    Config c;
    c.approval_issuers = {1};  // 2026-11-26: 승인 출처 allowlist(비어 있으면 모두 거부)
    return c;
  }
  EdgeGateCore g{make_cfg()};
  int64_t t{1'000 * MS};
  uint64_t seq{0};
  uint32_t gen{0};
  uint64_t sid{42};
  uint64_t approval{0};

  // 2026-11-26 계약 보강: 비영 속도는 Edge가 직접 확인한 주행 승인이 있어야 수락된다. 정지(타임아웃·입력 정지·래치) 때마다
  // 승인이 소멸하므로 정지 뒤 재개하는 시험은 이 함수로 다시 승인한다(fault_epoch는 코어가 알려 준 현재 값).
  void approve(int64_t valid_ms = 20'000)
  {
    auto r = g.approve_drive(1, 0, g.fault_epoch(), ++approval, valid_ms * MS, t);
    ASSERT_TRUE(r.accepted) << r.reason;
  }

  uint64_t tok() {return g.issue_token(t);}
  Envelope env(double vx, double wz, uint64_t token, uint32_t ttl = 200)
  {
    Envelope e;
    e.session_id = sid; e.generation = gen; e.seq = ++seq; e.echo_token = token; e.ttl_ms = ttl;
    e.twist.vx = vx; e.twist.wz = wz;
    return e;
  }
  void arm()
  {
    auto r = g.open_session(sid, 777, t);
    ASSERT_TRUE(r.accepted);
    gen = r.generation;
    auto e = env(0, 0, tok());
    e.nonce = 777;
    ASSERT_TRUE(g.on_command(e, t).accepted);
    ASSERT_EQ(g.state(), State::ARMED);
    approve();
  }
};
}  // namespace

TEST(EdgeGate, BootIsStoppedAndRejectsCommands)
{
  Fixture f;
  EXPECT_EQ(f.g.state(), State::BOOT_STOPPED);
  EXPECT_EQ(f.g.output(f.t).first, 0.0);
  EXPECT_EQ(f.g.on_command(f.env(0.1, 0, f.tok()), f.t).reason, "NO_SESSION");
}

TEST(EdgeGate, ArmRequiresZeroVelocityAndNonce)
{
  Fixture f;
  auto r = f.g.open_session(f.sid, 777, f.t);
  f.gen = r.generation;
  auto e = f.env(0.1, 0, f.tok());
  e.nonce = 777;
  EXPECT_EQ(f.g.on_command(e, f.t).reason, "ARM_REQUIRES_ZERO_AND_NONCE");
  auto z = f.env(0, 0, f.tok());
  z.nonce = 1;  // wrong nonce
  EXPECT_FALSE(f.g.on_command(z, f.t).accepted);
  z = f.env(0, 0, f.tok());
  z.nonce = 777;
  EXPECT_TRUE(f.g.on_command(z, f.t).accepted);
}

TEST(EdgeGate, AcceptsFreshCommandAndRampsUp)
{
  Fixture f;
  f.arm();
  f.g.output(f.t);
  ASSERT_TRUE(f.g.on_command(f.env(0.15, 0.2, f.tok()), f.t).accepted);
  f.t += 20 * MS;
  auto o = f.g.output(f.t);
  EXPECT_NEAR(o.first, 0.5 * 0.020, 1e-9);   // max_ax 0.5 m/s² * 20 ms
  EXPECT_LE(std::fabs(o.second), 1.5 * 0.020 + 1e-9);
}

TEST(EdgeGate, DuplicateAndReorderedSeqRejected)
{
  Fixture f;
  f.arm();
  auto a = f.env(0.1, 0, f.tok());
  auto b = f.env(0.1, 0, f.tok());
  EXPECT_TRUE(f.g.on_command(b, f.t).accepted);
  EXPECT_EQ(f.g.on_command(a, f.t).reason, "STALE_SEQ");   // 역순 도착
  EXPECT_EQ(f.g.on_command(b, f.t).reason, "STALE_SEQ");   // 중복
}

TEST(EdgeGate, DelayedOldCommandRejectedByEchoToken)
{
  // 노트북이 토큰 T를 보고 만든 명령이 네트워크에 갇혀 있다가 500 ms 뒤 도착 → 방금 수신했어도 거부
  Fixture f;
  f.arm();
  const uint64_t old_token = f.tok();
  f.t += 500 * MS;
  f.tok();
  EXPECT_EQ(f.g.on_command(f.env(0.1, 0, old_token), f.t).reason, "STALE_TOKEN");
}

TEST(EdgeGate, ForgedOrForgottenTokenRejected)
{
  Fixture f;
  f.arm();
  EXPECT_EQ(f.g.on_command(f.env(0.1, 0, 999999), f.t).reason, "UNKNOWN_TOKEN");
  EXPECT_EQ(f.g.on_command(f.env(0.1, 0, 0), f.t).reason, "UNKNOWN_TOKEN");
}

TEST(EdgeGate, TimeoutStopsAndRequiresNewSession)
{
  // 기본 정책: 정지 뒤에는 0 명령을 받아도 재개하지 않는다. Central이 (임무 계층 승인 후) 새 세션을 열어야 한다.
  Fixture f;
  f.arm();
  f.g.output(f.t);
  ASSERT_TRUE(f.g.on_command(f.env(0.1, 0, f.tok(), 200), f.t).accepted);
  for (int i = 0; i < 10; ++i) {f.t += 20 * MS; f.g.output(f.t);}
  f.t += 100 * MS;
  auto o = f.g.output(f.t);
  EXPECT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
  EXPECT_EQ(o.first, 0.0);
  EXPECT_EQ(f.g.on_command(f.env(0.0, 0, f.tok()), f.t).reason, "NEW_SESSION_REQUIRED");
  EXPECT_EQ(f.g.on_command(f.env(0.1, 0, f.tok()), f.t).reason, "NEW_SESSION_REQUIRED");
  auto r = f.g.open_session(43, 9, f.t);  // 새 세션은 TIMEOUT_STOPPED에서 열 수 있다
  ASSERT_TRUE(r.accepted);
  f.sid = 43; f.gen = r.generation; f.seq = 0;
  f.t += 1 * MS;
  auto z = f.env(0, 0, f.tok());
  z.nonce = 9;
  EXPECT_TRUE(f.g.on_command(z, f.t).accepted);
}

TEST(EdgeGate, ZeroRearmPolicyOptional)
{
  Config c;
  c.allow_zero_rearm = true;
  c.approval_issuers = {1};
  Fixture f;
  f.g = EdgeGateCore(c);
  f.arm();
  f.g.output(f.t);
  ASSERT_TRUE(f.g.on_command(f.env(0.1, 0, f.tok(), 200), f.t).accepted);
  f.t += 300 * MS;
  f.g.output(f.t);
  ASSERT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
  const uint64_t pre_stop_token = f.g.last_token();
  EXPECT_EQ(f.g.on_command(f.env(0, 0, pre_stop_token), f.t).reason, "REARM_REQUIRED");
  f.t += 10 * MS;
  EXPECT_EQ(f.g.on_command(f.env(0, 0, f.tok()), f.t).reason, "REARMED");
}

TEST(EdgeGate, TokenIssuedBeforeSessionRejected)
{
  // 이전 세션 시절 토큰(아직 400 ms 안이라 "신선"해도)을 새 세션 명령에 쓸 수 없다
  Fixture f;
  const uint64_t before = f.tok();
  f.t += 10 * MS;
  auto r = f.g.open_session(f.sid, 777, f.t);
  f.gen = r.generation;
  auto e = f.env(0, 0, before);
  e.nonce = 777;
  EXPECT_EQ(f.g.on_command(e, f.t).reason, "TOKEN_BEFORE_SESSION");
}

TEST(EdgeGate, LocalInputStaleStopsAndBlocks)
{
  Fixture f;
  f.arm();
  f.g.output(f.t);
  ASSERT_TRUE(f.g.on_command(f.env(0.1, 0, f.tok()), f.t).accepted);
  f.g.set_local_inputs(false, "LOCAL_INPUT_STALE:/scan");
  f.t += 20 * MS;
  EXPECT_EQ(f.g.output(f.t).first, 0.0);
  EXPECT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
  EXPECT_EQ(f.g.last_reason(), "LOCAL_INPUT_STALE:/scan");
  // 입력이 아직 멈춰 있으면 그 사유가 우선 보고된다(입력이 돌아와도 정지 뒤라 새 세션이 필요).
  EXPECT_EQ(f.g.on_command(f.env(0.1, 0, f.tok()), f.t).reason, "LOCAL_INPUT_STALE");
  f.g.set_local_inputs(true, "");
  EXPECT_EQ(f.g.on_command(f.env(0.1, 0, f.tok()), f.t).reason, "NEW_SESSION_REQUIRED");
}

TEST(EdgeGate, FreshTokenOnReplayedOldCommandIsAccepted_KnownLimit)
{
  // 알려진 한계(문서화용 시험): 송신 권한이 있는 쪽이 오래된 명령 내용에 새 seq·새 토큰을 붙여 다시 보내면
  // Edge는 구별할 수 없다. 토큰은 "명령이 언제 만들어졌는가"가 아니라 "송신자가 언제 LIMO 상태를 보았는가"를 증명한다.
  // 대책은 송신 측 계약(토큰은 발행 직전에만 붙임)과 접근 제어(브리지 allowlist, SROS2)이며 Edge Gate 단독으로는 불가.
  Fixture f;
  f.arm();
  auto replay = f.env(0.1, 0.2, f.tok());
  EXPECT_TRUE(f.g.on_command(replay, f.t).accepted);
}

TEST(EdgeGate, LongLinkLossLatchesAndNeedsResetAndNewSession)
{
  Fixture f;
  f.arm();
  ASSERT_TRUE(f.g.on_command(f.env(0.1, 0, f.tok()), f.t).accepted);
  f.t += 300 * MS; f.g.output(f.t);
  f.t += 2100 * MS; f.g.output(f.t);
  EXPECT_EQ(f.g.state(), State::FAULT_LATCHED);
  EXPECT_EQ(f.g.last_reason(), "LINK_LOST");
  EXPECT_EQ(f.g.on_command(f.env(0, 0, f.tok()), f.t).reason, "LATCHED");
  EXPECT_EQ(f.g.last_reason(), "LINK_LOST");  // 래치 원인은 이후 거부로 덮어쓰지 않는다
  EXPECT_EQ(f.g.open_session(43, 5, f.t).reason, "LATCHED_RESET_REQUIRED");
  std::string why;
  ASSERT_TRUE(f.g.reset_latch(&why));
  EXPECT_EQ(f.g.open_session(42, 5, f.t).reason, "SESSION_ID_REUSED");  // 래치 전 세션 재사용 금지
  auto r = f.g.open_session(43, 5, f.t);
  EXPECT_TRUE(r.accepted);
  EXPECT_GT(r.generation, f.gen);
  // 옛 세션·세대 명령은 차단
  EXPECT_EQ(f.g.on_command(f.env(0, 0, f.tok()), f.t).reason, "OLD_SESSION");
}

TEST(EdgeGate, SecondSessionCannotStealControl)
{
  Fixture f;
  f.arm();
  EXPECT_EQ(f.g.open_session(99, 5, f.t).reason, "SESSION_ACTIVE");
}

TEST(EdgeGate, LimitsAndAxes)
{
  Fixture f;
  f.arm();
  EXPECT_EQ(f.g.on_command(f.env(0.2, 0, f.tok()), f.t).reason, "OUT_OF_RANGE");
  EXPECT_EQ(f.g.on_command(f.env(-0.05, 0, f.tok()), f.t).reason, "OUT_OF_RANGE");  // 후진 금지 기본값
  EXPECT_EQ(f.g.on_command(f.env(0, 0.6, f.tok()), f.t).reason, "OUT_OF_RANGE");
  auto e = f.env(0.1, 0, f.tok());
  e.twist.vy = 0.01;
  EXPECT_EQ(f.g.on_command(e, f.t).reason, "UNSUPPORTED_AXIS");
  EXPECT_EQ(f.g.on_command(f.env(0.1, 0, f.tok(), 0), f.t).reason, "ZERO_TTL");
}

TEST(EdgeGate, NonFiniteLatches)
{
  Fixture f;
  f.arm();
  EXPECT_EQ(f.g.on_command(f.env(std::numeric_limits<double>::quiet_NaN(), 0, f.tok()), f.t).reason, "NON_FINITE");
  EXPECT_EQ(f.g.state(), State::FAULT_LATCHED);
  EXPECT_EQ(f.g.output(f.t).first, 0.0);
}

TEST(EdgeGate, ForeignWriterFaultStopsImmediately)
{
  Fixture f;
  f.arm();
  f.g.output(f.t);
  for (int i = 0; i < 20; ++i) {  // 주행 중: 20 ms마다 새 명령(ttl 200 ms 안)
    ASSERT_TRUE(f.g.on_command(f.env(0.1, 0, f.tok()), f.t).accepted);
    f.t += 20 * MS;
    f.g.output(f.t);
  }
  ASSERT_GT(f.g.output(f.t).first, 0.0);
  f.g.fault("FOREIGN_WRITER_ON_OUTPUT");
  EXPECT_EQ(f.g.output(f.t).first, 0.0);
}

TEST(EdgeGate, TtlIsCappedLocally)
{
  Fixture f;
  f.arm();
  f.g.output(f.t);
  ASSERT_TRUE(f.g.on_command(f.env(0.1, 0, f.tok(), 60000), f.t).accepted);  // 송신자가 60 s 요구
  f.t += 260 * MS;  // cmd_timeout 250 ms가 상한
  f.g.output(f.t);
  EXPECT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
}

TEST(EdgeGate, DecelerationIsImmediate)
{
  Fixture f;
  f.arm();
  f.g.output(f.t);
  ASSERT_TRUE(f.g.on_command(f.env(0.15, 0, f.tok()), f.t).accepted);
  for (int i = 0; i < 20; ++i) {
    f.t += 20 * MS;
    f.g.output(f.t);
    ASSERT_TRUE(f.g.on_command(f.env(0.15, 0, f.tok()), f.t).accepted);
  }
  ASSERT_NEAR(f.g.output(f.t).first, 0.15, 1e-9);
  ASSERT_TRUE(f.g.on_command(f.env(0.0, 0, f.tok()), f.t).accepted);
  f.t += 20 * MS;
  EXPECT_EQ(f.g.output(f.t).first, 0.0);
}
