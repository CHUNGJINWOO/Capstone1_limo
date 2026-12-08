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
  EdgeGateCore g{Config{}};
  int64_t t{1'000 * MS};
  uint64_t seq{0};
  uint32_t gen{0};
  uint64_t sid{42};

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

TEST(EdgeGate, TimeoutStopsAndDoesNotReuseOldCommand)
{
  Fixture f;
  f.arm();
  f.g.output(f.t);
  ASSERT_TRUE(f.g.on_command(f.env(0.1, 0, f.tok(), 200), f.t).accepted);
  for (int i = 0; i < 10; ++i) {f.t += 20 * MS; f.g.output(f.t);}
  f.t += 100 * MS;  // 총 300 ms > ttl 200 ms
  auto o = f.g.output(f.t);
  EXPECT_EQ(f.g.state(), State::TIMEOUT_STOPPED);
  EXPECT_EQ(o.first, 0.0);
  // 정지 전 토큰을 실은 새 seq 명령(= 정지 전에 만들어진 명령)은 재개 불가
  const uint64_t pre_stop_token = f.g.last_token();
  EXPECT_FALSE(f.g.on_command(f.env(0.1, 0, pre_stop_token), f.t).accepted);
  // 0 속도라도 정지 전 토큰이면 재무장 불가
  EXPECT_EQ(f.g.on_command(f.env(0, 0, pre_stop_token), f.t).reason, "REARM_REQUIRED");
  // 정지 이후 토큰 + 0 속도 → 재무장, 그 다음 명령부터 주행
  f.t += 10 * MS;
  EXPECT_EQ(f.g.on_command(f.env(0, 0, f.tok()), f.t).reason, "REARMED");
  EXPECT_TRUE(f.g.on_command(f.env(0.1, 0, f.tok()), f.t).accepted);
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
