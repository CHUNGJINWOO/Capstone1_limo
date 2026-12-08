// 독립 검토(codex-02) P0 재현 → 회귀 시험. 기존 단위시험(test_edge_gate_core.cpp)은 그대로 두고 별도 파일로 추가한다.
//
// 결함: DRIVING 상태의 유효기간 만료가 output()에서만 처리되어, 만료 직후 출력 타이머보다 명령 콜백이 먼저 실행되면
// 코어가 만료를 보지 못하고 새 명령으로 기존 세션의 목표를 갱신(비영 출력 유지)했다. 기존 18개 시험은 항상 output()을 먼저
// 불렀기 때문에 이 순서를 잡지 못했다.
// 원칙: "시간 경과에 따른 상태 전이"는 어떤 진입점(명령·출력·Open·입력 상태)이 먼저 불려도 같은 결과여야 한다.
#include <gtest/gtest.h>

#include "limo_dist_edge/edge_gate_core.hpp"

using limo_dist_edge::Config;
using limo_dist_edge::EdgeGateCore;
using limo_dist_edge::Envelope;
using limo_dist_edge::State;

namespace
{
constexpr int64_t MS = 1'000'000;

struct Fx
{
  static Config make_cfg()
  {
    Config c;
    c.approval_issuers = {1};
    return c;
  }
  EdgeGateCore g{make_cfg()};
  uint64_t seq{0};
  uint32_t gen{0};
  const uint64_t sid{42};

  // 세션 열기 + 무장 + 0.1 m/s 한 번 수락(t=10 ms, ttl 200 → 만료 시각 210 ms). 반환: 만료 시각 ns.
  int64_t drive_until_deadline()
  {
    (void)g.issue_token(0);
    auto r = g.open_session(sid, 777, 1 * MS);
    gen = r.generation;
    auto t1 = g.issue_token(2 * MS);
    Envelope a = env(0, t1, 200);
    a.nonce = 777;
    EXPECT_TRUE(g.on_command(a, 3 * MS).accepted);
    // 계약 보강 후: 비영 속도에는 Edge가 확인한 승인이 필요하다(2026-11-26). 원래 재현 시험은 승인 개념이 없던 코어를 겨냥했다.
    EXPECT_TRUE(g.approve_drive(1, 0, g.fault_epoch(), 1, 20'000 * MS, 4 * MS).accepted);
    auto t2 = g.issue_token(9 * MS);
    EXPECT_TRUE(g.on_command(env(0.1, t2, 200), 10 * MS).accepted);
    EXPECT_EQ(g.state(), State::DRIVING);
    return 210 * MS;
  }
  Envelope env(double vx, uint64_t token, uint32_t ttl)
  {
    Envelope e;
    e.session_id = sid; e.generation = gen; e.seq = ++seq; e.echo_token = token; e.ttl_ms = ttl;
    e.twist.vx = vx;
    return e;
  }
};
}  // namespace

// codex-02 재현: 만료 후 output()이 한 번도 불리기 전에 새 명령이 들어온다.
TEST(Regression, CommandAfterDeadlineBeforeAnyOutputTickIsRejected)
{
  Fx f;
  const int64_t deadline = f.drive_until_deadline();
  const int64_t now = deadline + 2 * MS;  // 만료 2 ms 뒤, output() 호출 없음
  const auto tok = f.g.issue_token(now - MS);
  const auto d = f.g.on_command(f.env(0.1, tok, 200), now);
  EXPECT_FALSE(d.accepted) << "만료된 세션이 새 명령으로 되살아남: " << d.reason;
  EXPECT_EQ(f.g.output(now).first, 0.0) << "비영 출력이 유지됨";
  EXPECT_NE(f.g.state(), State::DRIVING);
}

// 경계: 유효기간은 [수락 시각, 수락 시각+ttl) — 정확히 deadline 시각에는 이미 만료.
TEST(Regression, CommandExactlyAtDeadlineIsRejected)
{
  Fx f;
  const int64_t deadline = f.drive_until_deadline();
  const auto tok = f.g.issue_token(deadline - MS);
  const auto d = f.g.on_command(f.env(0.1, tok, 200), deadline);
  EXPECT_FALSE(d.accepted) << d.reason;
}

TEST(Regression, CommandOneNanosecondBeforeDeadlineIsAccepted)
{
  Fx f;
  const int64_t deadline = f.drive_until_deadline();
  const auto tok = f.g.issue_token(deadline - MS);
  EXPECT_TRUE(f.g.on_command(f.env(0.1, tok, 200), deadline - 1).accepted);
}

// output이 정확히 deadline에서 0이어야 한다(기존 구현은 > 비교라 deadline 시각에 비영).
TEST(Regression, OutputIsZeroAtExactDeadline)
{
  Fx f;
  const int64_t deadline = f.drive_until_deadline();
  (void)f.g.output(deadline - 1);  // 직전에는 비영일 수 있다(가속 제한으로 값은 작을 수 있음)
  EXPECT_EQ(f.g.output(deadline).first, 0.0);
}

// 호출 순서 독립성: 같은 시각에 (명령→출력) 과 (출력→명령) 의 관측 결과(수락 여부·출력 0 여부)가 같아야 한다.
TEST(Regression, CommandThenTickEqualsTickThenCommandAfterExpiry)
{
  for (int64_t over_ns : {1LL, 1LL * MS, 40LL * MS, 249LL * MS}) {
    bool accepted[2];
    bool out_zero[2];
    for (int order = 0; order < 2; ++order) {
      Fx f;
      const int64_t now = f.drive_until_deadline() + over_ns;
      const auto tok = f.g.issue_token(now - 1);
      if (order == 0) {
        accepted[order] = f.g.on_command(f.env(0.1, tok, 200), now).accepted;
        out_zero[order] = f.g.output(now).first == 0.0;
      } else {
        out_zero[order] = f.g.output(now).first == 0.0;
        accepted[order] = f.g.on_command(f.env(0.1, tok, 200), now).accepted;
      }
    }
    EXPECT_EQ(accepted[0], accepted[1]) << "over " << over_ns << " ns";
    EXPECT_EQ(out_zero[0], out_zero[1]) << "over " << over_ns << " ns";
    EXPECT_FALSE(accepted[0]);
  }
}

// 로컬 필수 입력이 정지로 표시된 직후, 출력 타이머 전에 도착한 명령도 거부·정지여야 한다.
TEST(Regression, LocalInputLostThenCommandBeforeTickIsRejected)
{
  Fx f;
  const int64_t deadline = f.drive_until_deadline();
  const int64_t now = deadline - 50 * MS;
  f.g.set_local_inputs(false, "LOCAL_INPUT_STALE");
  const auto tok = f.g.issue_token(now - MS);
  EXPECT_FALSE(f.g.on_command(f.env(0.1, tok, 200), now).accepted);
  EXPECT_EQ(f.g.output(now).first, 0.0);
}
