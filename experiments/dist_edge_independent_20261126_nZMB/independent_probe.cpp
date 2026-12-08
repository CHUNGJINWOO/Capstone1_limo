// 합성 단조 시각을 사용한다. ROS, 장치 및 네트워크에는 접근하지 않는다.
#include <array>
#include "test_edge_gate_contract.cpp"

TEST(Independent, CommandOneNanosecondBeforeTokenDeadlineHasPositiveOutput)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  constexpr auto issued = 500 * MS;
  const auto token = f.g.issue_token(issued);
  EXPECT_EQ(f.g.output(issued).first, 0.0);
  ASSERT_TRUE(f.g.on_command(f.env(0.1, token, 250), issued + 400 * MS - 2).accepted);
  EXPECT_GT(f.g.output(issued + 400 * MS - 1).first, 0.0);
  EXPECT_EQ(f.g.output(issued + 400 * MS).first, 0.0);
  EXPECT_EQ(f.g.cause(), StopCause::COMMS);
}

TEST(Independent, BothDeadlineBoundsAreHalfOpen)
{
  // 첫 경우 TTL, 둘째 경우 토큰 예산, 셋째 경우 토큰 나이 경계 자체가 먼저다.
  for (const auto age : {0, 200, 400}) {
    SCOPED_TRACE(age);
    Fx f;
    ASSERT_TRUE(f.open_and_arm(10 * MS));
    ASSERT_TRUE(f.approve(20 * MS).accepted);
    constexpr auto issued = 500 * MS;
    const auto token = f.g.issue_token(issued);
    const auto at = issued + age * MS;
    f.g.output(issued);
    const auto dec = f.g.on_command(f.env(0.1, token, 250), at);
    if (age == 400) {
      EXPECT_FALSE(dec.accepted);
      EXPECT_EQ(dec.reason, "STALE_TOKEN");
    } else {
      ASSERT_TRUE(dec.accepted);
      const auto until = std::min(at + 250 * MS, issued + 400 * MS);
      EXPECT_GT(f.g.output(until - 1).first, 0.0);
      EXPECT_EQ(f.g.output(until).first, 0.0);
    }
  }
}

TEST(Independent, CallbackPermutationsAtExactCommandExpiry)
{
  std::array<int, 3> order{0, 1, 2};
  do {
    Fx f;
    ASSERT_TRUE(f.open_and_arm(10 * MS));
    ASSERT_TRUE(f.approve(20 * MS).accepted);
    ASSERT_TRUE(f.cmd(30 * MS, 0.1, 100).accepted);
    const auto token = f.g.issue_token(129 * MS);
    for (auto call : order) {
      if (call == 0) { EXPECT_FALSE(f.g.on_command(f.env(0.1, token), 130 * MS).accepted); }
      if (call == 1) { EXPECT_EQ(f.g.output(130 * MS).first, 0.0); }
      if (call == 2) { f.g.revoke_drive(130 * MS); }
    }
    EXPECT_FALSE(f.g.approved());
    EXPECT_EQ(f.g.output(131 * MS).first, 0.0);
    EXPECT_EQ(f.g.cause(), StopCause::COMMS);
  } while (std::next_permutation(order.begin(), order.end()));
}

TEST(Independent, RevocationRejectsAlreadyConstructedCommand)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  auto queued = f.env(0.1, f.g.issue_token(30 * MS));
  ASSERT_TRUE(f.g.revoke_drive(31 * MS));
  const auto dec = f.g.on_command(queued, 32 * MS);
  EXPECT_FALSE(dec.accepted);
  EXPECT_EQ(dec.reason, "NOT_APPROVED");
  EXPECT_EQ(f.g.output(32 * MS).first, 0.0);
}

TEST(Independent, RevocationShouldInvalidateApprovalPreparedBeforeRevoke)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  const auto captured_epoch = f.g.fault_epoch();
  ASSERT_TRUE(f.g.revoke_drive(31 * MS));
  // 전송 전에 생성된 갱신 요청을 철회 이후에 전달한다. 네트워크 발행은 없다.
  const auto delayed = f.g.approve_drive(ISS, BOOT, captured_epoch, 2, 500 * MS, 32 * MS);
  EXPECT_FALSE(delayed.accepted) << delayed.reason;
  EXPECT_FALSE(f.g.approved());
}

TEST(Independent, ZeroCommandAndSafetyFaultHaveDifferentCause)
{
  Fx f;
  ASSERT_TRUE(f.open_and_arm(10 * MS));
  ASSERT_TRUE(f.approve(20 * MS).accepted);
  ASSERT_TRUE(f.cmd(60 * MS, 0.1).accepted);
  EXPECT_EQ(f.g.cause(), StopCause::NONE);
  ASSERT_TRUE(f.cmd(61 * MS, 0).accepted);
  EXPECT_EQ(f.g.output(62 * MS).first, 0.0);
  EXPECT_EQ(f.g.cause(), StopCause::NONE);
  EXPECT_TRUE(f.g.approved());
  f.g.set_local_inputs(false, "fixture input stale");
  EXPECT_EQ(f.g.output(63 * MS).first, 0.0);
  EXPECT_EQ(f.g.cause(), StopCause::SAFETY);
  EXPECT_FALSE(f.g.approved());
}
