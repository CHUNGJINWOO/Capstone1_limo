// 판정 순수 함수의 단위 시험(DDS 없음).
#include <gtest/gtest.h>

#include "nav_cancel_proof/proof.hpp"

namespace
{
using nav_proof::Guid;
using nav_proof::Verdict;

Guid guid(std::uint8_t participant, std::uint8_t entity)
{
  Guid g{};
  g[0] = participant;
  g[15] = entity;
  return g;
}

const Guid kRequestWriter = guid(9, 1), kResponseReader = guid(9, 2), kStatus = guid(1, 3), kReply = guid(1, 4);

nav_proof::Reply reply(std::int64_t seq = 5, Guid related = kRequestWriter, Guid writer = kReply)
{
  return {related, seq, writer, 0, {}};
}

nav_proof::Observation good()
{
  nav_proof::Observation o;
  o.request_sequence = 5;
  o.request_writer = kRequestWriter;
  o.response_reader = kResponseReader;
  o.replies = {reply()};
  o.status_received = true;
  o.status_writer = kStatus;
  o.status_graph_before = o.status_graph_after = {kStatus};
  o.reply_graph_before = o.reply_graph_after = {kReply};
  return o;
}

Verdict verdict(const nav_proof::Observation & o) {return nav_proof::evaluate(o).verdict;}

TEST(Proof, completeObservationIsProof)
{
  EXPECT_EQ(verdict(good()), Verdict::proof);
  auto o = good();
  o.replies = {reply(5, kResponseReader)};
  EXPECT_EQ(verdict(o), Verdict::proof);
}

TEST(Proof, onlyTheExactRequestCounts)
{
  for (const auto & other : {reply(4), reply(6), reply(5, guid(8, 1)), reply(5, guid(9, 3))}) {
    auto o = good();
    o.replies = {other};
    EXPECT_EQ(verdict(o), Verdict::no_reply);
    o.replies = {other, reply()};
    EXPECT_EQ(verdict(o), Verdict::proof);
  }
}

TEST(Proof, graphAloneIsNeverEnough)
{
  auto o = good();
  o.status_received = false;
  EXPECT_EQ(verdict(o), Verdict::no_status_from_server);
  o = good();
  o.status_writer = guid(2, 3);                      // 옛 서버가 보낸 status
  EXPECT_EQ(verdict(o), Verdict::no_status_from_server);
  o = good();
  o.replies.clear();
  EXPECT_EQ(verdict(o), Verdict::no_reply);
}

TEST(Proof, wrongSenderIsRejected)
{
  auto o = good();
  const auto other = guid(2, 4);
  o.replies = {reply(5, kRequestWriter, other)};
  EXPECT_EQ(verdict(o), Verdict::reply_writer_unknown);
  o.reply_graph_before = o.reply_graph_after = {other};
  EXPECT_EQ(verdict(o), Verdict::participant_mismatch);
}

TEST(Proof, ambiguityBlocks)
{
  auto o = good();
  o.replies = {reply(), reply()};
  EXPECT_EQ(verdict(o), Verdict::multiple_replies);
  o = good();
  o.status_graph_after = {kStatus, guid(2, 3)};
  EXPECT_EQ(verdict(o), Verdict::status_publisher_not_unique);
  o = good();
  o.status_graph_before.clear();
  EXPECT_EQ(verdict(o), Verdict::status_publisher_not_unique);
  o = good();
  o.reply_graph_before = {kReply, guid(1, 5)};
  EXPECT_EQ(verdict(o), Verdict::reply_writer_not_unique);
  o = good();
  o.reply_graph_after = {guid(2, 4)};
  EXPECT_EQ(verdict(o), Verdict::server_changed_during_request);
}

TEST(Proof, participantComparisonUsesThePrefixAndRejectsZero)
{
  EXPECT_TRUE(nav_proof::same_participant(guid(1, 3), guid(1, 200)));
  EXPECT_FALSE(nav_proof::same_participant(guid(1, 3), guid(2, 3)));
  EXPECT_FALSE(nav_proof::same_participant(Guid{}, Guid{}));
}
}  // namespace
