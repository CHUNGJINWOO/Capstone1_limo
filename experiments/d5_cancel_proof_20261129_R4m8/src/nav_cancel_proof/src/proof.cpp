#include "nav_cancel_proof/proof.hpp"

#include <algorithm>

namespace nav_proof
{
const char * name(Verdict verdict)
{
  switch (verdict) {
    case Verdict::proof: return "PROOF";
    case Verdict::status_publisher_not_unique: return "STATUS_PUBLISHER_NOT_UNIQUE";
    case Verdict::reply_writer_not_unique: return "REPLY_WRITER_NOT_UNIQUE";
    case Verdict::server_changed_during_request: return "SERVER_CHANGED_DURING_REQUEST";
    case Verdict::no_status_from_server: return "NO_STATUS_FROM_SERVER";
    case Verdict::no_reply: return "NO_REPLY";
    case Verdict::multiple_replies: return "MULTIPLE_REPLIES";
    case Verdict::reply_writer_unknown: return "REPLY_WRITER_UNKNOWN";
    case Verdict::participant_mismatch: return "PARTICIPANT_MISMATCH";
  }
  return "UNKNOWN";
}

bool same_participant(const Guid & a, const Guid & b)
{
  const bool zero = std::all_of(a.begin(), a.begin() + 12, [](std::uint8_t x) {return x == 0;});
  return !zero && std::equal(a.begin(), a.begin() + 12, b.begin());
}

bool answers_request(const Reply & reply, const Observation & observation)
{
  // rmw_fastrtps는 요청자 쪽 식별자로 request writer 또는 response reader GUID를 되돌려 받는다. 순번은 내가 보낸 그 요청이어야 한다.
  return reply.related_sequence == observation.request_sequence &&
         (reply.related_writer == observation.request_writer || reply.related_writer == observation.response_reader);
}

Result evaluate(const Observation & o)
{
  Result r;
  std::vector<int> mine;
  for (std::size_t i = 0; i < o.replies.size(); ++i) {
    if (answers_request(o.replies[i], o)) {
      mine.push_back(static_cast<int>(i));
    }
  }
  r.reply_index = mine.empty() ? -1 : mine.front();
  const auto done = [&r](Verdict v) {r.verdict = v; return r;};
  if (o.status_graph_before.size() != 1 || o.status_graph_after.size() != 1) {
    return done(Verdict::status_publisher_not_unique);
  }
  if (o.reply_graph_before.size() != 1 || o.reply_graph_after.size() != 1) {
    return done(Verdict::reply_writer_not_unique);
  }
  if (o.status_graph_before != o.status_graph_after || o.reply_graph_before != o.reply_graph_after) {
    return done(Verdict::server_changed_during_request);
  }
  // 지금 보이는 서버가 **스스로 보낸** status를 받은 적이 없으면(새 서버, 옛 서버의 status만 있음) 결속할 근거가 없다.
  if (!o.status_received || o.status_writer != o.status_graph_after.front()) {
    return done(Verdict::no_status_from_server);
  }
  if (mine.empty()) {
    return done(Verdict::no_reply);
  }
  if (mine.size() > 1) {
    return done(Verdict::multiple_replies);
  }
  const auto & reply = o.replies[static_cast<std::size_t>(mine.front())];
  if (reply.reply_writer != o.reply_graph_after.front()) {
    return done(Verdict::reply_writer_unknown);
  }
  if (!same_participant(reply.reply_writer, o.status_writer)) {
    return done(Verdict::participant_mismatch);
  }
  return done(Verdict::proof);
}

std::string hex(const std::uint8_t * data, std::size_t size)
{
  static const char * digits = "0123456789abcdef";
  std::string out;
  out.reserve(size * 2);
  for (std::size_t i = 0; i < size; ++i) {
    out.push_back(digits[data[i] >> 4]);
    out.push_back(digits[data[i] & 0x0f]);
  }
  return out;
}

std::string hex(const Guid & guid)
{
  return hex(guid.data(), guid.size());
}
}  // namespace nav_proof
