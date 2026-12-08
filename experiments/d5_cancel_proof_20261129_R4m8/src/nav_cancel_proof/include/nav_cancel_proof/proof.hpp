// 취소 응답을 '유휴 증거'로 받아들일 수 있는가의 판정(순수 함수, DDS 없음).
//
// 원칙: 관측하지 못한 것은 증거가 아니다. 그래프에 서버가 하나 있다는 사실만으로 통과시키지 않는다 — 그 서버의 status를 **실제로 받은**
// writer와, 응답을 **실제로 보낸** writer가 같은 DDS participant여야 한다. 그래프 목록은 모호함(서버 둘 이상·교체)을 거르는 데만 쓴다.
// GUID는 식별자이며 인증이 아니다. 발행 권한 제한은 DDS 접근 제어(SROS2)의 몫이다.
#ifndef NAV_CANCEL_PROOF__PROOF_HPP_
#define NAV_CANCEL_PROOF__PROOF_HPP_

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace nav_proof
{
using Guid = std::array<std::uint8_t, 16>;   // participant prefix 12 B + entity id 4 B

struct Reply
{
  Guid related_writer{};        // 응답이 가리키는 요청의 writer(요청자 쪽 식별자)
  std::int64_t related_sequence{0};
  Guid reply_writer{};          // 이 응답 표본을 실제로 보낸 writer(SampleInfo.sample_identity)
  int return_code{-1};
  std::vector<Guid> goals_canceling;
};

struct Observation
{
  std::int64_t request_sequence{0};
  Guid request_writer{};
  Guid response_reader{};
  std::vector<Reply> replies;                       // 관측 구간에 가져온 모든 표본
  bool status_received{false};
  Guid status_writer{};                             // 마지막으로 받은 status 메시지의 writer
  std::vector<Guid> status_graph_before, status_graph_after;
  std::vector<Guid> reply_graph_before, reply_graph_after;
};

enum class Verdict
{
  proof,
  status_publisher_not_unique,
  reply_writer_not_unique,
  server_changed_during_request,
  no_status_from_server,
  no_reply,
  multiple_replies,
  reply_writer_unknown,
  participant_mismatch,
};

struct Result
{
  Verdict verdict{Verdict::no_reply};
  int reply_index{-1};          // observation.replies의 위치(내 요청에 대한 첫 응답)
};

const char * name(Verdict verdict);
bool same_participant(const Guid & a, const Guid & b);
bool answers_request(const Reply & reply, const Observation & observation);
Result evaluate(const Observation & observation);
std::string hex(const std::uint8_t * data, std::size_t size);
std::string hex(const Guid & guid);
}  // namespace nav_proof

#endif  // NAV_CANCEL_PROOF__PROOF_HPP_
