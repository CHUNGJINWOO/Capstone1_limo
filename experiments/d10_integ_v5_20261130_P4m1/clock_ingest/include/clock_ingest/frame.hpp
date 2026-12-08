#ifndef CLOCK_INGEST__FRAME_HPP_
#define CLOCK_INGEST__FRAME_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <sys/types.h>
#include <vector>

namespace clock_ingest
{
constexpr std::size_t header_size = 76;
constexpr std::size_t max_payload = 4000;
constexpr std::size_t queue_capacity = 32;
using Gid = std::array<std::uint8_t, 24>;
using Bytes = std::vector<std::uint8_t>;

enum class Kind : std::uint8_t {health = 1, probe = 2, heartbeat = 3, error = 4};

struct Frame
{
  Kind kind;
  std::uint64_t instance;
  std::uint64_t seq;
  std::int64_t rx_mono;
  std::int64_t rx_wall;
  std::int64_t source_ts;
  Gid gid{};
  std::string payload;
};

bool valid_gid(const char * implementation, const std::uint8_t * data, std::size_t size);
Bytes encode(const Frame & frame);

class SendQueue
{
public:
  // 반환 -1이면 send와 같이 errno를 설정한다. 테스트는 실제 소켓 없이 부분 쓰기를 재현한다.
  using Write = std::function<ssize_t(const std::uint8_t *, std::size_t)>;
  bool push(Frame frame);
  bool flush(const Write & write);
  void terminate(Frame error, const Write & write);
  std::size_t size() const {return pending_.size();}
  std::uint64_t dropped() const {return dropped_;}

private:
  std::deque<Frame> pending_;
  Bytes active_;
  std::size_t offset_ = 0;
  std::uint64_t next_seq_ = 1;
  std::uint64_t dropped_ = 0;
  bool terminal_ = false;
  bool reported_ = false;
};
}  // namespace clock_ingest

#endif  // CLOCK_INGEST__FRAME_HPP_
