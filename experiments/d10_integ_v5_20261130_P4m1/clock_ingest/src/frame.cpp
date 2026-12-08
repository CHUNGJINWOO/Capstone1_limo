#include "clock_ingest/frame.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace clock_ingest
{
namespace
{
void little_endian(Bytes & bytes, std::uint64_t value, std::size_t width)
{
  for (std::size_t i = 0; i < width; ++i) {
    bytes.push_back(static_cast<std::uint8_t>(value >> (8 * i)));
  }
}

bool is_data(Kind kind)
{
  return kind == Kind::health || kind == Kind::probe;
}
}  // namespace

bool valid_gid(const char * implementation, const std::uint8_t * data, std::size_t size)
{
  // 24 B 배치는 확인된 Fast DDS 구현에 한정한다. GID 자체에는 서명 권위가 없다.
  return implementation && std::strcmp(implementation, "rmw_fastrtps_cpp") == 0 &&
         data && size == Gid{}.size() &&
         std::any_of(data, data + 16, [](auto byte) {return byte != 0;}) &&
         std::all_of(data + 16, data + 24, [](auto byte) {return byte == 0;});
}

Bytes encode(const Frame & frame)
{
  const auto type = static_cast<std::uint8_t>(frame.kind);
  if (type < 1 || type > 4 || frame.payload.size() > max_payload ||
    (is_data(frame.kind) ? !valid_gid("rmw_fastrtps_cpp", frame.gid.data(), frame.gid.size()) :
    frame.gid != Gid{}))
  {
    throw std::invalid_argument("invalid clock evidence frame");
  }
  // 구조체의 패딩과 호스트 엔디언에 의존하지 않고 고정된 오프셋에 쓴다.
  Bytes bytes{'D', '5', 'C', 'K', 2, type, 0, 0};
  bytes.reserve(header_size + frame.payload.size());
  little_endian(bytes, frame.instance, 8);
  little_endian(bytes, frame.seq, 8);
  little_endian(bytes, static_cast<std::uint64_t>(frame.rx_mono), 8);
  little_endian(bytes, static_cast<std::uint64_t>(frame.rx_wall), 8);
  little_endian(bytes, static_cast<std::uint64_t>(frame.source_ts), 8);
  bytes.insert(bytes.end(), frame.gid.begin(), frame.gid.end());
  little_endian(bytes, frame.payload.size(), 4);
  bytes.insert(bytes.end(), frame.payload.begin(), frame.payload.end());
  return bytes;
}

bool SendQueue::push(Frame frame)
{
  if (terminal_) {
    return false;
  }
  if (pending_.size() == queue_capacity) {
    // 첫 폐기를 증거 경로의 영구 장애로 본다. 큐의 자료·생존 프레임을 더 보내지 않는다.
    terminal_ = true;
    dropped_ = pending_.size() + 1;
    pending_.clear();
    active_.clear();
    return false;
  }
  pending_.push_back(std::move(frame));
  return true;
}

bool SendQueue::flush(const Write & write)
{
  if (terminal_) {
    return false;
  }
  while (!pending_.empty()) {
    if (active_.empty()) {
      if (next_seq_ == 0) {
        return false;
      }
      pending_.front().seq = next_seq_;
      active_ = encode(pending_.front());
    }
    const auto remaining = active_.size() - offset_;
    const auto count = write(active_.data() + offset_, remaining);
    if (count < 0 && errno == EINTR) {
      continue;
    }
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      return true;
    }
    if (count <= 0 || static_cast<std::size_t>(count) > remaining) {
      terminal_ = true;
      return false;
    }
    if (offset_ == 0) {
      ++next_seq_;  // 첫 바이트를 실제 전송한 프레임만 번호를 소비한다.
    }
    offset_ += static_cast<std::size_t>(count);
    if (offset_ == active_.size()) {
      active_.clear();
      offset_ = 0;
      pending_.pop_front();
    }
  }
  return true;
}

void SendQueue::terminate(Frame error, const Write & write)
{
  if (reported_) {
    return;
  }
  reported_ = terminal_ = true;
  pending_.clear();
  active_.clear();
  // 정상 프레임을 일부 쓴 경우 뒤에 오류 프레임을 붙이면 payload 경계를 위조하게 된다.
  // 경계가 남아 있을 때만 오류 1개를 비차단으로 시도하고, 호출자는 결과와 무관하게 EOF를 보낸다.
  if (offset_ == 0 && next_seq_ != 0 && error.kind == Kind::error) {
    error.seq = next_seq_;
    const auto bytes = encode(error);
    write(bytes.data(), bytes.size());
  }
}
}  // namespace clock_ingest
