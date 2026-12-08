#include "clock_ingest/frame.hpp"

#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <stdexcept>

#include <gtest/gtest.h>

namespace ci = clock_ingest;

namespace
{
ci::Frame data(std::int64_t time = 1)
{
  ci::Frame frame{ci::Kind::health, 7, 0, time, 0, 0, {}, "x"};
  frame.gid[0] = 1;
  return frame;
}

ci::Frame heartbeat(std::int64_t time)
{
  return {ci::Kind::heartbeat, 7, 0, time, 0, 0, {}, "{}"};
}

std::uint64_t read_le(const ci::Bytes & bytes, std::size_t offset, std::size_t width)
{
  std::uint64_t value = 0;
  for (std::size_t i = 0; i < width; ++i) {
    value |= std::uint64_t{bytes.at(offset + i)} << (8 * i);
  }
  return value;
}
}  // namespace

TEST(Frame, W3Fixture)
{
  auto frame = data(123456789);
  frame.kind = ci::Kind::probe;
  frame.instance = 0x1020304050607080;
  frame.seq = 0x1122334455667788;
  frame.rx_wall = 1700000000000000000;
  frame.source_ts = -42;
  frame.payload = std::string("a\0b", 3);
  for (std::size_t i = 0; i < 16; ++i) {
    frame.gid[i] = i + 1;
  }
  const auto bytes = ci::encode(frame);
  const ci::Bytes prefix{'D', '5', 'C', 'K', 2, 2, 0, 0, 0x80, 0x70};
  ASSERT_EQ(bytes.size(), 79u);
  EXPECT_EQ(ci::Bytes(bytes.begin(), bytes.begin() + prefix.size()), prefix);
  EXPECT_EQ(read_le(bytes, 72, 4), 3u);
  EXPECT_EQ(bytes[77], 0u);
  // C++에서 만든 실제 바이트를 Python W3에 전달한다. ROS나 소켓은 없다.
  if (const char * path = std::getenv("CLOCK_INGEST_FIXTURE")) {
    std::ofstream file(path, std::ios::binary);
    file.write(reinterpret_cast<const char *>(bytes.data()), bytes.size());
    ASSERT_TRUE(file.good());
  }
}

TEST(Frame, B15UnsupportedLayout)
{
  auto frame = data();
  EXPECT_TRUE(ci::valid_gid("rmw_fastrtps_cpp", frame.gid.data(), frame.gid.size()));
  EXPECT_FALSE(ci::valid_gid("rmw_cyclonedds_cpp", frame.gid.data(), frame.gid.size()));
  EXPECT_FALSE(ci::valid_gid(nullptr, frame.gid.data(), frame.gid.size()));
  EXPECT_FALSE(ci::valid_gid("rmw_fastrtps_cpp", frame.gid.data(), 16));
  frame.gid = {};
  EXPECT_THROW(ci::encode(frame), std::invalid_argument);
  frame.gid[0] = 1;
  frame.gid[16] = 1;
  EXPECT_THROW(ci::encode(frame), std::invalid_argument);
  frame.gid[16] = 0;
  frame.payload.resize(ci::max_payload + 1);
  EXPECT_THROW(ci::encode(frame), std::invalid_argument);
}

TEST(Queue, PartialFrameAndHeartbeatSurviveDropWithoutSequenceGap)
{
  ci::SendQueue queue;
  ci::Bytes wire;
  ASSERT_TRUE(queue.push(data(1)));
  bool blocked = false;
  ASSERT_TRUE(queue.flush([&](const auto * bytes, std::size_t) -> ssize_t {
    if (blocked) {
      errno = EAGAIN;
      return -1;
    }
    blocked = true;
    wire.insert(wire.end(), bytes, bytes + 3);
    return 3;
  }));
  ASSERT_TRUE(queue.push(heartbeat(2)));
  for (std::size_t time = 3; time <= ci::queue_capacity; ++time) {
    ASSERT_TRUE(queue.push(data(time)));
  }
  ASSERT_TRUE(queue.push(data(33)));
  EXPECT_EQ(queue.size(), 32u);
  EXPECT_EQ(queue.dropped(), 1u);
  ASSERT_TRUE(queue.flush([&](const auto * bytes, std::size_t count) -> ssize_t {
    wire.insert(wire.end(), bytes, bytes + count);
    return count;
  }));
  std::size_t offset = 0;
  for (std::uint64_t seq = 1; seq <= 32; ++seq) {
    ASSERT_LT(offset + 75, wire.size());
    EXPECT_EQ(read_le(wire, offset + 16, 8), seq);
    EXPECT_EQ(read_le(wire, offset + 24, 8), seq < 3 ? seq : seq + 1);
    EXPECT_EQ(wire[offset + 5], seq == 2 ? 3 : 1);
    offset += ci::header_size + read_le(wire, offset + 72, 4);
  }
  EXPECT_EQ(offset, wire.size());
}

TEST(Queue, BlockedFirstFrameCanBeDroppedBeforeAnyByte)
{
  ci::SendQueue queue;
  for (std::size_t i = 1; i <= ci::queue_capacity; ++i) {
    ASSERT_TRUE(queue.push(data(i)));
  }
  ASSERT_TRUE(queue.flush([](const auto *, std::size_t) -> ssize_t {
    errno = EAGAIN;
    return -1;
  }));
  ASSERT_TRUE(queue.push(data(33)));
  ci::Bytes wire;
  ASSERT_TRUE(queue.flush([&](const auto * bytes, std::size_t count) -> ssize_t {
    wire.insert(wire.end(), bytes, bytes + count);
    return count;
  }));
  EXPECT_EQ(read_le(wire, 16, 8), 1u);
  EXPECT_EQ(read_le(wire, 24, 8), 2u);
}

TEST(Queue, ControlSaturationAndBrokenPipe)
{
  ci::SendQueue queue;
  for (std::size_t i = 1; i <= ci::queue_capacity; ++i) {
    ASSERT_TRUE(queue.push(heartbeat(i)));
  }
  EXPECT_TRUE(queue.push(data(33)));
  EXPECT_EQ(queue.dropped(), 1u);
  EXPECT_FALSE(queue.push(heartbeat(34)));
  EXPECT_FALSE(queue.flush([](const auto *, std::size_t) -> ssize_t {
    errno = EPIPE;
    return -1;
  }));
}
