#include "clock_ingest/frame.hpp"
#include "clock_ingest/runtime_identity.hpp"

#include <algorithm>
#include <cerrno>
#include <dlfcn.h>
#include <memory>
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

TEST(Queue, FirstOverflowStopsAllEvidenceAndSendsOnlyTerminalError)
{
  ci::SendQueue queue;
  ASSERT_TRUE(queue.push(data(1)));
  ASSERT_TRUE(queue.flush([](const auto *, std::size_t count) {return count;}));
  for (std::size_t i = 0; i < ci::queue_capacity; ++i) {
    ASSERT_TRUE(queue.push(i == 1 ? heartbeat(i + 2) : data(i + 2)));
  }
  ASSERT_FALSE(queue.push(data(34)));
  EXPECT_EQ(queue.dropped(), 33u);
  EXPECT_EQ(queue.size(), 0u);
  bool normal_called = false;
  EXPECT_FALSE(queue.flush([&](const auto *, std::size_t count) {
    normal_called = true;
    return count;
  }));
  EXPECT_FALSE(normal_called);
  EXPECT_FALSE(queue.push(heartbeat(35)));
  ci::Bytes wire;
  const ci::Frame error{ci::Kind::error, 7, 0, 34, 0, 0, {}, "QUEUE_OVERFLOW dropped=33"};
  const auto capture = [&](const auto * bytes, std::size_t count) {
      wire.insert(wire.end(), bytes, bytes + count);
      return count;
    };
  queue.terminate(error, capture);
  queue.terminate(error, capture);
  ASSERT_EQ(wire.size(), ci::header_size + error.payload.size());
  EXPECT_EQ(wire[5], 4u);
  EXPECT_EQ(read_le(wire, 16, 8), 2u);
}

TEST(Queue, PartialDataMustEndWithEofAndCannotBeFollowedByAnErrorFrame)
{
  ci::SendQueue queue;
  ASSERT_TRUE(queue.push(data()));
  bool partial = false;
  ASSERT_TRUE(queue.flush([&](const auto *, std::size_t) -> ssize_t {
    if (partial) {
      errno = EAGAIN;
      return -1;
    }
    partial = true;
    return 3;
  }));
  for (std::size_t i = 1; i < ci::queue_capacity; ++i) {
    ASSERT_TRUE(queue.push(heartbeat(i + 1)));
  }
  ASSERT_FALSE(queue.push(heartbeat(34)));
  bool called = false;
  queue.terminate({ci::Kind::error, 7, 0, 34, 0, 0, {}, "overflow"},
    [&](const auto *, std::size_t count) {
      called = true;
      return count;
    });
  EXPECT_FALSE(called);
  EXPECT_EQ(queue.dropped(), 33u);
}

TEST(Queue, BlockedOrPartialErrorIsAttemptedOnlyOnce)
{
  for (const bool blocked : {true, false}) {
    ci::SendQueue queue;
    for (std::size_t i = 1; i <= ci::queue_capacity; ++i) {
      ASSERT_TRUE(queue.push(heartbeat(i)));
    }
    ASSERT_TRUE(queue.flush([](const auto *, std::size_t) -> ssize_t {
      errno = EAGAIN;
      return -1;
    }));
    ASSERT_FALSE(queue.push(data(33)));
    int calls = 0;
    const auto writer = [&](const auto *, std::size_t) -> ssize_t {
        ++calls;
        errno = EAGAIN;
        return blocked ? -1 : 3;
      };
    const ci::Frame error{ci::Kind::error, 7, 0, 34, 0, 0, {}, "overflow"};
    queue.terminate(error, writer);
    queue.terminate(error, writer);
    EXPECT_EQ(calls, 1);
  }
}

TEST(Queue, BrokenPipeCannotResume)
{
  ci::SendQueue queue;
  ASSERT_TRUE(queue.push(data()));
  EXPECT_FALSE(queue.flush([](const auto *, std::size_t) -> ssize_t {
    errno = EPIPE;
    return -1;
  }));
  EXPECT_FALSE(queue.push(heartbeat(2)));
}

namespace
{
struct CloseDso
{
  void operator()(void * handle) const {dlclose(handle);}
};
using Dso = std::unique_ptr<void, CloseDso>;

constexpr auto fastdds = "/opt/ros/humble/lib/libfastrtps.so.2.6.12";
constexpr auto shared = "/opt/ros/humble/lib/librmw_fastrtps_shared_cpp.so";
constexpr auto rmw = "/opt/ros/humble/lib/librmw_fastrtps_cpp.so";
}  // namespace

TEST(RuntimeIdentity, ApprovedMappedLibrariesPassBeforeAnyRosInit)
{
  const Dso fast_handle(dlopen(fastdds, RTLD_NOW | RTLD_LOCAL));
  ASSERT_TRUE(fast_handle) << dlerror();
  const Dso shared_handle(dlopen(shared, RTLD_NOW | RTLD_LOCAL));
  ASSERT_TRUE(shared_handle) << dlerror();
  const Dso rmw_handle(dlopen(rmw, RTLD_NOW | RTLD_LOCAL));
  ASSERT_TRUE(rmw_handle) << dlerror();
  const auto libraries = ci::loaded_clock_libraries();
  EXPECT_EQ(libraries.size(), 3u);
  EXPECT_EQ(ci::runtime_identity_problem("rmw_fastrtps_cpp", libraries), "");
  EXPECT_EQ(ci::runtime_identity_problem("rmw_cyclonedds_cpp", libraries), "RMW_IDENTIFIER");
  EXPECT_FALSE(ci::runtime_identity_problem("rmw_fastrtps_cpp", {}).empty());
}

TEST(RuntimeIdentity, SameFilenameDifferentMappedLibraryIsRejected)
{
  // 설치 파일은 손대지 않고 같은 파일명의 별도 ELF를 적재한다.
  const Dso fast_handle(dlopen(fastdds, RTLD_NOW | RTLD_LOCAL));
  ASSERT_TRUE(fast_handle) << dlerror();
  const Dso shared_handle(dlopen(shared, RTLD_NOW | RTLD_LOCAL));
  ASSERT_TRUE(shared_handle) << dlerror();
  const Dso rmw_handle(dlopen(UNVERIFIED_FIXTURE, RTLD_NOW | RTLD_LOCAL));
  ASSERT_TRUE(rmw_handle) << dlerror();
  auto libraries = ci::loaded_clock_libraries();
  auto mismatch = std::find_if(libraries.begin(), libraries.end(), [](const auto & lib) {
      return lib.loader_path == UNVERIFIED_FIXTURE;
    });
  ASSERT_NE(mismatch, libraries.end());
  ASSERT_FALSE(mismatch->build_id.empty());
  ASSERT_EQ(libraries.size(), 3u);
  EXPECT_EQ(ci::runtime_identity_problem("rmw_fastrtps_cpp", libraries),
    "PATH:librmw_fastrtps_cpp.so@6.2.11");

  // 빌드 ID는 위 ELF에서 읽은 그대로다. 경로 정보만 같다고 가정해 ID 검사를 분리한다.
  mismatch->canonical_path = rmw;
  EXPECT_EQ(ci::runtime_identity_problem("rmw_fastrtps_cpp", libraries),
    "BUILD_ID:librmw_fastrtps_cpp.so@6.2.11");
}

#ifdef CLOCK_INGEST_ACL_RMW_PREFIX
// [R9x2 후보] ACL 수정 RMW 묶음: 세 라이브러리가 모두 그 묶음일 때만 통과하고, 배포판과 섞이면 거부한다(적재 없이 표만 검사).
TEST(RuntimeIdentity, AclRmwSetPassesOnlyAsAWholeSet)
{
  const std::string prefix = CLOCK_INGEST_ACL_RMW_PREFIX;
  const ci::LoadedLibrary fast{"libfastrtps.so.2.6", "/opt/ros/humble/lib/libfastrtps.so.2.6.12",
    "18245fae3e6f5b30e6fc1e33df0be541c3ad92c4"};
  const ci::LoadedLibrary acl_cpp{"librmw_fastrtps_cpp.so", prefix + "/lib/librmw_fastrtps_cpp.so",
    CLOCK_INGEST_ACL_RMW_CPP_BUILD_ID};
  const ci::LoadedLibrary acl_shared{"librmw_fastrtps_shared_cpp.so", prefix + "/lib/librmw_fastrtps_shared_cpp.so",
    CLOCK_INGEST_ACL_RMW_SHARED_BUILD_ID};
  const ci::LoadedLibrary stock_shared{"librmw_fastrtps_shared_cpp.so", "/opt/ros/humble/lib/librmw_fastrtps_shared_cpp.so",
    "701900353810931f779b894c60a04344498f2f73"};
  EXPECT_EQ(ci::runtime_identity_problem("rmw_fastrtps_cpp", {fast, acl_cpp, acl_shared}), "");
  EXPECT_EQ(ci::approved_set_name({fast, acl_cpp, acl_shared}), "acl-pr697");
  // 혼용: 수정판 cpp + 배포판 shared
  EXPECT_FALSE(ci::runtime_identity_problem("rmw_fastrtps_cpp", {fast, acl_cpp, stock_shared}).empty());
  EXPECT_EQ(ci::approved_set_name({fast, acl_cpp, stock_shared}), "none");
  // 같은 경로, 다른 Build ID
  auto wrong = acl_cpp;
  wrong.build_id = "0000000000000000000000000000000000000000";
  EXPECT_FALSE(ci::runtime_identity_problem("rmw_fastrtps_cpp", {fast, wrong, acl_shared}).empty());
  // 같은 Build ID, 다른 경로(복사본)
  auto moved = acl_cpp;
  moved.canonical_path = "/tmp/librmw_fastrtps_cpp.so";
  EXPECT_FALSE(ci::runtime_identity_problem("rmw_fastrtps_cpp", {fast, moved, acl_shared}).empty());
}
#endif
