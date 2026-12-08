// SerialPort(r2) 단위 시험 — 실제 장치 없이 PTY 쌍으로 비차단 입출력의 시간 상한과 단절 판정을 확인한다.
// 빌드: -fsanitize=address,undefined, serial_port.cpp와 함께 링크 (ROS 불필요)
//
//  1) waitReadable: 데이터 없음 → 0(시간 초과)을 timeout 근처에서 돌려줌(무한 대기 없음)
//  2) 데이터 있음 → 1, readSome이 바이트를 돌려줌; 비었을 때 readSome은 -1/EAGAIN(차단 안 함)
//  3) writeData: master가 읽지 않아 출력 버퍼가 가득 차면 timeout_ms(+여유) 안에 -1/ETIMEDOUT
//     — 원본(차단 write)은 이 상황에서 호출 스레드가 멈춘다
//  4) master 닫힘(장치 단절) → waitReadable/readSome이 단절(-1 EIO 또는 0 EOF)을 알려 줌
//  5) closePort 두 번 → 두 번째는 아무것도 닫지 않음
#include "limo_base/serial_port.h"

#include <fcntl.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>

using AgileX::SerialPort;
using Clock = std::chrono::steady_clock;

static int g_fail = 0;
#define CHECK(cond)                                                                 \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      std::printf("FAIL %s:%d %s (errno=%d %s)\n", __FILE__, __LINE__, #cond, errno, \
                  std::strerror(errno));                                            \
      ++g_fail;                                                                     \
    }                                                                               \
  } while (0)

static double ms_since(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

int main() {
  int master = -1, slave = -1;
  char name[256];
  CHECK(openpty(&master, &slave, name, nullptr, nullptr) == 0);
  SerialPort port(name, B460800);
  CHECK(port.openPort() == 0);
  CHECK((fcntl(master, F_GETFL) & O_NONBLOCK) == 0);  // master는 차단(시험 쪽), 드라이버 쪽 fd만 비차단

  // 1) 데이터 없음
  auto t = Clock::now();
  CHECK(port.waitReadable(100) == 0);
  const double idle_ms = ms_since(t);
  CHECK(idle_ms >= 90 && idle_ms < 200);

  // 2) 데이터 있음 / 빈 상태 읽기
  const uint8_t frame[14] = {0x55, 0x0e, 0x02, 0x11, 0, 1, 0, 124, 0, 0, 0, 0, 0, 125};
  CHECK(write(master, frame, sizeof(frame)) == (ssize_t)sizeof(frame));
  CHECK(port.waitReadable(100) == 1);
  uint8_t buf[64];
  ssize_t got = 0;
  for (int i = 0; i < 10 && got < 14; ++i) {
    ssize_t n = port.readSome(buf + got, sizeof(buf) - got);
    if (n > 0) got += n; else port.waitReadable(20);
  }
  CHECK(got == 14 && std::memcmp(buf, frame, 14) == 0);
  errno = 0;
  t = Clock::now();
  CHECK(port.readSome(buf, sizeof(buf)) == -1 && (errno == EAGAIN || errno == EWOULDBLOCK));
  CHECK(ms_since(t) < 5);

  // 3) 출력 버퍼 가득 → 시간 제한
  size_t total = 0;
  int last = 0;
  double worst_ok_ms = 0, fail_ms = -1;
  for (int i = 0; i < 200000; ++i) {
    t = Clock::now();
    last = port.writeData(frame, sizeof(frame), 50);
    const double ms = ms_since(t);
    if (last != (int)sizeof(frame)) {
      fail_ms = ms;
      break;
    }
    if (ms > worst_ok_ms) worst_ok_ms = ms;
    total += sizeof(frame);
  }
  const int werr = errno;
  CHECK(last == -1);
  CHECK(werr == ETIMEDOUT);
  CHECK(fail_ms >= 45 && fail_ms < 150);
  std::printf("backpressure: wrote %zu bytes before full; failing write returned after %.1f ms (errno=%s); "
              "slowest successful write %.2f ms\n", total, fail_ms, std::strerror(werr), worst_ok_ms);

  // 4) 단절
  close(master);
  master = -1;
  t = Clock::now();
  const int w = port.waitReadable(100);
  ssize_t r = 1;
  int rerr = 0;
  if (w == 1) {
    r = port.readSome(buf, sizeof(buf));
    rerr = errno;
  }
  const bool lost = (w == -1) || (w == 1 && (r == 0 || (r == -1 && rerr != EAGAIN && rerr != EINTR)));
  CHECK(lost);
  CHECK(ms_since(t) < 20);  // HUP은 시간 제한을 기다리지 않고 즉시 알려져야 한다
  std::printf("disconnect: waitReadable=%d readSome=%zd (%s) detected_in=%.2f ms\n", w, r,
              w == -1 ? std::strerror(errno) : (r == 0 ? "EOF" : std::strerror(rerr)), ms_since(t));
  // 단절 뒤 쓰기도 시간 안에 실패해야 한다
  t = Clock::now();
  CHECK(port.writeData(frame, sizeof(frame), 50) == -1);
  CHECK(ms_since(t) < 100);

  // 5) 두 번 닫기
  CHECK(port.closePort() == 0);
  CHECK(port.isOpen() == -1);
  CHECK(port.closePort() == 0);
  close(slave);

  if (g_fail == 0) {
    std::printf("test_serial_port: all checks passed\n");
    return 0;
  }
  std::printf("test_serial_port: %d failure(s)\n", g_fail);
  return 1;
}
