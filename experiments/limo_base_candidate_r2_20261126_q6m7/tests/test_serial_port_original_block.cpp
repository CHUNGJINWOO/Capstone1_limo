// 비교 기록(판정용 아님): 원본 SerialPort(차단 write)가 출력 버퍼가 가득 찬 PTY에서 멈추는지 확인한다.
// 2초 alarm으로 멈춤을 감지해 종료한다. 원본 소스는 ../limo_base_diagnostics_20261126_N4t8/original 사본을 그대로 쓴다.
#include "limo_base/serial_port.h"
#include <pty.h>
#include <signal.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
static volatile size_t g_total = 0;
static void on_alarm(int) {
  char msg[160];
  int n = snprintf(msg, sizeof(msg), "original: blocking write still stuck after 2 s (wrote %zu bytes before blocking)\n", (size_t)g_total);
  write(1, msg, n);
  _exit(42);
}
int main() {
  int m, s; char name[256];
  if (openpty(&m, &s, name, nullptr, nullptr) != 0) return 2;
  AgileX::SerialPort port(name, B460800);
  if (port.openPort() != 0) return 3;
  const uint8_t f[14] = {0x55, 0x0e, 0x01, 0x11};
  signal(SIGALRM, on_alarm);
  alarm(2);
  for (;;) { if (port.writeData(f, 14) == 14) g_total += 14; }
}
