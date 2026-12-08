#include "limo_base/serial_port.h"
#include <array>
#include <cassert>
#include <cerrno>
#include <pty.h>

int main() {
    int master = -1, slave = -1;
    assert(openpty(&master, &slave, nullptr, nullptr, nullptr) == 0);
    AgileX::SerialPort port(ttyname(slave), B460800);
    assert(close(slave) == 0);
    assert(port.openPort() == 0);
    uint8_t byte = 0;
    assert(port.readByte(&byte) == -1 && errno == EAGAIN);
    constexpr std::array<uint8_t, 14> stop{0x55, 0x0e, 0x01, 0x11};
    assert(port.writeData(stop.data(), stop.size()) == 14);
    std::array<uint8_t, 14> incoming{};
    assert(read(master, incoming.data(), incoming.size()) == 14);
    assert(incoming == stop);
    // PTY의 상대편이 읽지 않으면 논블로킹 쓰기는 오류/부분 쓰기로 반환한다.
    int i = 0;
    for (; i < 100000 && port.writeData(stop.data(), stop.size()) == 14; ++i) {}
    assert(i < 100000);
    assert(close(master) == 0);
    assert(port.writeData(stop.data(), stop.size()) != 14);
    assert(port.closePort() == 0);
    assert(port.closePort() == 0);
}
