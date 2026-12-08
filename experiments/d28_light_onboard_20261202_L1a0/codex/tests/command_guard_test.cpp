#include "limo_base/command_guard.h"
#include <cassert>
#include <limits>

using G = AgileX::CommandGuard;
using V = G::Verdict;
using T = G::Time;
constexpr T ms = 1000000;

int main() {
    const std::array<double, 6> zero{};
    const std::array<double, 6> forward{0.1, 0, 0, 0, 0, 0.3};
    G guard(100 * ms);
    auto command = [&](T now, T stamp, const std::array<double, 6>& v,
                       bool match = true, bool same = true, bool status = true) {
        return guard.accept(now * ms, now * ms, stamp * ms, match, same, status, v);
    };
    assert(command(110, 109, forward) == V::STOP);
    assert(command(120, 119, zero) == V::ZERO);
    assert(command(150, 121, forward) == V::DRIVE);
    assert(!guard.expired(370 * ms, 370 * ms));
    assert(guard.expired(371 * ms, 371 * ms));
    assert(command(375, 372, forward) == V::STOP);
    assert(command(380, 370, zero) == V::STOP);
    assert(command(390, 389, zero) == V::ZERO);
    assert(command(395, 389, forward) == V::STOP);
    assert(command(405, 500, zero) == V::STOP);
    assert(command(410, 409, zero, false) == V::STOP);
    assert(command(420, 419, zero, true, false) == V::STOP);
    assert(command(430, 429, zero) == V::ZERO);
    assert(command(435, 434, forward, true, true, false) == V::STOP);
    assert(command(440, 439, zero) == V::ZERO);
    auto bad = forward;
    for (auto value : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(), -0.1, 0.151}) {
        bad[0] = value;
        assert(!G::valid(bad));
    }
    bad = forward;
    bad[3] = 0.01;
    assert(command(450, 449, bad) == V::STOP);
    assert(command(460, 459, zero) == V::ZERO);
    assert(command(463, 462, forward, true, false) == V::STOP);
    assert(command(464, 463, forward) == V::STOP);
    assert(command(470, 469, zero) == V::ZERO);
    assert(command(475, 474, forward) == V::DRIVE);
    assert(guard.expired(300 * ms, 476 * ms));
    assert(command(800, 799, zero) == V::STOP);
}
