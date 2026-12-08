"""격리 실험용 유효기간과 Gate 측 증거 검증. 기존 Safety Gate 코드와 독립이다."""

from dataclasses import dataclass

from .geometry import Window

MS = 1_000_000
REQUEST_TTL = 110 * MS
EVIDENCE_TTL = 65 * MS
FUTURE_TOLERANCE = 5 * MS


def stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return 0
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass
class FreshInput:
    # ROS 스탬프와 로컬 steady 수신 시각은 서로 다른 만료 원인을 검출한다.
    data: object = None
    stamp: int = 0
    received: int = 0
    high_water: int = 0

    def update(self, data, stamp, ros_now, steady_now, max_age_ns):
        self.data = None
        age = ros_now - stamp
        if stamp <= self.high_water or age < -FUTURE_TOLERANCE or age >= max_age_ns:
            return
        self.data = data
        self.stamp = self.high_water = stamp
        self.received = steady_now

    def deadline(self, ros_now, steady_now, max_age_ns):
        age = ros_now - self.stamp
        if self.data is None or age < -FUTURE_TOLERANCE or steady_now < self.received:
            return 0
        return min(self.received + max_age_ns,
                   steady_now + max_age_ns - max(0, age) - FUTURE_TOLERANCE)


def requested_window(request):
    return Window(request.min_linear, request.max_linear, request.min_angular, request.max_angular)


def evidence_usable(answer, request, *, gate_boot, epoch, guard_boot, now, v, w):
    # 실제 Gate도 별도로 안전 래치, 상위 승인, 현재 writer, 속도 명령 세대를 검사해야 한다.
    return (
        answer is not None and request is not None
        and answer.reason == "CLEAR"
        and answer.guard_boot == guard_boot != 0
        and answer.gate_boot == request.gate_boot == gate_boot != 0
        and answer.motion_epoch == request.motion_epoch == epoch != 0
        and answer.request_id == request.request_id != 0
        and answer.request_steady_ns == request.issued_steady_ns
        and answer.scan_stamp_ns > 0 and answer.odom_stamp_ns > 0
        and 0 < request.issued_steady_ns <= now < answer.valid_until_steady_ns
        <= request.issued_steady_ns + REQUEST_TTL
        and requested_window(request).contains(v, w)
    )
