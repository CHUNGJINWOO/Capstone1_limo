"""센서 변환과 연결 세대 정책. ROS 그래프 없이 같은 함수를 bag 검사에서 호출한다."""
import hashlib
import json
import math

import numpy as np


def stamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def camera_version(info):
    # stamp를 제외한 내부 파라미터의 지문. 외부 TF를 보정하거나 합성하지 않는다.
    roi = info.roi
    data = [info.header.frame_id, info.width, info.height, info.distortion_model,
            list(info.d), list(info.k), list(info.r), list(info.p), info.binning_x,
            info.binning_y, roi.x_offset, roi.y_offset, roi.width, roi.height, roi.do_rectify]
    return hashlib.sha256(json.dumps(data, allow_nan=False).encode()).hexdigest()


def xyz(depth, info):
    # Astra PinHoleCameraModel의 rectified P를 사용한다. 지원하지 않는 ROI, binning은 오류로 처리한다.
    # 광학 좌표는 X 오른쪽·Y 아래·Z 전방. 깊이 0 mm는 세 XYZ 성분 모두 NaN이다.
    if (depth.width, depth.height, depth.encoding) != (640, 400, '16UC1'):
        raise ValueError('DEPTH_FORMAT')
    if ((info.width, info.height) != (640, 400) or not depth.header.frame_id
            or depth.header.frame_id != info.header.frame_id
            or stamp_ns(depth.header) != stamp_ns(info.header)):
        raise ValueError('CAMERA_INFO_MISMATCH')
    if (info.binning_x not in (0, 1) or info.binning_y not in (0, 1)
            or any((info.roi.x_offset, info.roi.y_offset, info.roi.width, info.roi.height))
            or info.roi.do_rectify):
        raise ValueError('UNSUPPORTED_CALIBRATION')
    fx, fy, cx, cy = (info.p[i] for i in (0, 5, 2, 6))
    if (not all(map(math.isfinite, (fx, fy, cx, cy))) or min(fx, fy) <= 0
            or info.p[3] != 0 or info.p[7] != 0):
        raise ValueError('INVALID_INTRINSICS')
    if (depth.step < depth.width * 2 or depth.step % 2
            or len(depth.data) != depth.step * depth.height):
        raise ValueError('DEPTH_BUFFER_SIZE')
    version = camera_version(info)
    raw = np.ndarray((depth.height, depth.width), dtype='>u2' if depth.is_bigendian else '<u2',
                     buffer=bytes(depth.data), strides=(depth.step, 2))
    mm = raw.astype(np.float32)
    # Astra C++와 같은 float32 연산 순서로 projection을 계산한다.
    u = np.arange(depth.width, dtype=np.float32) - np.float32(cx)
    v = np.arange(depth.height, dtype=np.float32) - np.float32(cy)
    scale = np.float32(0.001)
    cloud = np.zeros((depth.height, depth.width, 4), dtype='<f4')
    cloud[..., 0] = u * mm * (scale / np.float32(fx))
    cloud[..., 1] = v[:, None] * mm * (scale / np.float32(fy))
    cloud[..., 2] = mm * scale
    cloud[raw == 0, :3] = np.nan
    return cloud, version


def normalized(scan, normalize):
    # 실차 normalizer의 최근접 빔 선택을 그대로 사용한다. SLAM용과 원본 장애물용 경로를 분리한다.
    if (not scan.header.frame_id or len(scan.ranges) < 2 or not math.isfinite(scan.angle_min)
            or not math.isfinite(scan.angle_increment) or scan.angle_increment <= 0):
        raise ValueError('INVALID_SCAN')
    return normalize(scan.angle_min, scan.angle_increment, list(scan.ranges),
                     list(scan.intensities), scan.scan_time)


# [V3 구조 정리 2026-11-29] Fence는 "데이터 유효성 + 주행 차단"만 맡는다. 프로세스 수명은 맡지 않는다(종료하지 않는다).
# 회복 가능한 끊김: 차단 → 재동기(끊김 시각 이전 표본은 PRE_EPOCH로 폐기) → 필수 입력(scan·odom·tf)이 모두 새로 들어오면
#   연속성 세대(identity[1])를 +1 하고 다시 연다. 세대가 바뀌므로 이전 arm·목표는 게이트의 identity 결속으로 무효가 된다.
# 회복 불가: 보정·프레임·TF 권한·Edge 부팅 변경 등. 차단을 유지하고 표본도 버린다(무효 데이터 미사용). 프로세스·지도는 남는다.
RECOVERABLE = ('EDGE_HEARTBEAT_LOST', 'EDGE_INPUT_STALE', 'EDGE_DISCONNECTED', 'EDGE_SESSION_CHANGED')
REQUIRED_STREAMS = ('scan', 'odom', 'tf')


class Fence:
    """세션 결속·표본 유효성·주행 차단. identity = (센서 세션 ID, 연속성 세대). 연속성 세대는 1부터, 회복할 때마다 +1."""
    def __init__(self):
        self.identity = None
        self.boot_id = None
        self.since_ns = 0
        self.block = 'WAIT_EDGE_SESSION'
        self.last = {}
        self.calibration = None
        self.guard = None              # 마지막으로 받은 D2 센서 세대 (session_id, epoch, since_ns, boot_id)
        self.continuity = 0
        self.connected = False
        self.heartbeat_ok = False
        self.resync_since = None       # 재동기 중이면 그 시작 기준 stamp
        self.interruptions = {}        # 사유별 끊김 횟수(관측용)

    def edge_state(self, event, now_ns=None):
        session, epoch, since = (event.get(k) for k in ('session_id', 'epoch', 'since_ns'))
        boot = event.get('boot_id')
        if ((boot is not None and (not isinstance(boot, str) or not boot))
                or not isinstance(session, str) or not session or type(epoch) is not int or epoch < 1
                or type(since) is not int or since <= 0 or type(event.get('connected')) is not bool):
            raise ValueError('INVALID_EDGE_STATE')
        self.heartbeat_ok = True
        self.connected = event['connected']
        guard = (session, epoch, since, boot)
        if self.identity is None:
            if self.connected and self.block == 'WAIT_EDGE_SESSION':   # 첫 세대: 이전과 같이 바로 연다
                self.guard, self.boot_id, self.since_ns = guard, boot, since
                self.continuity = 1
                self.identity = (session, 1)
                self.block = None
            return self.block is None
        if self.hard_blocked():
            return False
        if self.guard is not None and boot != self.guard[3]:
            # Edge Gate 부팅이 바뀌었다: 이 Fence가 받은 표본과 새 부팅 이후 표본의 연속성을 보장할 근거가 없다 → 회복 불가 차단
            self.stop('EDGE_BOOT_CHANGED')
            return False
        if not self.connected:
            self.stop('EDGE_DISCONNECTED')
        elif guard != self.guard:
            self.stop('EDGE_SESSION_CHANGED')
            self.guard, self.since_ns = guard, max(since, self.since_ns)
            self.resync_since = max(self.resync_since or 0, since)
        return self.block is None

    def hard_blocked(self):
        return self.block not in (None, 'WAIT_EDGE_SESSION') and self.block not in RECOVERABLE

    def stop(self, reason, now_ns=None):
        """차단. 회복 가능한 사유면 재동기를 시작한다(재동기 기준 = 지금까지 본 마지막 시각과 now 중 큰 값). 첫 사유를 보존한다."""
        if self.identity is None or self.block == 'WAIT_EDGE_SESSION':
            if self.block in (None, 'WAIT_EDGE_SESSION') and reason not in RECOVERABLE:
                self.block = reason
            return
        if reason in ('EDGE_HEARTBEAT_LOST',):
            self.heartbeat_ok = False
        if self.hard_blocked():
            return
        if reason not in RECOVERABLE:
            self.block = reason                    # 회복 가능 차단 중이어도 회복 불가 사유가 오면 그쪽으로 굳힌다
            self.resync_since = None
            return
        if self.block is None:
            self.block = reason
            self.interruptions[reason] = self.interruptions.get(reason, 0) + 1
            base = max([self.since_ns] + list(self.last.values()) + ([now_ns] if now_ns else []))
            self.resync_since = max(self.resync_since or 0, base)
            self.since_ns = max(self.since_ns, self.resync_since)

    def _maybe_reopen(self):
        """재동기 완료 조건: 연결·하트비트 정상, 필수 입력이 모두 재동기 기준 뒤의 표본으로 들어옴."""
        if (self.block in RECOVERABLE and self.connected and self.heartbeat_ok and self.resync_since is not None
                and all(self.last.get(k, 0) >= self.resync_since for k in REQUIRED_STREAMS)):
            self.continuity += 1
            self.identity = (self.guard[0], self.continuity)
            self.block = None
            self.resync_since = None

    def accept(self, stream, stamp, now, limit, future_ns=20_000_000):
        if self.block and (self.block not in RECOVERABLE or self.resync_since is None
                           or not self.connected or not self.heartbeat_ok):
            # 시작 전·회복 불가·연결이나 하트비트가 아직 정상이 아님: 표본을 쓰지 않는다. 끊긴 동안 도착한 표본이 재개 조건을
            # 미리 채우지 않게 한다(2026-11-29 시험에서 발견: 하트비트 없는 동안의 tf 표본으로 너무 일찍 다시 열림).
            return self.block
        if stamp < self.since_ns:
            return 'PRE_EPOCH'
        if now - stamp > limit:
            return 'STALE'
        if stamp - now > future_ns:
            return 'FUTURE'
        if stamp <= self.last.get(stream, 0):
            return 'NON_MONOTONIC'
        self.last[stream] = stamp
        if self.block:                             # 재동기 중: 개별 검사를 통과한 새 표본만 받고, 필수 입력이 다 오면 다시 연다
            self._maybe_reopen()
        return None
