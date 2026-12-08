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


class Fence:
    """세션은 그래프 1회에 고정한다. 재연결·모드 교체 시 프로세스 재시작으로 남은 목표를 폐기한다."""
    def __init__(self):
        self.identity = None
        self.boot_id = None
        self.since_ns = 0
        self.block = 'WAIT_EDGE_SESSION'
        self.last = {}
        self.calibration = None

    def edge_state(self, event):
        session, epoch, since = (event.get(k) for k in ('session_id', 'epoch', 'since_ns'))
        boot = event.get('boot_id')
        if ((boot is not None and (not isinstance(boot, str) or not boot))
                or not isinstance(session, str) or not session or type(epoch) is not int or epoch < 1
                or type(since) is not int or since <= 0 or type(event.get('connected')) is not bool):
            raise ValueError('INVALID_EDGE_STATE')
        if self.block not in (None, 'WAIT_EDGE_SESSION'):
            return False
        if self.identity is None and event['connected']:
            self.identity = (session, epoch)
            self.boot_id = boot
            self.since_ns = since
            self.block = None
        elif self.identity is not None and (not event['connected'] or self.identity != (session, epoch)
                                           or since != self.since_ns or boot != self.boot_id):
            self.stop('RESTART_REQUIRED')
        return self.block is None

    def stop(self, reason):
        # 재연결 heartbeat만으로 기존 Nav2/Frontier 작업을 재개하지 않는다.
        if self.block in (None, 'WAIT_EDGE_SESSION'):
            self.block = reason

    def accept(self, stream, stamp, now, limit, future_ns=20_000_000):
        if self.block:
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
        return None
