"""D2 Central 수신 어댑터의 *판정 로직*(ROS 없음, 단위 시험 가능) — Edge 센서 스트림을 D3 staging(/d3/edge/*)에 넘기기 전의 관문.

무엇: D3 의 `Fence`(central_core.py)는 /d3/edge/session JSON {session_id:str, epoch:int≥1, since_ns:int>0, connected:bool, boot_id:str}
      과 스트림별 stamp 단조·나이·미래 검사만 한다. 같은 시간대의 *이전 세대 메시지*는 stamp 만으로 구별할 수 없다(D3 D2_D4_INTERFACE.md).
      그래서 D2 가 넘기기 전에 아래를 책임진다.
  1. 세대(epoch) 관리: Edge boot_id 가 바뀌거나, 하트비트가 gap_s 이상 끊겼다 복구되면 *새 센서 세대*를 시작한다(epoch+1, since_ns 갱신).
     새 세대의 첫 backlog_hold_s 초 동안 들어온 표본은 버린다(재접속 직후 도착하는 오래된 큐 내용 = 재연결 backlog 차단).
  2. 시계 근거: Central 과 Edge 는 서로 다른 호스트 시계다. 시계 오프셋 근거(chrony 등)가 없으면 connected=false 로 *차단*한다
     (assume_synced=True 는 같은 호스트·가상망 시험 전용). 원본 stamp 는 절대 고치지 않는다.
  3. CameraInfo 지문 고정: 세션(세대) 안에서 D/K/R/P·크기·ROI·binning·frame_id 가 바뀌면 차단(CAMERA_INFO_CHANGED).
  4. LDC1 헤더 검증(픽셀 복원은 D3 디코더의 일): magic·버전·코덱 허용 목록·640×400 16UC1(raw_len=512000)·payload 길이 일치·헤더 CRC32.
  5. TF: odom→base_footprint(Edge relay 가 유일한 writer)만 통과. 그 외 동적 TF·PointCloud 는 통과시키지 않는다(raw PointCloud 를 Tailscale 로 보내지 않음).
  6. 센서 복구 ≠ 주행 권한: 이 어댑터는 *어떤 승인도 만들거나 복원하지 않는다*. 세대가 바뀌면 상태 JSON 의 motion_authority 를 항상 'NONE' 으로 둔다.
단위: stamp·since_ns 는 ns(정수). 시간 now_mono 는 초(단조 시계).
한계: boot_id 는 Edge 가 EdgeHeartbeat 로 알려주는 값만 신뢰한다(인증 아님). Edge 가 boot_id 없이 보내는 호환 입력은 'boot_id 누락'으로 표시(D5 연결 시험은 boot_id 필수).
"""
from __future__ import annotations
import struct
import zlib
from dataclasses import dataclass, field
from typing import Any, Dict, Optional

LDC_HDR = struct.Struct('<4sBBBBIIIIIIII')            # 40 B: magic ver codec enc flags w h orig_step raw_len payload_len crc_pix reserved crc_hdr
# depthcodec.CODECS = [raw, rvl, png1, png3, lz4, zstd1, zstd3, shuf_zstd1] 의 인덱스가 코덱 id. D2 프로파일은 C++ 코덱이 지원하는 Zstd3·Zstd1·RVL 만 허용(raw 는 Tailscale 구간 금지).
LDC_CODEC_ALLOWED = {1: 'rvl', 5: 'zstd1', 6: 'zstd3'}
ODOM_TF = ('odom', 'base_footprint')
# [Depth] 카메라 내부의 **고정** 변환(자식 → 부모) 허용 목록. 실차 드라이버(Astra)는 이것을 /tf_static이 아니라 동적 /tf로 낸다.
#   Central은 동적 TF를 odom→base_footprint 하나만 받으므로, 여기 있는 것만 골라 정적 TF로 바꿔 전달한다.
#   자식마다 부모는 하나다: 실차는 camera_color_frame을 camera_link와 camera_depth_frame 두 부모로 내는데(값 같음) 뒤쪽만 쓴다.
CAMERA_FIXED_TF = {'camera_depth_frame': 'camera_link', 'camera_color_frame': 'camera_depth_frame',
                   'camera_depth_optical_frame': 'camera_depth_frame', 'camera_color_optical_frame': 'camera_color_frame'}
CAMERA_TF_TOLERANCE = 1e-4                # [m 또는 사원수 성분] 이보다 작은 흔들림은 같은 값으로 본다


@dataclass
class Config:
    gap_s: float = 1.0               # 하트비트가 이만큼 끊기면 연결 상실로 보고 복구 시 새 세대
    backlog_hold_s: float = 1.0      # 새 세대 직후 표본 폐기 구간(재연결 backlog)
    assume_synced: bool = False      # 같은 호스트·가상망 시험에서만 True. False 이면 clock_offset_ns 가 있어야 connected
    depth_w: int = 640; depth_h: int = 400; depth_raw_len: int = 640 * 400 * 2
    codec_ids: Dict[int, str] = field(default_factory=lambda: dict(LDC_CODEC_ALLOWED))
    # D3 Fence가 stamp를 Central 시계와 직접 비교할 때 허용하는 미래 한계(central_core.Fence.accept future_ns=20 ms)와 같은 값.
    # 시계 근거(|오프셋|+불확실도)가 이보다 크면 센서가 FUTURE로 버려지므로 세션 단계에서 이유를 밝히고 닫는다. 값을 늘리는 설정은 두지 않는다.
    clock_limit_ns: int = 20_000_000


class StagingGuard:
    def __init__(self, cfg: Optional[Config] = None):
        self.cfg = cfg or Config()
        self.boot_id: Optional[str] = None
        self.epoch = 0
        self.since_ns = 0
        self.connected = False
        self.last_hb = None
        self.hold_until = 0.0
        self.clock_offset_ns: Optional[int] = None          # Edge 시계 - Central 시계 [ns] (+면 LIMO가 앞섬)
        self.clock_uncertainty_ns: Optional[int] = None     # 그 측정의 불확실도(±) [ns]
        self.caminfo_fp: Optional[tuple] = None
        self.block: Optional[str] = None            # 세대 안에서 확정된 차단 사유(복구하려면 새 세대 = 어댑터 재시작)
        self.count: Dict[str, int] = {}
        self.last_stamp: Dict[str, int] = {}

    # ---- 입력: Edge 하트비트 ----
    def on_heartbeat(self, now_mono: float, now_ns: int, boot_id: Optional[int], edge_state: int) -> None:
        bid = None if boot_id is None else str(boot_id)
        gap = self.last_hb is not None and (now_mono - self.last_hb) > self.cfg.gap_s
        self.last_hb = now_mono
        if self.boot_id is None or (bid != self.boot_id) or gap:
            self._new_epoch(now_mono, now_ns, bid, 'FIRST' if self.boot_id is None else ('BOOT_CHANGED' if bid != self.boot_id else 'LINK_GAP'))
        self.connected = self.block is None and self.clock_problem() is None
        self.edge_state = edge_state

    def clock_problem(self) -> Optional[str]:
        """시계 근거가 없거나 Fence 한계 밖이면 사유를, 쓸 수 있으면 None을 돌려준다(fail-closed).
        오프셋 값은 stamp를 고치는 데 쓰지 않는다: 알려 줘도 D3 Fence의 비교 결과는 바뀌지 않으므로, 한계 안일 때만 연결한다."""
        if self.cfg.assume_synced:
            return None                                     # 같은 호스트 시험 전용
        if self.clock_offset_ns is None or self.clock_uncertainty_ns is None:
            return 'CLOCK_OFFSET_UNKNOWN'
        if self.clock_uncertainty_ns < 0 or abs(self.clock_offset_ns) + self.clock_uncertainty_ns > self.cfg.clock_limit_ns:
            return 'CLOCK_OFFSET_EXCEEDS_LIMIT'
        return None

    def heartbeat_lost(self, now_mono: float) -> bool:
        """주기 호출: 마지막 하트비트가 gap_s 보다 오래됐으면 연결 상실로 표시(복구 시 새 세대가 시작됨)."""
        lost = self.last_hb is None or (now_mono - self.last_hb) > self.cfg.gap_s
        if lost: self.connected = False
        return lost

    def _new_epoch(self, now_mono: float, now_ns: int, bid: Optional[str], why: str) -> None:
        self.epoch += 1; self.boot_id = bid; self.since_ns = now_ns; self.hold_until = now_mono + self.cfg.backlog_hold_s
        self.caminfo_fp = None; self.last_stamp = {}; self.block = None; self.count['epoch_start_' + why] = self.count.get('epoch_start_' + why, 0) + 1

    def clock_epoch(self, now_mono: float, now_ns: int) -> bool:
        """[T-A] 시계가 다시 증명된 뒤 **새 센서 세대**를 시작한다. 닫혀 있던 동안(증명 안 된 시계로) 찍힌 표본이 늦게 와도 쓰지 않는다.

        now_ns는 Edge 시계의 '지금' 추정(Central 벽시각 + 측정 오프셋). 추정 오차가 한도(20 ms) 안이므로 한도만큼 뒤로 잡아,
        다시 열기 전에 찍힌 표본이 새 세대에 들어오지 못하게 한다(대신 첫 20 ms 안의 새 표본은 버린다).
        시계와 무관한 차단(CameraInfo 변경 등)은 지우지 않는다. Central Fence는 epoch가 바뀐 세션을 새 세션으로 보고 재동기하며
        연속성 세대가 올라가 이전 arm·목표는 무효가 된다. 다음 정상 하트비트 전까지는 연결로 보지 않는다.
        """
        if self.boot_id is None or now_ns <= 0:
            return False
        keep = self.block
        self._new_epoch(now_mono, now_ns + self.cfg.clock_limit_ns, self.boot_id, 'CLOCK_REPROVED')
        self.block, self.connected = keep, False
        return True

    # ---- 입력: 표본 ----
    def accept(self, stream: str, now_mono: float, stamp_ns: int) -> Optional[str]:
        """None 이면 통과, 문자열이면 폐기 사유."""
        if self.block: return self._rej(stream, self.block)
        if not self.connected: return self._rej(stream, 'NOT_CONNECTED' if self.last_hb is not None else 'NO_HEARTBEAT')
        if now_mono < self.hold_until: return self._rej(stream, 'RECONNECT_BACKLOG_HOLD')
        if stamp_ns < self.since_ns: return self._rej(stream, 'PRE_EPOCH')                 # 이 세대 시작보다 이른 stamp = 이전 세대 내용
        if stamp_ns <= self.last_stamp.get(stream, 0): return self._rej(stream, 'NON_MONOTONIC')
        self.last_stamp[stream] = stamp_ns; self.count[stream + '_ok'] = self.count.get(stream + '_ok', 0) + 1
        return None

    def check_camera_info(self, fp: tuple) -> Optional[str]:
        """fp = (frame_id, width, height, tuple(D), tuple(K), tuple(R), tuple(P), roi, binning). 세대 안에서 첫 값에 고정."""
        if self.caminfo_fp is None: self.caminfo_fp = fp; return None
        if fp != self.caminfo_fp: self.block = 'CAMERA_INFO_CHANGED'; return self._rej('camera_info', self.block)
        return None

    def check_ldc_header(self, data: bytes) -> Optional[str]:
        c = self.cfg
        if len(data) < LDC_HDR.size: return self._rej('ldc', 'LDC_SHORT')
        magic, ver, codec, enc, flags, w, h, step, raw_len, payload_len, crc_pix, reserved, crc_hdr = LDC_HDR.unpack_from(data)
        if magic != b'LDC1' or ver != 1: return self._rej('ldc', 'LDC_MAGIC_VERSION')
        if codec not in c.codec_ids: return self._rej('ldc', 'LDC_CODEC_NOT_ALLOWED')
        if (w, h) != (c.depth_w, c.depth_h) or raw_len != c.depth_raw_len: return self._rej('ldc', 'LDC_SIZE_NOT_PROFILE')
        if payload_len + LDC_HDR.size != len(data): return self._rej('ldc', 'LDC_LENGTH_MISMATCH')
        if reserved != 0: return self._rej('ldc', 'LDC_RESERVED')
        if zlib.crc32(data[:36]) & 0xffffffff != crc_hdr: return self._rej('ldc', 'LDC_HEADER_CRC')
        return None

    def tf_allowed(self, parent: str, child: str, is_static: bool) -> bool:
        """동적 TF 는 Edge relay 의 odom→base_footprint 만. static 은 상위(인증·선택한 구성)가 정한 것만 — 여기서는 통과(내용 선별은 D5 점검)."""
        ok = is_static or (parent, child) == ODOM_TF
        if not ok: self.count['tf_rejected'] = self.count.get('tf_rejected', 0) + 1
        return ok

    @staticmethod
    def camera_fixed_tf(parent: str, child: str) -> bool:
        """[Depth] 동적 /tf로 온 변환이 카메라의 고정 변환(허용 목록의 부모-자식 쌍)인가."""
        return CAMERA_FIXED_TF.get(child) == parent

    def _rej(self, stream: str, why: str) -> str:
        k = f'{stream}_rej_{why}'; self.count[k] = self.count.get(k, 0) + 1; return why

    # ---- 출력: D3 /d3/edge/session JSON ----
    def session_json(self) -> Optional[Dict[str, Any]]:
        if self.epoch == 0 or self.since_ns <= 0: return None
        d = {'session_id': f'edge-{self.boot_id or "noboot"}', 'epoch': self.epoch, 'since_ns': self.since_ns, 'connected': bool(self.connected and not self.block)}
        if self.boot_id is not None: d['boot_id'] = self.boot_id
        return d

    def status(self) -> Dict[str, Any]:
        return {'epoch': self.epoch, 'boot_id': self.boot_id, 'connected': self.connected, 'block': self.block, 'clock_basis': 'assumed_synced' if self.cfg.assume_synced else ('offset_known' if self.clock_offset_ns is not None else 'UNKNOWN'), 'clock_problem': self.clock_problem(),
                'motion_authority': 'NONE', 'counts': dict(self.count)}
