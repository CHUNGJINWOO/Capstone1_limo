"""지도 체크포인트 A안 — 저장·검증·확정·보존 규칙(ROS 없음).

[왜 필요한가]
  A3 Gazebo 분석에서 LiDAR·F4가 약 0.5 s만 끊겨도 D3 fence가 Central 그래프(SLAM 포함)를 닫았다. 기존 저장은 운영자의
  PAUSE/STOP 뒤에만 가능하고 pose graph를 저장하지 않으므로, 저장 전에 두절되면 지도를 모두 잃는다.
  체크포인트는 맵핑 중 주기적으로 '그때까지의 지도'를 별도 파일로 남겨, 그래프가 죽어도 마지막 정상본이 디스크에 남게 한다.

[바꾸지 않는 것 — 안전 계약]
  - 속도 명령, 승인(arm), 래치, 센서 fence, 기존 PAUSE/STOP 저장 경로를 건드리지 않는다.
  - 체크포인트를 읽는 기능은 '어느 파일이 마지막 정상본인가'만 알려 준다. 지도 불러오기·위치 확정·주행 승인·임무 재개는 하지 않는다.

[원자성 — 부분 저장이 정상본이 되지 않게 하는 방법]
  1) 매 시도는 새 폴더 ckpt_NNNNNN.staging 에 쓴다(기존 확정본은 열지도 않는다).
  2) 모든 파일이 검증되면 manifest.json을 쓰고 fsync한 뒤, 폴더 이름을 ckpt_NNNNNN 으로 바꾼다(같은 파일시스템의 rename은 원자적).
  3) 포인터 파일(LATEST*.json)은 임시 파일 + os.replace(원자적)로 갱신한다. 포인터가 낡거나 깨져도 reader는 폴더를 직접 훑어
     검증하므로 확정본을 찾는다.
  4) 실패·강제 종료로 남은 .staging 폴더는 **지우지 않고** 상태만 기록한다(사후 분석, 그리고 삭제 코드가 정상본을 지울 위험 제거).

[검증 — '저장 성공'을 파일 내용으로 확인]
  - raster(PGM·YAML): map_saver가 어느 순간의 /map을 저장했는지 모르므로, 저장 구간에 관측한 /map 버전들 중 하나와 칸 분류가
    **정확히 같아야** 한다(같은 크기·해상도·원점, free_thresh 0.196). 일치하는 버전이 없으면 부분·손상·낡은 파일로 보고 거부.
  - pose graph: slam_toolbox의 boost binary archive 두 파일(.posegraph, .data). 머리표('serialization::archive')와 크기 > 머리표,
    그리고 서비스 결과 코드 0. (boost binary에는 끝 표식·체크섬이 없어 중간 손상은 해시 기록 뒤의 변경만 검출한다.)

[시점 일관성]
  raster는 어떤 /map 버전, pose graph는 그 뒤 serialize 시점의 그래프다. 저장 구간 동안 /map이 바뀌지 않고 로봇이 거의 움직이지
  않았으면 CONSISTENT, 아니면 TIME_SKEWED로 표시한다(pose graph가 raster보다 새로울 수 있음). 판단 재료(변경 횟수·이동량·시간차)를
  manifest에 남긴다. SLAM을 멈춰 일관성을 강제하지 않는다(맵핑 동작을 바꾸지 않는다는 조건).

단위: 시간 [s](벽시각은 time.time, 간격은 time.monotonic), 거리 [m], 각 [rad], 해상도 [m/칸], 크기 [byte].
"""
from __future__ import annotations

import errno
import hashlib
import json
import math
import os
import re
import shutil
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np
import yaml

SCHEMA = 'limo.map_checkpoint/2'
# /2: 확정 전 앵커 필수 + pose_graph_observed·localization_evidence·integrity.yaml_origin_error_m·times.graph_wait_s.
# /1(앵커 없는 이전 저장본)은 파일 검증·지도 보기·등록만 가능하고 pose graph 복구에는 쓰지 않는다. 기존 저장본을 고쳐 쓰지 않는다.
LEGACY_SCHEMAS = ('limo.map_checkpoint/1',)
GRAPH_NODES_MAX = 5000                    # manifest에 정점 위치를 남기는 상한(약 125 KiB). 넘으면 개수만 남긴다
FILES = {'yaml': 'map.yaml', 'pgm': 'map.pgm', 'posegraph': 'graph.posegraph', 'data': 'graph.data'}
FREE_THRESH = 0.196              # 기존 map_save_worker·목표 게이트 저장과 같은 값. 0.25면 미탐색(205)이 다시 읽을 때 자유 공간이 된다
BOOST_MAGIC = struct.pack('<Q', 22) + b'serialization::archive'     # boost binary archive 머리표(실제 slam_toolbox 파일에서 확인)
SESSION_RE = re.compile(r'^[A-Za-z0-9_-]{1,64}$')
CKPT_RE = re.compile(r'^ckpt_(\d{6})(\.staging)?$')
MOVE_TOL_M = 0.05                # 저장 구간 동안 이보다 적게 움직였으면 '정지에 가까움'
ROT_TOL_RAD = 0.05
ANCHOR_SCHEMA = 'd5-map-checkpoint-anchor/1'
# ---- pose graph 상태 기록(복구 검증의 비교 기준) ----
# slam_toolbox가 map_update_interval마다 내는 그래프 시각화. 설치본 libtoolbox_common.so의 문자열로 토픽·namespace 이름을 확인했고,
# 실제 메시지 구성(마커 하나 = 정점 하나)은 **런타임 미확인**이다. 형식이 다르면 개수가 맞지 않아 복구 검증이 실패 쪽으로 판정한다.
GRAPH_TOPIC = '/slam_toolbox/graph_visualization'
GRAPH_NODE_NS = 'slam_toolbox'            # 정점 마커 namespace(좌표 m, map 좌표계)
GRAPH_EDGE_NS = 'slam_toolbox_edges'      # 간선 마커 namespace
GRAPH_MAX_AGE_S = 5.0                     # 저장 전 기준으로 쓸 수 있는 메시지의 최대 나이 [s]
GRAPH_SETTLE_S = 0.2                      # serialize가 끝난 뒤 이 시간 이후에 도착한 메시지만 '저장 뒤' 기준으로 쓴다 [s]
GRAPH_WAIT_S = 2.5                        # '저장 뒤' 메시지를 기다리는 상한 [s]. 넘으면 기록 없이 저장은 계속한다
# ---- 위치추정 이상 단서(자동 판정은 '의심'으로만 내린다. 단서가 없다고 정상이라고 하지 않는다) ----
HINT_ALWAYS = ('STALL', 'ICP_DEGRADED')                                      # 래치되는 이상: 맵핑 상태와 무관하게 기록
HINT_WHILE_MAPPING = ('LOCALIZATION_INVALID', 'COVARIANCE_HIGH', 'TF_STALE')  # 시작 직후의 일시 상태를 빼려고 맵핑 중에만
MAPPING_ACTIVE = ('RUNNING', 'PAUSE_REQUESTED', 'STOP_REQUESTED')
RESTORE_POLICY = ('NO_AUTO_RESTORE: 이 파일은 지도 보존용이다. 자동 불러오기·주행 승인·임무 재개를 하지 않는다. '
                  '다시 쓰려면 새 Central 세션에서 운영자가 지도를 지정하고 위치를 확정한 뒤 새 승인을 해야 한다.')


class CheckpointError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__('%s: %s' % (code, message))
        self.code, self.message = code, message


# ---------------------------------------------------------------- 지도 표현
@dataclass(frozen=True)
class Grid:
    """/map(nav_msgs/OccupancyGrid) 한 버전. data는 int8 원본 바이트(행 우선, 첫 행이 +y 아래쪽)."""
    width: int
    height: int
    resolution: float
    origin: Tuple[float, float, float]
    frame_id: str
    stamp_ns: int
    data: bytes
    received_mono: float = 0.0

    @property
    def digest(self) -> str:
        h = hashlib.sha256()
        h.update(struct.pack('<IIdddd', self.width, self.height, self.resolution, *self.origin))
        h.update(self.frame_id.encode())
        h.update(self.data)
        return h.hexdigest()

    def classes(self) -> np.ndarray:
        """-1 미지, 0 자유, 1 점유. map_saver trinary(free 0.196, occupied 0.65) 규칙: 중간값은 미지로 저장된다."""
        a = np.frombuffer(self.data, dtype=np.int8).astype(np.int16).reshape(self.height, self.width)
        c = np.full(a.shape, -1, dtype=np.int8)
        c[(a >= 0) & (a <= int(FREE_THRESH * 100))] = 0
        c[a >= 65] = 1
        return c


class GridHistory:
    """최근 /map 버전을 보관(스레드 안전). 저장 구간에 어떤 버전들이 있었는지 알아야 raster를 검증할 수 있다."""

    def __init__(self, maxlen: int = 64):
        self._items: 'deque[Grid]' = deque(maxlen=maxlen)
        self._lock = threading.Lock()

    def add(self, grid: Grid) -> None:
        with self._lock:
            if not self._items or self._items[-1].digest != grid.digest:
                self._items.append(grid)

    def latest(self) -> Optional[Grid]:
        with self._lock:
            return self._items[-1] if self._items else None

    def since(self, digest: str) -> List[Grid]:
        """digest 버전부터 최신까지. 이미 밀려났으면 전체(검증은 일치하는 것이 있어야만 통과하므로 안전)."""
        with self._lock:
            items = list(self._items)
        for i, g in enumerate(items):
            if g.digest == digest:
                return items[i:]
        return items


def _os_code(exc: OSError) -> str:
    """운영체제 오류를 운영자가 읽을 코드로. 공간 부족(ENOSPC)·할당량 초과(EDQUOT)는 DISK_FULL."""
    return 'DISK_FULL' if exc.errno in (errno.ENOSPC, errno.EDQUOT) else 'IO_ERROR'


# ---------------------------------------------------------------- 파일 검증
def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def read_pgm(path: Path) -> np.ndarray:
    """P5 PGM(maxval 255)을 엄격히 읽는다. 화소 수가 모자라거나 남으면 오류(잘린 파일 검출)."""
    raw = Path(path).read_bytes()
    tokens, i = [], 0
    while len(tokens) < 4:
        while i < len(raw) and raw[i:i + 1].isspace():
            i += 1
        if raw[i:i + 1] == b'#':
            end = raw.find(b'\n', i)
            if end < 0:
                raise CheckpointError('PGM_INVALID', 'comment without end')
            i = end + 1
            continue
        j = i
        while j < len(raw) and not raw[j:j + 1].isspace():
            j += 1
        if j == i:
            raise CheckpointError('PGM_INVALID', 'truncated header')
        tokens.append(raw[i:j])
        i = j
    if tokens[0] != b'P5':
        raise CheckpointError('PGM_INVALID', 'not P5')
    try:
        w, h, maxval = (int(t) for t in tokens[1:4])
    except ValueError as exc:
        raise CheckpointError('PGM_INVALID', 'bad header numbers') from exc
    body = raw[i + 1:]
    if maxval != 255 or w <= 0 or h <= 0 or len(body) != w * h:
        raise CheckpointError('PGM_INVALID', 'size %dx%d maxval %d body %d' % (w, h, maxval, len(body)))
    return np.frombuffer(body, dtype=np.uint8).reshape(h, w)


def read_raster(directory: Path) -> Tuple[np.ndarray, float, Tuple[float, float, float]]:
    """PGM·YAML → (칸 분류 -1/0/1, 해상도 [m/칸], 원점 (x, y, yaw)). 분류 배열의 첫 행은 y가 가장 작은 쪽(OccupancyGrid 순서)."""
    try:
        meta = yaml.safe_load((directory / FILES['yaml']).read_text())
        assert isinstance(meta, dict)
        origin = [float(v) for v in meta['origin']]
        res = float(meta['resolution'])
        free, occ, negate = float(meta['free_thresh']), float(meta['occupied_thresh']), int(meta.get('negate', 0))
    except (OSError, KeyError, TypeError, ValueError, AssertionError, yaml.YAMLError) as exc:
        raise CheckpointError('YAML_INVALID', '%s' % type(exc).__name__) from exc
    if meta.get('image') != FILES['pgm']:
        raise CheckpointError('YAML_INVALID', 'image must be %s, got %r' % (FILES['pgm'], meta.get('image')))
    if abs(free - FREE_THRESH) > 1e-6 or negate != 0:
        raise CheckpointError('YAML_INVALID', 'free_thresh %r negate %r' % (free, negate))
    img = np.flipud(read_pgm(directory / FILES['pgm'])).astype(np.float64)    # PGM 첫 행은 +y 위쪽 → 격자 순서로 뒤집음
    p = (255.0 - img) / 255.0                                                  # map_server와 같은 점유 확률 환산
    classes = np.full(img.shape, -1, dtype=np.int8)
    classes[p < free] = 0
    classes[p > occ] = 1
    return classes, res, (origin[0], origin[1], origin[2] if len(origin) > 2 else 0.0)


ORIGIN_ROUNDING_LIMIT_M = 100.0   # 3자리 반올림 값을 인정하는 관측 원점 절댓값 상한. 100 m 이상은 최대 0.5 m까지 어긋난다
ORIGIN_SAME_TOL_M = 1e-6          # 두 관측 원점을 '같은 원점'으로 볼 허용 차이(축별 절댓값). 소수 자리 반올림 비교는 쓰지 않는다


def origin_matches(saved: float, observed: float) -> bool:
    """YAML의 원점 값이 관측한 /map 원점을 map_saver가 저장한 것과 같은가.

    nav2 map_saver는 YAML 원점을 **유효숫자 3자리**로 쓴다(yaml-cpp Precision(3)). 원점 절댓값이 10 m 이상이면 최대 5 cm
    어긋난다(11-30 s3 기록: -16.5315 → -16.5). 0.01 m 이내(기존 조건)이거나, 관측 원점 절댓값이 100 m 미만이면서 저장기의
    반올림 결과와 정확히 같은 값만 인정한다(허용 오차를 넓히지 않는다). 100 m 이상은 반올림 오차가 칸 여러 개라 거부한다.
    저장된 지도를 map_server로 불러오면 YAML의 반올림 값이 쓰이므로, 이 검사의 통과는 지도 정확도·주행 가능성의 확인이 아니다."""
    if not (math.isfinite(saved) and math.isfinite(observed)):      # NaN·Inf 원점은 거부
        return False
    if abs(saved - observed) < 0.01:
        return True
    return abs(observed) < ORIGIN_ROUNDING_LIMIT_M and abs(saved - float('%.3g' % observed)) < 1e-9


def verify_raster(directory: Path, candidates: List[Grid]) -> Grid:
    """PGM·YAML이 candidates 중 한 버전과 정확히 같은지 확인하고 그 버전을 돌려준다.

    비교하는 것: 칸 분류·크기·해상도·원점 x, y. 원점 yaw는 비교하지 않는다(기존 동작 그대로)."""
    classes, res, origin = read_raster(directory)
    def same_content(g):
        return classes.shape == (g.height, g.width) and abs(res - g.resolution) < 1e-6 and np.array_equal(classes, g.classes())

    matches = [g for g in candidates if same_content(g)
               and origin_matches(origin[0], g.origin[0]) and origin_matches(origin[1], g.origin[1])]
    if not matches:
        raise CheckpointError('RASTER_MISMATCH', 'saved map matches none of %d observed /map versions' % len(candidates))
    # 반올림으로만 일치하는 후보가 끼어 있고 원점이 서로 다른 후보가 둘 이상이면, YAML만으로는 어느 /map을 저장했는지 알 수 없다.
    # 최신 것을 고르면 manifest에 다른 지도의 원점이 기록될 수 있으므로 거부한다(다음 주기에 다시 저장).
    rounded_only = any(abs(origin[i] - g.origin[i]) >= 0.01 for g in matches for i in (0, 1))
    spread = max(max(g.origin[i] for g in matches) - min(g.origin[i] for g in matches) for i in (0, 1))
    if rounded_only and spread > ORIGIN_SAME_TOL_M:
        raise CheckpointError('RASTER_ORIGIN_AMBIGUOUS', 'rounded YAML origin matches %d different /map origins' % len(matches))
    return matches[-1]                                                         # 최신 버전


def verify_posegraph(directory: Path) -> None:
    for key in ('posegraph', 'data'):
        p = directory / FILES[key]
        try:
            with open(p, 'rb') as f:
                head = f.read(len(BOOST_MAGIC))
            size = p.stat().st_size
        except OSError as exc:
            raise CheckpointError('POSEGRAPH_MISSING', '%s: %s' % (FILES[key], type(exc).__name__)) from exc
        if head != BOOST_MAGIC or size <= len(BOOST_MAGIC) + 8:
            raise CheckpointError('POSEGRAPH_INVALID', '%s header/size %d' % (FILES[key], size))


def file_records(directory: Path) -> Dict[str, Dict[str, Any]]:
    """네 파일의 크기·SHA-256. 없는 파일·빈 파일은 오류. 각 파일을 fsync해 확정 전에 디스크에 내려보낸다."""
    out = {}
    for key, name in FILES.items():
        p = directory / name
        if p.is_symlink() or not p.is_file():
            raise CheckpointError('FILE_MISSING', name)
        size = p.stat().st_size
        if size <= 0:
            raise CheckpointError('FILE_EMPTY', name)
        fd = os.open(p, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
        out[key] = {'name': name, 'size': size, 'sha256': sha256_file(p)}
    return out


# ---------------------------------------------------------------- 저장소(폴더 규칙)
def _fsync_dir(path: Path) -> None:
    fd = os.open(path, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


class CheckpointStore:
    """root/<central_session>/ckpt_NNNNNN[.staging]. 삭제 기능이 없다(보존 우선)."""

    def __init__(self, root: Path, write_json: Callable[[Path, Any], None]):
        self.root = Path(root).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.write_json = write_json                   # 기존 local_process.write_json(임시 파일 + fsync + os.replace) 재사용

    def free_bytes(self) -> int:
        return shutil.disk_usage(self.root).free

    def session_dir(self, session: str) -> Path:
        if not SESSION_RE.match(session or ''):
            raise CheckpointError('BAD_SESSION', repr(session)[:80])
        return self.root / session

    def _numbers(self, sdir: Path) -> List[Tuple[int, Path, bool]]:
        out = []
        if sdir.is_dir():
            for p in sdir.iterdir():
                m = CKPT_RE.match(p.name)
                if m and p.is_dir():
                    out.append((int(m.group(1)), p, bool(m.group(2))))
        return sorted(out)

    def begin(self, session: str) -> Path:
        """새 staging 폴더. 번호는 기존(확정·미완) 최대 + 1이라 어떤 기존 폴더도 다시 쓰지 않는다."""
        sdir = self.session_dir(session)
        sdir.mkdir(exist_ok=True)
        n = (self._numbers(sdir)[-1][0] + 1) if self._numbers(sdir) else 1
        for _ in range(100):
            staging = sdir / ('ckpt_%06d.staging' % n)
            if not (sdir / ('ckpt_%06d' % n)).exists():
                try:
                    staging.mkdir()
                    return staging
                except FileExistsError:
                    pass
            n += 1
        raise CheckpointError('NO_FREE_SLOT', str(sdir))

    def mark(self, staging: Path, status: str, code: str, detail: str) -> None:
        """실패·중단 상태 기록. 디스크가 가득 차 기록까지 실패해도 예외를 위로 던지지 않는다(정상본은 이미 안전)."""
        try:
            self.write_json(staging / 'status.json', {'status': status, 'code': code, 'detail': detail[:400], 't': time.time()})
        except OSError:
            pass

    def confirm(self, staging: Path, manifest: Dict[str, Any], consistent: bool) -> Path:
        final = staging.with_name(staging.name[:-len('.staging')])
        if final.exists():
            raise CheckpointError('TARGET_EXISTS', final.name)
        self.write_json(staging / 'manifest.json', manifest)       # manifest가 없는 폴더는 확정본이 아니다
        _fsync_dir(staging)
        self._write_anchor(staging, final, manifest)               # 앵커를 못 쓰면 여기서 예외 → 확정하지 않는다
        os.rename(staging, final)                                  # 원자적 확정 지점
        _fsync_dir(final.parent)
        pointer = {'dir': str(final), 'session': manifest['session']['central_session'], 't': manifest['times']['finished_wall'],
                   'consistency': manifest['consistency']['level']}
        for target in [final.parent / 'LATEST.json', self.root / 'LATEST.json'] \
                + ([final.parent / 'LATEST_CONSISTENT.json', self.root / 'LATEST_CONSISTENT.json'] if consistent else []):
            try:
                self.write_json(target, pointer)
            except OSError:
                pass                                               # 포인터는 편의일 뿐, reader는 폴더를 직접 검증한다
        return final

    def _write_anchor(self, staging: Path, final: Path, manifest: Dict[str, Any]) -> None:
        """확정 시점의 manifest 해시를 체크포인트 폴더 **밖**(세션/anchors/)에 남긴다.

        왜: manifest 안의 파일 해시만으로는 'manifest 자체가 확정 때와 같은가'를 알 수 없다. 앵커는 확정(rename) 전에 쓰므로
        확정본에는 항상 앵커가 있고, 앵커만 남고 rename이 실패한 경우는 확정본이 아니라서 쓰이지 않는다. 번호는 다시 쓰지 않는다.
        한계: 같은 디스크의 평문 기록이다. 우연한 손상·사후 수정을 검출할 뿐, 쓰기 권한이 있는 공격자를 막는 서명이 아니다."""
        raw = (staging / 'manifest.json').read_bytes()
        adir = final.parent / 'anchors'
        adir.mkdir(exist_ok=True)
        self.write_json(adir / (final.name + '.json'), {
            'schema': ANCHOR_SCHEMA, 'dir': final.name, 'session': manifest['session']['central_session'],
            'manifest_sha256': hashlib.sha256(raw).hexdigest(), 'manifest_bytes': len(raw),
            'finished_wall': manifest['times']['finished_wall']})
        _fsync_dir(adir)

    def recover(self) -> List[str]:
        """시작 시: 이전 프로세스가 강제 종료돼 남은 .staging에 INTERRUPTED를 적는다. 지우거나 이어 쓰지 않는다."""
        marked = []
        for sdir in sorted(p for p in self.root.iterdir() if p.is_dir()):
            for _, path, is_staging in self._numbers(sdir):
                if is_staging and not (path / 'status.json').exists():
                    self.mark(path, 'INTERRUPTED', 'PROCESS_ENDED', 'checkpoint process ended during this save; never resumed')
                    marked.append(str(path))
        return marked

    @staticmethod
    def verify(directory: Path) -> Dict[str, Any]:
        """확정본 재검증: manifest, 네 파일의 크기·해시, pose graph 머리표. 실패하면 CheckpointError."""
        directory = Path(directory)
        if directory.name.endswith('.staging'):
            raise CheckpointError('NOT_CONFIRMED', directory.name)
        try:
            manifest = json.loads((directory / 'manifest.json').read_text())
            assert manifest['schema'] in (SCHEMA,) + LEGACY_SCHEMAS and manifest['status'] == 'CONFIRMED'
            recorded = manifest['files']
            assert set(recorded) == set(FILES)
        except (OSError, ValueError, KeyError, TypeError, AssertionError) as exc:
            raise CheckpointError('MANIFEST_INVALID', type(exc).__name__) from exc
        actual = file_records(directory)
        for key in FILES:
            if actual[key]['size'] != recorded[key]['size'] or actual[key]['sha256'] != recorded[key]['sha256']:
                raise CheckpointError('HASH_MISMATCH', FILES[key])
        verify_posegraph(directory)
        return manifest

    def latest_valid(self, session: Optional[str] = None, consistent_only: bool = False) -> Tuple[Optional[Path], List[str]]:
        """가장 최근의 검증 통과 확정본과, 건너뛴(손상된) 폴더 목록. session이 없으면 모든 세션에서 manifest 완료 시각 기준."""
        sessions = [self.session_dir(session)] if session else [p for p in self.root.iterdir() if p.is_dir()]
        found, skipped = [], []
        for sdir in sessions:
            for _, path, is_staging in self._numbers(sdir):
                if not is_staging:
                    found.append(path)

        def finished(p: Path) -> float:
            try:
                return float(json.loads((p / 'manifest.json').read_text())['times']['finished_wall'])
            except (OSError, ValueError, KeyError, TypeError):
                return 0.0

        for path in sorted(found, key=lambda p: (finished(p), p.name), reverse=True):
            try:
                manifest = self.verify(path)
            except CheckpointError as exc:
                skipped.append('%s: %s' % (path, exc.code))
                continue
            if consistent_only and manifest['consistency']['level'] != 'CONSISTENT':
                continue
            return path, skipped
        return None, skipped


# ---------------------------------------------------------------- pose graph 상태·위치추정 단서
def graph_snapshot(markers) -> Dict[str, Any]:
    """그래프 시각화 마커 → {node_count, edge_count, nodes: [[마커 id, x, y]]}. 좌표 m(map). ROS 형 없이 속성 이름만 쓴다."""
    nodes: Dict[int, List[float]] = {}
    edges, edge_seen = 0, False
    for m in markers:
        if int(getattr(m, 'action', 0)) != 0:            # 0 = ADD/MODIFY. 삭제 표시 마커는 세지 않는다
            continue
        if m.ns == GRAPH_NODE_NS:
            nodes[int(m.id)] = [int(m.id), round(float(m.pose.position.x), 4), round(float(m.pose.position.y), 4)]
        elif m.ns == GRAPH_EDGE_NS:
            edge_seen = True
            points = getattr(m, 'points', None)
            edges += len(points) // 2 if points else 1    # LINE_LIST는 점 2개가 간선 1개
    return {'node_count': len(nodes), 'edge_count': edges if edge_seen else None, 'nodes': [nodes[k] for k in sorted(nodes)]}


class GraphObserver:
    """최근 그래프 메시지 1개를 원본 그대로 보관한다. 해석(역직렬화)은 저장 스레드가 필요할 때만 해서 ROS 콜백 부하를 늘리지 않는다."""

    def __init__(self, decode: Callable[[Any], Dict[str, Any]]):
        self.decode = decode
        self._item: Optional[Tuple[Any, float]] = None
        self._cond = threading.Condition()

    def add(self, raw: Any, received_mono: Optional[float] = None) -> None:
        with self._cond:
            self._item = (raw, time.monotonic() if received_mono is None else received_mono)
            self._cond.notify_all()

    def _decoded(self, raw: Any) -> Optional[Dict[str, Any]]:
        try:
            snap = self.decode(raw)
            return snap if snap and snap['node_count'] > 0 else None
        except Exception:  # noqa: BLE001 — 해석 실패는 '기록 없음'이며 저장을 막지 않는다
            return None

    def before(self, now: float) -> Optional[Dict[str, Any]]:
        with self._cond:
            item = self._item
        if item is None or now - item[1] > GRAPH_MAX_AGE_S:
            return None
        snap = self._decoded(item[0])
        return None if snap is None else dict(snap, age_s=round(now - item[1], 3))

    def after(self, t_done: float, abort: threading.Event) -> Optional[Dict[str, Any]]:
        """serialize 완료(t_done, 단조 시계) + SETTLE 이후에 도착한 첫 메시지. 종료 중이거나 시한이 지나면 None."""
        deadline = time.monotonic() + GRAPH_WAIT_S
        with self._cond:
            while self._item is None or self._item[1] < t_done + GRAPH_SETTLE_S:
                left = deadline - time.monotonic()
                if left <= 0 or abort.is_set():
                    return None
                self._cond.wait(min(left, 0.1))
            item = self._item
        snap = self._decoded(item[0])
        return None if snap is None else dict(snap, delay_s=round(item[1] - t_done, 3))


def localization_hints(status: Any) -> List[str]:
    """게이트 상태 JSON에서 위치추정·구동 이상 단서 문자열. 지도 품질 판정이 아니라 '검토가 필요한 이유'를 모으는 것이다."""
    if not isinstance(status, dict):
        return []
    loc, edge = status.get('localization') or {}, status.get('edge') or {}
    mapping_active = status.get('mapping') in MAPPING_ACTIVE
    texts = list(status.get('block_reasons') or []) + [status.get('last_invalidation'), loc.get('reason'),
                                                       edge.get('binder_reason'), edge.get('state')]
    if mapping_active and loc.get('ok') is False:
        texts.append('LOCALIZATION_INVALID:%s' % loc.get('reason'))
    out = set()
    for s in texts:
        if not isinstance(s, str):
            continue
        if any(k in s for k in HINT_ALWAYS) or (mapping_active and any(k in s for k in HINT_WHILE_MAPPING)):
            out.add(s[:120])
    return sorted(out)


class LocalizationEvidence:
    """세션별 단서 누적. 한 번 본 단서는 지도에 남은 영향일 수 있으므로 같은 세션의 이후 체크포인트에도 계속 기록한다."""

    def __init__(self):
        self._data: Dict[str, Dict[str, Any]] = {}
        self._lock = threading.Lock()

    def observe(self, session: str, hints: List[str], now_wall: float) -> None:
        with self._lock:
            d = self._data.setdefault(session, {'observed_since_wall': now_wall, 'hints': {}})
            for h in hints:
                if len(d['hints']) < 50:
                    d['hints'].setdefault(h, now_wall)

    def snapshot(self, session: str) -> Dict[str, Any]:
        with self._lock:
            d = self._data.get(session)
            hints = dict(d['hints']) if d else {}
            since = d['observed_since_wall'] if d else None
        return {'assessment': 'SUSPECT_AUTOMATIC_HINT' if hints else 'UNASSESSED', 'hints': hints, 'observed_since_wall': since,
                'note': '체크포인트 노드가 이 세션을 본 뒤의 게이트 상태 단서만 포함. 단서가 없어도 위치추정 정상을 뜻하지 않는다.'}


# ---------------------------------------------------------------- 언제 저장할지
class Scheduler:
    """저장 시점.
    - 주기: 실시간 SLAM 지도가 있으면 첫 지도에서 한 번, 이후 period_s마다. 마지막 확정본과 지도가 같으면 건너뜀.
      게이트의 맵핑 상태에 묶지 않는 이유: 모터를 쓰지 않는 수동 이동 맵핑(대체 경로)이나 정적 SLAM 확인에서는 게이트 맵핑이
      IDLE인 채 지도가 자란다. 저장은 읽기 전용이라 어떤 상태에서도 주행에 영향을 주지 않는다.
    - 전환: PAUSED·STOPPED로 바뀌는 순간 한 번 더(정지 상태라 일관성이 높다). 기존 운영자 저장(PAUSE/STOP 뒤)은 그대로다.
    저장 중에는 새 시도를 만들지 않는다(중복 방지). 전환 트리거는 진행 중이면 보류했다가 끝난 뒤 한 번 실행."""

    def __init__(self, period_s: float = 30.0):
        if not (period_s >= 5.0 and math.isfinite(period_s)):
            raise ValueError('checkpoint period must be a finite number >= 5 s: %r' % period_s)
        self.period = period_s
        self.reset(None)

    def reset(self, session: Optional[str]) -> None:
        self.session, self.state = session, None
        self.last_attempt: Optional[float] = None
        self.last_confirmed_grid: Optional[str] = None
        self.pending: Optional[str] = None
        self.skipped_busy = 0
        self.skipped_unchanged = 0

    def observe(self, session: str, mapping: str) -> None:
        if session != self.session:
            self.reset(session)
        if mapping != self.state:
            if mapping == 'PAUSED' and self.state in ('RUNNING', 'PAUSE_REQUESTED'):
                self.pending = 'ON_PAUSE'
            elif mapping == 'STOPPED' and self.state in ('RUNNING', 'PAUSE_REQUESTED', 'STOP_REQUESTED', 'PAUSED'):
                self.pending = 'ON_STOP'
            self.state = mapping

    def due(self, now: float, grid_digest: Optional[str], busy: bool) -> Optional[str]:
        if grid_digest is None or self.session is None:
            return None
        periodic = self.last_attempt is None or now - self.last_attempt >= self.period
        if not self.pending and not periodic:
            return None
        if busy:
            if periodic and not self.pending:
                self.skipped_busy += 1
                self.last_attempt = now             # 다음 주기까지 기다린다(1 s마다 세지 않음)
            return None
        if self.pending:
            reason, self.pending = self.pending, None
            self.last_attempt = now
            return reason
        self.last_attempt = now
        if grid_digest == self.last_confirmed_grid:
            self.skipped_unchanged += 1
            return None
        return 'PERIODIC'


# ---------------------------------------------------------------- 한 번의 저장
class Checkpointer:
    """저장 1회 = staging → 기존 RosSaver.save_raster → save_posegraph → 검증 → 확정. 한 번에 하나만(비동기 스레드).

    saver: 기존 map_save_worker.RosSaver와 같은 인터페이스(ready, sample, save_raster, save_posegraph, free).
    history: GridHistory. context(): 게이트 상태에서 뽑은 {central_session, mapping, map_id, ...} 또는 None."""

    def __init__(self, store: CheckpointStore, saver, history: GridHistory, context: Callable[[], Optional[Dict[str, Any]]],
                 scheduler: Optional[Scheduler] = None, min_free_bytes: int = 500 * 1024 * 1024,
                 ros_now_ns: Callable[[], int] = lambda: 0, log: Callable[[str], None] = print,
                 graph: Optional[GraphObserver] = None, evidence: Optional[LocalizationEvidence] = None):
        self.graph, self.evidence = graph, evidence
        self.store, self.saver, self.history, self.context = store, saver, history, context
        self.scheduler, self.min_free = scheduler, int(min_free_bytes)
        self.ros_now_ns, self.log = ros_now_ns, log
        self._busy = threading.Lock()
        self.stop_event = threading.Event()
        self.thread: Optional[threading.Thread] = None
        self.last_result: Optional[Dict[str, Any]] = None
        self.last_size = 0
        self.consecutive_failures = 0                      # 마지막 확정 이후의 연속 실패 수(SKIPPED는 세지 않고 유지)
        self.last_confirmed_dir: Optional[str] = None

    @property
    def busy(self) -> bool:
        return self._busy.locked()

    def request(self, reason: str) -> bool:
        """비동기 저장 요청. 진행 중이면 False(중복 요청 방지) — 호출자는 대기열을 만들지 않는다."""
        if self.stop_event.is_set() or not self._busy.acquire(blocking=False):
            return False
        self.thread = threading.Thread(target=self._guarded, args=(reason,), daemon=True)
        self.thread.start()
        return True

    def _guarded(self, reason: str) -> None:
        try:
            self.last_result = self.run_once(reason)
        except Exception as exc:  # noqa: BLE001 — 저장 스레드의 어떤 오류도 노드를 죽이지 않는다
            self.last_result = self._account({'status': 'FAILED', 'code': 'INTERNAL', 'detail': '%s: %s' % (type(exc).__name__, exc)})
        finally:
            self._busy.release()
        self._report(self.last_result)

    def _report(self, r: Dict[str, Any]) -> None:
        self.log('checkpoint %s %s %s%s' % (r.get('status'), r.get('code', ''), r.get('dir', r.get('detail', '')),
                                            ' (연속 실패 %d)' % r['consecutive_failures'] if r.get('consecutive_failures') else ''))
        try:
            self.store.write_json(self.store.root / 'STATUS.json', dict(r, t=time.time()))
        except OSError:
            pass

    def _account(self, result: Dict[str, Any]) -> Dict[str, Any]:
        """연속 실패 수와 마지막 확정본을 결과에 붙인다. 실패는 마지막 확정본을 바꾸지 않으며, 확정본을 새 지도로 표시하지 않는다."""
        if result.get('status') == 'FAILED':
            self.consecutive_failures += 1
        elif result.get('status') == 'CONFIRMED':
            self.consecutive_failures, self.last_confirmed_dir = 0, result.get('dir')
        return dict(result, consecutive_failures=self.consecutive_failures, last_confirmed_dir=self.last_confirmed_dir)

    def run_once(self, reason: str) -> Dict[str, Any]:
        return self._account(self._attempt(reason))

    def _attempt(self, reason: str) -> Dict[str, Any]:
        ctx0 = self.context()
        if not ctx0:
            return {'status': 'SKIPPED', 'code': 'NO_CONTEXT'}
        ok, why = self.saver.ready()
        if not ok:
            return {'status': 'SKIPPED', 'code': 'SAVER_NOT_READY', 'detail': why}
        g0 = self.history.latest()
        if g0 is None:
            return {'status': 'SKIPPED', 'code': 'NO_MAP'}
        # 디스크 여유: 최소 예약량과 직전 크기의 3배 중 큰 값. 부족하면 아무 파일도 만들지 않고 기존 정상본을 그대로 둔다.
        need = max(self.min_free, 3 * self.last_size)
        try:
            free = self.store.free_bytes()
        except OSError as exc:
            return {'status': 'FAILED', 'code': 'DISK_UNREADABLE', 'detail': type(exc).__name__}
        if free < need:
            return {'status': 'SKIPPED', 'code': 'LOW_DISK', 'detail': 'free %d < required %d bytes' % (free, need)}
        try:
            staging = self.store.begin(ctx0['central_session'])
        except CheckpointError as exc:
            return {'status': 'FAILED', 'code': exc.code, 'detail': exc.message}
        except OSError as exc:
            return {'status': 'FAILED', 'code': _os_code(exc), 'detail': str(exc)}
        try:
            return self._save(reason, ctx0, g0, staging)
        except CheckpointError as exc:
            self.store.mark(staging, 'FAILED', exc.code, exc.message)
            return {'status': 'FAILED', 'code': exc.code, 'detail': exc.message, 'dir': str(staging)}
        except OSError as exc:
            code = _os_code(exc)
            self.store.mark(staging, 'FAILED', code, str(exc))
            return {'status': 'FAILED', 'code': code, 'detail': str(exc), 'dir': str(staging)}

    def _check_abort(self) -> None:
        if self.stop_event.is_set():
            raise CheckpointError('ABORTED_SHUTDOWN', 'graph is shutting down')

    def _save(self, reason: str, ctx0: Dict[str, Any], g0: Grid, staging: Path) -> Dict[str, Any]:
        t0_wall, t0, ros0 = time.time(), time.monotonic(), self.ros_now_ns()
        samples = [self.saver.sample()]
        graph_before = self.graph.before(time.monotonic()) if self.graph is not None else None   # 저장 시점 그래프의 하한
        self._check_abort()
        raster = self.saver.save_raster(staging)                    # 기존 map_saver_cli 호출(free 0.196)
        samples.append(self.saver.sample())
        if not raster.get('ok'):
            raise CheckpointError('RASTER_FAILED', raster.get('error', ''))
        self._check_abort()
        graph = self.saver.save_posegraph(staging)                  # 기존 serialize_map 호출
        samples.append(self.saver.sample())
        if not graph.get('ok'):
            raise CheckpointError('POSEGRAPH_FAILED', graph.get('error', ''))
        self._check_abort()
        t1 = time.monotonic()                                       # serialize 응답까지 끝난 시각
        ctx1 = self.context() or {}
        if ctx1.get('central_session') != ctx0['central_session']:
            raise CheckpointError('SESSION_CHANGED', 'mapping session changed during the save')
        versions = self.history.since(g0.digest)
        matched = verify_raster(staging, versions)                  # raster가 관측한 /map 버전 중 하나와 정확히 같은가
        yaml_origin = read_raster(staging)[2]
        origin_error = max(abs(yaml_origin[0] - matched.origin[0]), abs(yaml_origin[1] - matched.origin[1]))
        verify_posegraph(staging)
        files = file_records(staging)
        g1 = self.history.latest() or g0                            # 아래 그래프 대기 전에 고정(일관성 판정 의미 유지)
        pts = [(s.get('x'), s.get('y'), s.get('yaw')) for s in samples if s.get('x') is not None]
        moved = rotated = None
        if len(pts) == len(samples):
            moved = max(math.hypot(a[0] - b[0], a[1] - b[1]) for a in pts for b in pts)
            rotated = max(abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2]))) for a in pts for b in pts)
        changes = len({v.digest for v in versions}) - 1
        if moved is None:
            level = 'UNKNOWN_MOTION'
        elif changes == 0 and matched.digest == g0.digest == g1.digest and moved <= MOVE_TOL_M and rotated <= ROT_TOL_RAD:
            level = 'CONSISTENT'
        else:
            level = 'TIME_SKEWED'
        graph_obs, graph_wait = self._graph_observation(graph_before, t1)   # 저장 시점 그래프의 상한(최대 GRAPH_WAIT_S 대기)
        loc_evidence = None if self.evidence is None else self.evidence.snapshot(ctx0['central_session'])
        manifest = {
            'schema': SCHEMA, 'status': 'CONFIRMED', 'trigger': reason,
            'session': {k: ctx0.get(k) for k in ('central_session', 'map_id', 'map_version', 'content_hash', 'edge_boot_id')},
            'mapping_state': {'start': ctx0.get('mapping'), 'end': ctx1.get('mapping')},
            'times': {'started_wall': t0_wall, 'finished_wall': time.time(), 'duration_s': round(t1 - t0, 3),
                      'ros_time_ns_start': ros0, 'ros_time_ns_end': self.ros_now_ns(), 'map_stamp_ns': matched.stamp_ns,
                      'graph_wait_s': graph_wait},
            'pose_graph_observed': graph_obs,
            'localization_evidence': loc_evidence,
            'frame': {'frame_id': matched.frame_id, 'resolution': matched.resolution, 'width': matched.width,
                      'height': matched.height, 'origin': list(matched.origin)},
            'files': files,
            'integrity': {'raster_matches_map_digest': matched.digest, 'free_thresh': FREE_THRESH,
                          # map_saver의 3자리 반올림으로 YAML 원점이 관측 원점과 다른 크기 [m]. map_server는 YAML 값을 쓴다.
                          'yaml_origin_error_m': round(origin_error, 5),
                          'cells': {'unknown': int((matched.classes() == -1).sum()), 'free': int((matched.classes() == 0).sum()),
                                    'occupied': int((matched.classes() == 1).sum())},
                          'serialize_result_code': graph.get('result_code'), 'posegraph_header': 'boost serialization::archive'},
            'consistency': {'level': level, 'map_versions_during_save': changes + 1, 'moved_m': None if moved is None else round(moved, 4),
                            'rotated_rad': None if rotated is None else round(rotated, 4),
                            'raster_to_graph_skew_s': round(graph.get('finished', 0) - raster.get('started', 0), 3),
                            'tolerance': {'move_m': MOVE_TOL_M, 'rot_rad': ROT_TOL_RAD}},
            'pose_map_frame': [p for p in pts],
            'saver': {'raster': 'nav2_map_server map_saver_cli (limo_robot_agent.map_save_worker.RosSaver)',
                      'posegraph': 'slam_toolbox serialize_map'},
            'restore_policy': RESTORE_POLICY,
        }
        final = self.store.confirm(staging, manifest, level == 'CONSISTENT')
        self.last_size = sum(f['size'] for f in files.values())
        if self.scheduler is not None:
            self.scheduler.last_confirmed_grid = matched.digest
        return {'status': 'CONFIRMED', 'code': level, 'dir': str(final), 'reason': reason, 'bytes': self.last_size,
                'duration_s': manifest['times']['duration_s']}

    def _graph_observation(self, before: Optional[Dict[str, Any]], t_done: float) -> Tuple[Dict[str, Any], float]:
        """저장 전·후의 그래프 상태. 둘 다 있어야 비교 기준으로 쓸 수 있다(available). 맵핑 중 정점 수는 늘기만 하므로
        저장된 그래프의 정점 수는 before ≤ n ≤ after 이어야 한다."""
        if self.graph is None:
            return {'available': False, 'reason': 'NO_OBSERVER', 'source': GRAPH_TOPIC, 'before': None, 'after': None}, 0.0
        start = time.monotonic()
        after = self.graph.after(t_done, self.stop_event) if before is not None else None
        wait = round(time.monotonic() - start, 3)
        reason = 'OK' if before and after else ('NO_RECENT_MESSAGE_BEFORE' if not before else 'NO_MESSAGE_AFTER')
        short = None if before is None else {k: before[k] for k in ('node_count', 'edge_count', 'age_s')}
        if after is not None and len(after['nodes']) > GRAPH_NODES_MAX:      # manifest 크기 상한: 위치는 생략(개수 비교만)
            after = dict(after, nodes=None, nodes_omitted=True)
        return {'available': reason == 'OK', 'reason': reason, 'source': GRAPH_TOPIC, 'before': short, 'after': after}, wait

    def shutdown(self, wait_s: float = 2.0) -> None:
        """그래프 종료: 새 저장을 막고 진행 중 저장을 잠시 기다린다. 못 끝내면 staging이 남고 다음 시작 때 INTERRUPTED."""
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=wait_s)
