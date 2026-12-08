"""지도 체크포인트 복구 검증 — 판정 규칙(ROS 없음).

[왜 필요한가]
  격리 ROS 시험(isoB-181643)에서 확인한 slam_toolbox 2.6.10의 동작:
    - 잘린 graph.posegraph: deserialize_map 서비스가 **정상 반환**하고 SLAM은 살아서 현재 스캔으로 새 지도를 만든다.
    - 잘린 graph.data: 서비스가 응답하지 않고 SLAM 프로세스가 중단(rc -6)한다.
    - DeserializePoseGraph 응답에는 성공 여부 필드가 없다.
  따라서 '서비스가 돌아왔다'는 복구 성공의 근거가 아니며, 운영 SLAM에 바로 읽혀서는 안 된다.

[절차 — 앞 단계가 통과해야 다음 단계로 간다]
  1) 정적 검증: 확정본인가, 앵커의 manifest 해시, 네 파일의 크기·SHA-256, PGM·YAML 내용, pose graph 머리표.
  2) 사본: 네 파일을 저장소 밖의 새 작업 폴더에 복사하고 **사본의 해시**를 다시 확인해 VerifiedCopy를 만든다.
     역직렬화 함수(loader)는 VerifiedCopy만 받는다. 만들 방법이 이 길뿐이라 해시 검증 전 역직렬화가 코드상 불가능하다.
  3) 격리 역직렬화(map_restore_verify.py): 센서 입력이 **전혀 없는** 별도 slam_toolbox에 읽힌다. 입력이 없으므로 지도가 나오면
     pose graph에서 나온 것이고, 손상된 posegraph는 '지도 없음'으로 드러난다.
  4) 대조·판정: 좌표계·해상도·크기·원점·칸, pose graph 정점 수·위치를 저장 시점 기록과 비교한다.
  5) 용도 판정: 지도 보기 / 저장 지도 항법 / 맵핑 재개를 따로 판정한다. 자동 불러오기·주행 승인·임무 재개는 항상 불가다.

[보존] 저장소의 체크포인트를 고치거나 지우거나 이름을 바꾸지 않는다. 쓰는 곳은 작업 폴더, 보고 폴더, 세션의 annotations/ 뿐이다.

단위: 거리 [m], 해상도 [m/칸], 각 [rad], 시간 [s]. 칸 분류: -1 미지, 0 자유, 1 점유.
"""
from __future__ import annotations

import hashlib
import json
import math
import re
import shutil
import tempfile
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

import map_checkpoint_core as core

REPORT_SCHEMA = 'd5-map-restore-report/1'
ANNOTATION_SCHEMA = 'd5-map-checkpoint-annotation/1'
ANNOTATION_VERDICTS = ('SUSPECT', 'REVIEWED_OK')
CONFIRMED_RE = re.compile(r'^ckpt_\d{6}$')
OK = 'OK'

# ---- 격리 조건 ----
RESTORE_DOMAIN_ID = '231'                 # 복구 검증 전용 ROS_DOMAIN_ID(운영·시험 도메인과 겹치지 않게 고정)
SHM_SOURCE = 'd5-restore-shm'             # 격리 wrapper가 /dev/shm에 마운트하는 tmpfs의 이름
FORBIDDEN_ENV = ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI',
                 'ROS_SECURITY_KEYSTORE', 'ROS_SECURITY_ENABLE')

# ---- 판정 기준 ----
RES_TOL = 1e-6                            # [m/칸]
ORIGIN_TOL_M = 0.01                       # [m] 체크포인트 raster 검증과 같은 값
NODE_POS_TOL_M = 0.05                     # [m] 정지 상태 저장본의 정점 위치 허용 차
# 저장 시점이 어긋난(TIME_SKEWED) 저장본의 '검토 대상' 하한. **후보 값**: 근거는 격리 시험의 어긋난 저장본 1개(일치 0.99993, 점유
# 0.99824)와 손상본(일치 0.009)뿐이다. 이 값을 넘어도 '검증됨'이 아니라 '검토 필요'다.
SKEW_MIN_SAME = 0.99
SKEW_MIN_OCCUPIED_SAME = 0.95
SKEW_MIN_COVERAGE = 0.99                  # 복구 지도의 알려진 칸 수 / 저장 raster의 알려진 칸 수
# slam_toolbox가 읽기 실패 때 남기는 문구(설치본 문자열 + isoB 로그)
LOAD_ERROR_PATTERNS = ('Failed to read file', 'serialization::Read', 'karto::Exception', 'terminate called', 'Segmentation fault',
                       'what():', 'std::bad_alloc')

# ---- 판정 이름 ----
VERIFIED = 'GRAPH_RESTORE_VERIFIED'
STATE_UNVERIFIED = 'GRAPH_LOADED_STATE_UNVERIFIED'
REVIEW = 'GRAPH_LOADED_REVIEW_REQUIRED'
FAILED = 'GRAPH_RESTORE_FAILED'
NOT_ATTEMPTED = 'GRAPH_RESTORE_NOT_ATTEMPTED'


class RestoreError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__('%s: %s' % (code, message))
        self.code, self.message = code, message


# ---------------------------------------------------------------- 1) 정적 검증
@dataclass
class StaticReport:
    checkpoint: str
    store_root: str
    status: Dict[str, str]                      # manifest, anchor, raster, posegraph, data → 'OK' 또는 오류 코드
    manifest: Optional[Dict[str, Any]] = None
    manifest_sha256: Optional[str] = None
    ref: Optional[Tuple[np.ndarray, float, Tuple[float, float, float]]] = None   # raster 분류·해상도·원점

    @property
    def raster_usable(self) -> bool:
        return all(self.status.get(k) == OK for k in ('manifest', 'anchor', 'raster'))

    @property
    def graph_load_permitted(self) -> bool:
        """역직렬화 허용 조건: 다섯 항목이 **모두** 통과. raster가 깨졌으면 비교 기준이 없으므로 graph도 읽지 않는다."""
        return all(self.status.get(k) == OK for k in ('manifest', 'anchor', 'raster', 'posegraph', 'data'))

    def public(self) -> Dict[str, Any]:
        m = self.manifest or {}
        return {'checkpoint': self.checkpoint, 'status': dict(self.status), 'manifest_sha256': self.manifest_sha256,
                'graph_load_permitted': self.graph_load_permitted, 'raster_usable': self.raster_usable,
                'consistency': (m.get('consistency') or {}).get('level'), 'session': (m.get('session') or {}).get('central_session'),
                'finished_wall': (m.get('times') or {}).get('finished_wall')}


def _regular(path: Path) -> bool:
    return not path.is_symlink() and path.is_file()


def _check_file(directory: Path, key: str, record: Any) -> str:
    """파일 하나: manifest에 기록한 이름·크기·SHA-256과 같은가."""
    name = core.FILES[key]
    path = directory / name
    if not _regular(path):
        return 'FILE_MISSING'
    try:
        if record['name'] != name:
            return 'MANIFEST_NAME_MISMATCH'
        if path.stat().st_size != record['size']:
            return 'SIZE_MISMATCH'
        if core.sha256_file(path) != record['sha256']:
            return 'HASH_MISMATCH'
    except (KeyError, TypeError):
        return 'MANIFEST_RECORD_INVALID'
    except OSError:
        return 'READ_ERROR'
    return OK


def static_verify(store_root: Path, checkpoint: Path) -> StaticReport:
    """ROS 없이 읽기만 한다. 오류가 나도 예외 대신 항목별 코드를 돌려준다(어느 파일이 손상됐는지 알 수 있게)."""
    store = Path(store_root).resolve()
    given = Path(checkpoint)
    report = StaticReport(str(given), str(store), {k: 'NOT_CHECKED' for k in ('manifest', 'anchor', 'raster', 'posegraph', 'data')})
    if given.name.endswith('.staging'):
        report.status['manifest'] = 'NOT_CONFIRMED_STAGING'
        return report
    if given.is_symlink() or given.parent.is_symlink() or not given.is_dir() or not CONFIRMED_RE.match(given.name):
        report.status['manifest'] = 'NOT_A_CHECKPOINT_DIR'
        return report
    directory = given.resolve()
    if directory.parent.parent != store:                      # <store>/<session>/ckpt_NNNNNN 만 인정
        report.status['manifest'] = 'OUTSIDE_STORE'
        return report
    report.checkpoint = str(directory)
    mpath = directory / 'manifest.json'
    try:
        if not _regular(mpath):
            raise ValueError('missing')
        raw = mpath.read_bytes()
        manifest = json.loads(raw.decode('utf-8'))
        schema = manifest['schema']
        assert schema in (core.SCHEMA,) + core.LEGACY_SCHEMAS and manifest['status'] == 'CONFIRMED'
        if schema == core.SCHEMA:                             # 새 schema는 복구 근거 필드가 빠지면 거부한다
            assert isinstance(manifest['pose_graph_observed'], dict) and 'localization_evidence' in manifest
            for value in (manifest['integrity']['yaml_origin_error_m'], manifest['times']['graph_wait_s']):
                assert isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) and value >= 0
        assert set(manifest['files']) == set(core.FILES)
        session = manifest['session']['central_session']
        assert session == directory.parent.name
        assert isinstance(manifest['frame']['frame_id'], str) and manifest['frame']['frame_id']
        assert manifest['consistency']['level'] in ('CONSISTENT', 'TIME_SKEWED', 'UNKNOWN_MOTION')
    except (OSError, ValueError, KeyError, TypeError, AssertionError):
        report.status['manifest'] = 'MANIFEST_INVALID'
        return report
    report.manifest, report.manifest_sha256 = manifest, hashlib.sha256(raw).hexdigest()
    # 이전 schema: 파일 내용은 계속 확인하되(지도 보기), graph 읽기 조건(manifest OK)을 충족하지 못한다.
    report.status['manifest'] = OK if manifest['schema'] == core.SCHEMA else 'LEGACY_SCHEMA'

    apath = directory.parent / 'anchors' / (directory.name + '.json')
    if not apath.exists():
        report.status['anchor'] = 'ANCHOR_MISSING'          # 앵커 도입 전 저장본: 보기만 가능, graph는 읽지 않는다
    else:
        try:
            if not _regular(apath) or apath.parent.is_symlink():
                raise ValueError('not regular')
            a = json.loads(apath.read_text())
            assert a['schema'] == core.ANCHOR_SCHEMA
            same = (a['dir'] == directory.name and a['session'] == session
                    and a['manifest_sha256'] == report.manifest_sha256 and a['manifest_bytes'] == len(raw))
            report.status['anchor'] = OK if same else 'ANCHOR_MISMATCH'
        except (OSError, ValueError, KeyError, TypeError, AssertionError):
            report.status['anchor'] = 'ANCHOR_INVALID'

    files = manifest['files']
    for key in ('posegraph', 'data'):                         # 두 pose graph 파일은 따로 판정한다(손상 대응이 다르다)
        code = _check_file(directory, key, files[key])
        if code == OK:
            try:
                with open(directory / core.FILES[key], 'rb') as f:
                    head = f.read(len(core.BOOST_MAGIC))
                if head != core.BOOST_MAGIC or files[key]['size'] <= len(core.BOOST_MAGIC) + 8:
                    code = 'POSEGRAPH_INVALID'
            except OSError:
                code = 'READ_ERROR'
        report.status[key] = code

    raster = next((c for c in (_check_file(directory, k, files[k]) for k in ('yaml', 'pgm')) if c != OK), OK)
    if raster == OK:
        try:
            classes, res, origin = core.read_raster(directory)
            frame = manifest['frame']
            cells = manifest['integrity']['cells']
            counts = {'unknown': int((classes == -1).sum()), 'free': int((classes == 0).sum()), 'occupied': int((classes == 1).sum())}
            if classes.shape != (frame['height'], frame['width']):
                raster = 'RASTER_SIZE_MISMATCH'
            elif abs(res - frame['resolution']) > RES_TOL:
                raster = 'RASTER_RESOLUTION_MISMATCH'
            elif not all(core.origin_matches(origin[i], frame['origin'][i]) for i in (0, 1)):   # 저장기의 3자리 반올림 허용
                raster = 'RASTER_ORIGIN_MISMATCH'
            elif counts != cells:
                raster = 'RASTER_CELL_COUNT_MISMATCH'
            else:
                report.ref = (classes, res, origin)
        except core.CheckpointError as exc:
            raster = exc.code
        except (OSError, KeyError, TypeError, ValueError, IndexError):
            raster = 'RASTER_INVALID'
    report.status['raster'] = raster
    return report


def survey(store_root: Path, session: Optional[str] = None) -> Dict[str, Any]:
    """모든 확정본을 최신부터 정적 검증한다. 손상본이 있어도 이전 정상본을 찾아 보여 줄 뿐, **무엇을 쓸지 자동으로 고르지 않는다.**
    '지도로 쓸 수 있는 최신본'과 'graph를 읽을 수 있는 최신본'은 서로 다를 수 있다."""
    store = Path(store_root).resolve()
    sessions = [store / session] if session else sorted(p for p in store.iterdir() if p.is_dir() and not p.is_symlink())
    reports, unfinished = [], []
    for sdir in sessions:
        if not sdir.is_dir():
            continue
        for p in sorted(sdir.iterdir()):
            if p.name.endswith('.staging'):
                unfinished.append(str(p))
            elif CONFIRMED_RE.match(p.name) and p.is_dir():
                reports.append(static_verify(store, p))
    reports.sort(key=lambda r: ((r.public()['finished_wall'] or 0), r.checkpoint), reverse=True)
    first = lambda cond: next((r.checkpoint for r in reports if cond(r)), None)
    return {'latest_raster_usable': first(lambda r: r.raster_usable),
            'latest_graph_load_permitted': first(lambda r: r.graph_load_permitted),
            'checkpoints': [r.public() for r in reports], 'unfinished': unfinished,
            'restore_policy': core.RESTORE_POLICY}


# ---------------------------------------------------------------- 2) 검증된 사본
_COPY_KEY = object()


class VerifiedCopy:
    """해시를 확인한 사본. prepare_copy()만 만들 수 있다 → 검증을 거치지 않은 경로는 loader에 넘길 수 없다."""

    def __init__(self, key: object, directory: Path, manifest: Dict[str, Any]):
        if key is not _COPY_KEY:
            raise RestoreError('VERIFICATION_REQUIRED', 'VerifiedCopy는 prepare_copy()로만 만든다')
        self.directory, self.manifest = directory, manifest

    @property
    def graph_prefix(self) -> str:
        return str(self.directory / 'graph')

    def reverify(self) -> None:
        """역직렬화 요청 **직전에** 다시 확인한다(사본이 그 사이 바뀌지 않았는지)."""
        for key in core.FILES:
            code = _check_file(self.directory, key, self.manifest['files'][key])
            if code != OK:
                raise RestoreError('COPY_' + code, core.FILES[key])


def _inside(child: Path, parent: Path) -> bool:
    return child == parent or parent in child.parents


def prepare_copy(report: StaticReport, work_root: Path) -> VerifiedCopy:
    if not report.graph_load_permitted:
        bad = ', '.join('%s=%s' % (k, v) for k, v in report.status.items() if v != OK)
        raise RestoreError('STATIC_VERIFICATION_FAILED', bad)
    work = Path(work_root).resolve()
    store = Path(report.store_root)
    if _inside(work, store) or _inside(store, work):
        raise RestoreError('WORK_DIR_OVERLAPS_STORE', str(work))
    if str(work).startswith('/dev/shm'):
        raise RestoreError('WORK_DIR_IN_SHM', str(work))
    work.mkdir(parents=True, exist_ok=True)
    target = Path(tempfile.mkdtemp(prefix='restore_', dir=work))      # 매번 새 폴더. 지우지 않는다(보존·사후 확인)
    source = Path(report.checkpoint)
    for name in core.FILES.values():
        shutil.copyfile(source / name, target / name)
        (target / name).chmod(0o400)
    copy = VerifiedCopy(_COPY_KEY, target, report.manifest)
    copy.reverify()
    return copy


def source_fingerprint(report: StaticReport) -> Dict[str, str]:
    """원본이 검증 전후로 같은지 확인하는 지문."""
    d = Path(report.checkpoint)
    names = list(core.FILES.values()) + ['manifest.json']
    return {n: core.sha256_file(d / n) if _regular(d / n) else 'MISSING' for n in names}


# ---------------------------------------------------------------- 3) 4) 관측과 판정
@dataclass
class Observation:
    """격리 slam_toolbox에서 관측한 것. loader가 채운다."""
    service_returned: bool = False
    returncode: Optional[int] = None            # None = 관측이 끝날 때까지 살아 있었음
    log_lines: List[str] = field(default_factory=list)
    grid: Optional[core.Grid] = None            # 역직렬화 요청 **뒤에** 받은 지도
    graph: Optional[Dict[str, Any]] = None      # 역직렬화 요청 뒤에 받은 그래프 상태
    input_publishers: Optional[int] = None      # 검증 slam의 스캔 토픽 발행자 수(0이어야 한다)
    seconds_to_map: Optional[float] = None


def agreement(ref_classes: np.ndarray, ref_res: float, ref_origin, other: core.Grid) -> Dict[str, Any]:
    """저장 raster의 알려진 칸마다 같은 월드 좌표의 복구 지도 분류가 같은 비율(크기·원점이 달라도 비교)."""
    oc = other.classes()
    js, is_ = np.nonzero(ref_classes >= 0)
    known_other = int((oc >= 0).sum())
    if len(js) == 0:
        return {'compared': 0, 'same_fraction': None, 'occupied_same_fraction': None, 'ref_known': 0, 'restored_known': known_other}
    wx = ref_origin[0] + (is_ + 0.5) * ref_res
    wy = ref_origin[1] + (js + 0.5) * ref_res
    oi = np.floor((wx - other.origin[0]) / other.resolution).astype(int)
    oj = np.floor((wy - other.origin[1]) / other.resolution).astype(int)
    inside = (oi >= 0) & (oj >= 0) & (oi < other.width) & (oj < other.height)
    vals = np.full(len(js), -1, dtype=np.int8)
    vals[inside] = oc[oj[inside], oi[inside]]
    ref = ref_classes[js, is_]
    same, occ = vals == ref, ref == 1
    return {'compared': int(len(js)), 'same_fraction': float(same.mean()),
            'occupied_same_fraction': float(same[occ].mean()) if occ.any() else None,
            'ref_known': int(len(js)), 'restored_known': known_other}


def _compare_graph(recorded: Any, observed: Optional[Dict[str, Any]], level: str) -> Tuple[str, List[str], Dict[str, Any]]:
    """pose graph 상태 대조 → (상태, 실패 사유, 수치). 상태: MATCH | COUNT_WITHIN_BOUNDS | UNVERIFIED | MISMATCH."""
    try:
        if not recorded or not recorded.get('available'):
            return 'UNVERIFIED', [], {'recorded': (recorded or {}).get('reason', 'NOT_RECORDED')}
        before, after = recorded['before'], recorded['after']
        lo, hi = int(before['node_count']), int(after['node_count'])
        if not 0 < lo <= hi:
            return 'UNVERIFIED', [], {'recorded': 'INCONSISTENT_BOUNDS', 'before': lo, 'after': hi}
        metrics: Dict[str, Any] = {'saved_nodes_min': lo, 'saved_nodes_max': hi}
        if observed is None:
            return 'MISMATCH', ['GRAPH_STATE_NOT_OBSERVED'], metrics
        n = int(observed['node_count'])
        metrics['restored_nodes'] = n
        reasons = []
        if not lo <= n <= hi:
            reasons.append('GRAPH_NODE_COUNT_MISMATCH')
        e_lo, e_hi, e = before.get('edge_count'), after.get('edge_count'), observed.get('edge_count')
        if None not in (e_lo, e_hi, e):
            metrics.update(saved_edges_min=e_lo, saved_edges_max=e_hi, restored_edges=e)
            if not e_lo <= e <= e_hi:
                reasons.append('GRAPH_EDGE_COUNT_MISMATCH')
        positions = False
        if not reasons and level == 'CONSISTENT' and lo == hi and after.get('nodes') is not None:   # 정지 상태 저장본만 위치 비교
            # (정점 목록이 상한 때문에 생략된 저장본은 개수 비교까지만 → 검토 필요)
            saved = {int(i): (x, y) for i, x, y in after['nodes']}
            got = {int(i): (x, y) for i, x, y in observed['nodes']}
            if len(saved) != hi or set(saved) != set(got):
                reasons.append('GRAPH_NODE_ID_MISMATCH')
            else:
                worst = max(math.hypot(saved[k][0] - got[k][0], saved[k][1] - got[k][1]) for k in saved)
                metrics['max_node_shift_m'] = round(worst, 4)
                if not worst <= NODE_POS_TOL_M:
                    reasons.append('GRAPH_NODE_POSITION_MISMATCH')
                else:
                    positions = True
        if reasons:
            return 'MISMATCH', reasons, metrics
        return ('MATCH' if positions else 'COUNT_WITHIN_BOUNDS'), [], metrics
    except (KeyError, TypeError, ValueError):
        return 'UNVERIFIED', [], {'recorded': 'UNREADABLE'}


def judge(report: StaticReport, obs: Observation) -> Dict[str, Any]:
    """복구 판정. 실패 사유가 하나라도 있으면 FAILED. 성공 근거를 모두 확인한 경우에만 VERIFIED."""
    if not report.graph_load_permitted or report.ref is None:
        return {'verdict': NOT_ATTEMPTED, 'reasons': ['STATIC_VERIFICATION_FAILED'], 'metrics': {}, 'graph_state': 'UNVERIFIED'}
    manifest = report.manifest
    classes, res, origin = report.ref
    level = manifest['consistency']['level']
    reasons: List[str] = []
    metrics: Dict[str, Any] = {'consistency': level, 'seconds_to_map': obs.seconds_to_map}
    if obs.input_publishers != 0:                                   # 확인 못 한 경우(None)도 실패: 지도 출처를 보장할 수 없다
        reasons.append('SENSOR_INPUT_NOT_EXCLUDED')
    if obs.returncode is not None:
        reasons.append('SLAM_EXITED')
        metrics['returncode'] = obs.returncode
    if not obs.service_returned:
        reasons.append('SERVICE_NO_RESPONSE')
    load_errors = [ln for ln in obs.log_lines if any(p in ln for p in LOAD_ERROR_PATTERNS)]
    other_errors = [ln for ln in obs.log_lines if ('[ERROR]' in ln or '[FATAL]' in ln) and ln not in load_errors]
    if load_errors:
        reasons.append('LOAD_ERROR_LOGGED')
    if other_errors:
        reasons.append('ERROR_LOGGED')
    metrics['error_lines'] = [ln[-200:] for ln in (load_errors + other_errors)[:8]]
    g = obs.grid
    if g is None:
        reasons.append('NO_MAP_FROM_GRAPH')
    else:
        frame = manifest['frame']
        if g.frame_id != frame['frame_id']:
            reasons.append('FRAME_MISMATCH')
        if abs(g.resolution - frame['resolution']) > RES_TOL:
            reasons.append('RESOLUTION_MISMATCH')
        if abs(g.origin[2]) > 1e-6 or abs(origin[2]) > 1e-6:
            reasons.append('ROTATED_ORIGIN_UNSUPPORTED')
        rc = g.classes()
        # 대조 기준 좌표는 YAML(반올림될 수 있음)이 아니라 저장 때 관측한 원점이다.
        agree = agreement(classes, res, (frame['origin'][0], frame['origin'][1], 0.0), g)
        metrics.update(restored_size=[g.width, g.height], saved_size=[frame['width'], frame['height']],
                       restored_origin=list(g.origin), saved_origin=list(frame['origin']), agreement=agree)
        if rc.shape == classes.shape:
            metrics['cell_mismatch'] = int((rc != classes).sum())
        if level == 'CONSISTENT':
            if rc.shape != classes.shape:
                reasons.append('SIZE_MISMATCH')
            if max(abs(g.origin[0] - frame['origin'][0]), abs(g.origin[1] - frame['origin'][1])) > ORIGIN_TOL_M:
                reasons.append('ORIGIN_MISMATCH')
            if rc.shape == classes.shape and metrics['cell_mismatch'] != 0:
                reasons.append('CELL_MISMATCH')
        else:
            same, occ = agree['same_fraction'], agree['occupied_same_fraction']
            if same is None or same < SKEW_MIN_SAME or (occ is not None and occ < SKEW_MIN_OCCUPIED_SAME):
                reasons.append('CELL_AGREEMENT_LOW')
            if agree['restored_known'] < SKEW_MIN_COVERAGE * agree['ref_known']:
                reasons.append('COVERAGE_LOW')
    graph_state, graph_reasons, graph_metrics = _compare_graph(manifest.get('pose_graph_observed'), obs.graph, level)
    reasons += graph_reasons
    metrics['graph'] = graph_metrics
    if reasons:
        verdict = FAILED
    elif graph_state == 'UNVERIFIED':
        verdict = STATE_UNVERIFIED
    elif level == 'CONSISTENT' and graph_state == 'MATCH':
        verdict = VERIFIED
    else:
        verdict = REVIEW
    return {'verdict': verdict, 'reasons': reasons, 'metrics': metrics, 'graph_state': graph_state}


def run_graph_restore(report: StaticReport, work_root: Path, loader: Callable[[VerifiedCopy], Observation]) -> Dict[str, Any]:
    """정적 검증 → 사본 → loader(역직렬화) → 판정. 정적 검증이 실패하면 loader를 **호출하지 않는다.**"""
    try:
        copy = prepare_copy(report, work_root)
    except (RestoreError, OSError) as exc:
        return {'verdict': NOT_ATTEMPTED, 'reasons': [getattr(exc, 'code', 'COPY_IO_ERROR')], 'metrics': {'detail': str(exc)[:300]},
                'graph_state': 'UNVERIFIED', 'work_dir': None}
    before = source_fingerprint(report)
    try:
        obs = loader(copy)
        result = judge(report, obs)
    except (RestoreError, OSError, RuntimeError, ValueError) as exc:
        result = {'verdict': FAILED, 'reasons': [getattr(exc, 'code', 'LOADER_ERROR')], 'metrics': {'detail': str(exc)[:300]},
                  'graph_state': 'UNVERIFIED'}
    if source_fingerprint(report) != before:
        result['verdict'] = FAILED
        result['reasons'].append('SOURCE_CHANGED_DURING_VERIFICATION')
    result['work_dir'] = str(copy.directory)
    return result


# ---------------------------------------------------------------- 위치추정 평가와 운영자 주석
def write_annotation(report: StaticReport, verdict: str, operator: str, note: str, write_json: Callable[[Path, Any], None],
                     overrides_hints: Tuple[str, ...] = ()) -> Path:
    """운영자 검토 기록(추가만). 체크포인트 폴더는 건드리지 않고 manifest 해시에 묶는다."""
    if verdict not in ANNOTATION_VERDICTS:
        raise RestoreError('BAD_VERDICT', verdict)
    if not (operator or '').strip() or not (note or '').strip():
        raise RestoreError('OPERATOR_AND_NOTE_REQUIRED', 'operator, note')
    if not (report.status.get('manifest') == OK and report.status.get('anchor') == OK):
        raise RestoreError('CHECKPOINT_NOT_TRUSTED', str(report.status))
    directory = Path(report.checkpoint)
    adir = directory.parent / 'annotations'
    adir.mkdir(exist_ok=True)
    path = adir / ('%s__%s.json' % (directory.name, uuid.uuid4().hex[:12]))
    write_json(path, {'schema': ANNOTATION_SCHEMA, 'dir': directory.name, 'manifest_sha256': report.manifest_sha256,
                      'verdict': verdict, 'operator': operator.strip()[:80], 'note': note.strip()[:500],
                      'overrides_hints': sorted(overrides_hints), 't': time.time()})
    return path


def localization_status(report: StaticReport) -> Dict[str, Any]:
    """SUSPECT | UNASSESSED | OPERATOR_REVIEWED_OK. 자동으로 '정상'을 만들지 않는다.

    규칙: 읽을 수 없는 주석이 있으면 의심(그 주석이 '의심'이었을 수 있다). '의심' 주석은 이후의 '정상' 주석보다 우선한다.
    저장 때의 자동 단서는, 그 단서를 모두 적어 검토했다고 밝힌 '정상' 주석이 있어야 해제된다."""
    manifest = report.manifest or {}
    evidence = manifest.get('localization_evidence')
    hints = sorted((evidence or {}).get('hints') or {})
    suspects, reviews, unreadable, ignored = [], [], [], []
    if report.manifest_sha256:
        directory = Path(report.checkpoint)
        adir = directory.parent / 'annotations'
        for path in sorted(adir.glob(directory.name + '__*.json')) if adir.is_dir() else []:
            try:
                if not _regular(path):
                    raise ValueError('not regular')
                a = json.loads(path.read_text())
                assert a['schema'] == ANNOTATION_SCHEMA and a['verdict'] in ANNOTATION_VERDICTS and a['operator']
                if a['manifest_sha256'] != report.manifest_sha256 or a['dir'] != directory.name:
                    ignored.append(path.name)
                elif a['verdict'] == 'SUSPECT':
                    suspects.append(path.name)
                else:
                    reviews.append(set(a.get('overrides_hints') or []))
            except (OSError, ValueError, KeyError, TypeError, AssertionError):
                unreadable.append(path.name)
    covered = any(set(hints) <= r for r in reviews)
    reasons = []
    if unreadable:
        reasons.append('ANNOTATION_UNREADABLE')
    if suspects:
        reasons.append('OPERATOR_MARKED_SUSPECT')
    if hints and not covered:
        reasons.append('SAVE_TIME_HINTS_NOT_REVIEWED')
    if reasons:
        status = 'SUSPECT'
    elif covered:
        status = 'OPERATOR_REVIEWED_OK'
    else:
        status = 'UNASSESSED'
        reasons.append('NO_OPERATOR_REVIEW' if evidence else 'NO_EVIDENCE_RECORDED')
    return {'status': status, 'reasons': reasons, 'hints': hints, 'ignored_annotations': ignored, 'unreadable_annotations': unreadable}


# ---------------------------------------------------------------- 5) 용도 판정
def usage(report: StaticReport, graph_result: Optional[Dict[str, Any]], localization: Dict[str, Any]) -> Dict[str, Any]:
    """무엇에 쓸 수 있는가. 어떤 값도 '자동 실행'이 아니며, 가장 좋은 값도 운영자의 다음 절차가 필요한 '후보'다."""
    suspect = localization['status'] == 'SUSPECT'
    reviewed = localization['status'] == 'OPERATOR_REVIEWED_OK'
    notes: List[str] = []
    if report.raster_usable:
        view = 'ALLOWED'
        if suspect:
            nav = 'BLOCKED'
            notes.append('LOCALIZATION_SUSPECT')
        else:
            nav = 'CANDIDATE_OPERATOR_STEPS_REQUIRED' if reviewed else 'REVIEW_REQUIRED'
    else:
        view = 'UNTRUSTED_VIEW_ONLY' if report.status.get('raster') == OK else 'BLOCKED'
        nav = 'BLOCKED'
        notes.append('RASTER_NOT_TRUSTED')
    verdict = (graph_result or {}).get('verdict', NOT_ATTEMPTED)
    if not report.graph_load_permitted:                      # 정적 검증이 막은 저장본은 어떤 결과가 넘어와도 재개 불가
        verdict = NOT_ATTEMPTED
    if suspect:
        resume = 'BLOCKED'
        notes.append('LOCALIZATION_SUSPECT')
    elif verdict == VERIFIED:
        resume = 'CANDIDATE_PROCEDURE_NOT_VERIFIED' if reviewed else 'REVIEW_REQUIRED'
    elif verdict == REVIEW:
        resume = 'REVIEW_REQUIRED'
    else:
        resume = 'BLOCKED'
        if report.raster_usable and not report.graph_load_permitted:
            notes.append('PGM_YAML_ONLY')                    # 지도는 쓸 수 있어도 맵핑을 이어 갈 수 없다
        else:
            notes.append(verdict)
    return {'view_map': view, 'saved_map_navigation': nav, 'mapping_resume': resume,
            'auto_load': False, 'auto_arm': False, 'auto_mission_resume': False,
            'notes': sorted(set(notes)),
            'operator_steps_before_any_motion': ['새 Central 세션', '지도 지정', '위치 확정', '새 주행 승인'],
            'mapping_continuation_procedure': 'NOT_VERIFIED'}


def write_report(report_dir: Path, store_root: Path, payload: Dict[str, Any], write_json: Callable[[Path, Any], None]) -> Path:
    rdir, store = Path(report_dir).resolve(), Path(store_root).resolve()
    if _inside(rdir, store):
        raise RestoreError('REPORT_DIR_INSIDE_STORE', str(rdir))
    rdir.mkdir(parents=True, exist_ok=True)
    path = rdir / ('restore_report_%d_%s.json' % (int(time.time()), uuid.uuid4().hex[:8]))
    write_json(path, dict(payload, schema=REPORT_SCHEMA, restore_policy=core.RESTORE_POLICY))
    return path


# ---------------------------------------------------------------- 격리 확인(순수 함수)
def isolation_problems(net_dev: str, mountinfo: str, env: Dict[str, str]) -> List[str]:
    """/proc/net/dev, /proc/self/mountinfo 내용과 환경 변수로 '운영 ROS 그래프에 닿을 수 없는가'를 확인한다.

    네트워크 namespace만으로는 부족하다: Fast DDS의 공유 메모리 전송은 /dev/shm을 쓰므로 /dev/shm도 사설이어야 한다."""
    problems = []
    names = [line.split(':', 1)[0].strip() for line in net_dev.splitlines()[2:] if ':' in line]
    if names != ['lo']:
        problems.append('NETWORK_NOT_ISOLATED:%s' % ','.join(names)[:120])
    top = None
    for line in mountinfo.splitlines():
        left, sep, right = line.partition(' - ')
        fields, tail = left.split(), right.split()
        if sep and len(fields) > 4 and fields[4] == '/dev/shm' and len(tail) >= 2:
            top = (tail[0], tail[1])                        # 같은 지점의 마지막 마운트가 실제로 보이는 것
    if top != ('tmpfs', SHM_SOURCE):
        problems.append('SHM_NOT_PRIVATE')
    if env.get('ROS_DOMAIN_ID') != RESTORE_DOMAIN_ID:
        problems.append('DOMAIN_NOT_RESTORE_DEDICATED')
    if env.get('ROS_LOCALHOST_ONLY') != '1':
        problems.append('LOCALHOST_ONLY_NOT_SET')
    for key in FORBIDDEN_ENV:
        if env.get(key):
            problems.append('FORBIDDEN_ENV:' + key)
    return problems


# ---------------------------------------------------------------- 검증용 slam_toolbox 실행 구성(순수 함수)
RESTORE_NAMESPACE = '/d5_restore'
NO_SCAN_TOPIC = RESTORE_NAMESPACE + '/no_scan'        # 아무도 발행하지 않는 스캔 토픽


def restore_slam_params(operational: Dict[str, Any]) -> Dict[str, Any]:
    """운영 SLAM 설정(dict) → 검증용 설정. 해상도 등 지도 생성 값은 그대로 두고, 입력·출력·자동 불러오기만 바꾼다.
    namespace 아래의 노드에도 적용되도록 키는 '/**'다."""
    params = dict(operational['slam_toolbox']['ros__parameters'])
    for key in ('map_file_name', 'map_start_pose', 'map_start_at_dock'):
        params.pop(key, None)                          # 설정에 의한 자동 불러오기 금지(읽는 것은 검증된 사본뿐)
    params.update(use_sim_time=False, mode='mapping', scan_topic=NO_SCAN_TOPIC, map_name=RESTORE_NAMESPACE + '/map',
                  use_map_saver=False)
    return {'/**': {'ros__parameters': params}}


def restore_slam_command(binary: str, params_file: str) -> List[str]:
    command = [binary, '--ros-args', '--params-file', params_file, '-r', '__node:=slam_toolbox', '-r', '__ns:=' + RESTORE_NAMESPACE]
    for name in ('/tf', '/tf_static', '/map', '/map_metadata'):          # 절대 이름도 검증 namespace 안으로
        command += ['-r', '%s:=%s%s' % (name, RESTORE_NAMESPACE, name)]
    return command


def foreign_graph_problems(node_names: List[Tuple[str, str]], target_service_ready: bool, self_name: str,
                           self_namespace: str) -> List[str]:
    """slam을 띄우기 전의 ROS 그래프에는 이 검증 노드만 있고, 호출할 서비스의 서버가 아직 없어야 한다.
    (서비스 이름 목록은 쓰지 않는다: 자기 client만 있어도 이름이 보일 수 있다.)"""
    others = ['%s/%s' % (ns.rstrip('/'), n) for n, ns in node_names if (n, ns) != (self_name, self_namespace)]
    problems = ['FOREIGN_NODE:' + n for n in sorted(others)[:10]]
    if target_service_ready:
        problems.append('FOREIGN_DESERIALIZE_SERVER')
    return problems
