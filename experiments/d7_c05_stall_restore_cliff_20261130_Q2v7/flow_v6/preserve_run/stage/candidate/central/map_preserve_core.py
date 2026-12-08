#!/usr/bin/env python3
"""지도 보존의 판정 규칙(ROS·네트워크 없음): 저장본 등급, 시계·링크 차단 감지, 복구 전 게이트 상태 확인.

[왜] 시계 판정이 닫히거나 통신이 끊기면 Central은 TF를 포함한 센서 입력을 받지 않는다. 그동안 SLAM 지도는 메모리에 남지만
  TF 확인을 거치는 평소 저장은 실패한다. 그래서 'TF를 확인하지 못한 비상 저장'을 따로 두되, 평소의 복구 후보와 **파일과 이름으로**
  섞이지 않게 하고, 복구 도구는 비상·불완전 저장본을 불러오지 않는다.
[저장본 등급] (map_class)
  TF_VERIFIED_RESTORE_CANDIDATE  평소 save가 TF·스캔 기준을 확인한 저장본(state.json + before.json). 복구 시험의 입력일 뿐,
                                 지도 정확도 검증(VERIFIED)이나 주행 승인이 아니다.
  UNVERIFIED_EMERGENCY           비상 저장(EMERGENCY.json). 위치 정합을 확인하지 않았다. 복구·주행에 쓰지 않는다.
  SAVE_INCOMPLETE                실패한 저장(SAVE_INCOMPLETE.json) 또는 파일이 모자란 폴더. 쓰지 않는다.
  UNKNOWN                        이 도구가 만든 폴더가 아니다. 쓰지 않는다.
[안전 범위] 이 모듈과 이를 쓰는 도구는 속도·승인·임무·게이트·시계 판정을 바꾸지 않는다. 조이는 방향(거부)만 더한다.
단위: 시간 [s](monotonic은 같은 노트북의 CLOCK_MONOTONIC), 파일 크기 [B].
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

FILES = ('map.pgm', 'map.yaml', 'graph.posegraph', 'graph.data')
CLASS_CANDIDATE = 'TF_VERIFIED_RESTORE_CANDIDATE'
CLASS_EMERGENCY = 'UNVERIFIED_EMERGENCY'
CLASS_INCOMPLETE = 'SAVE_INCOMPLETE'
CLASS_UNKNOWN = 'UNKNOWN'
EMERGENCY_MARKER = 'EMERGENCY.json'
INCOMPLETE_MARKER = 'SAVE_INCOMPLETE.json'
EMERGENCY_PREFIX = 'UNVERIFIED_EMERGENCY_'
EMERGENCY_SCHEMA = 'limo.map_emergency/1'

# ---- 감시 판정 값(후보). 근거: Claude-06 확인(2026-11-30) — net_latched는 한 번 문자열이 되면 그 프로세스에서 바뀌지 않고,
#      '한 번도 정상 아님'은 래치 없이 ok=false가 이어진다. hb.*·adapter.clock_problem은 판단에 쓰지 않는다. ----
BLOCK_HOLD_S = 3.0          # ok=false·connected=false가 이 시간 이상 이어지면 미증명·링크 차단
STATUS_STALE_S = 5.0        # net_status의 마지막 t_mono가 이 시간 넘게 멈추면 central_net 이상
HEALTHY_REARM_S = 10.0      # 정상이 이 시간 이어져야 다음 사건을 다시 감시한다


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def classify(folder: Path) -> Tuple[str, str]:
    """폴더 → (등급, 이유). 표식 파일과 이름이 우선이다: 비상·불완전 표식이 있으면 state.json이 있어도 후보가 아니다."""
    folder = Path(folder)
    if not folder.is_dir():
        return CLASS_UNKNOWN, 'NOT_A_DIRECTORY'
    if (folder / EMERGENCY_MARKER).exists() or folder.name.startswith(EMERGENCY_PREFIX):
        return CLASS_EMERGENCY, 'EMERGENCY_MARKER' if (folder / EMERGENCY_MARKER).exists() else 'EMERGENCY_NAME'
    if (folder / INCOMPLETE_MARKER).exists():
        return CLASS_INCOMPLETE, 'INCOMPLETE_MARKER'
    if folder.name.startswith('ckpt_') and (folder / 'manifest.json').is_file():
        return CLASS_UNKNOWN, 'CHECKPOINT_NOT_RESTORE_INPUT'
    if not (folder / 'state.json').is_file():
        has_map = any((folder / f).exists() for f in FILES)
        return (CLASS_INCOMPLETE, 'NO_STATE_JSON') if has_map else (CLASS_UNKNOWN, 'NO_MAP_FILES')
    if not (folder / 'before.json').is_file():
        return CLASS_INCOMPLETE, 'NO_BASELINE'
    missing = [f for f in FILES if not (folder / f).is_file() or (folder / f).stat().st_size == 0]
    if missing:
        return CLASS_INCOMPLETE, 'MISSING_FILES:' + ','.join(missing)
    try:
        state = json.loads((folder / 'state.json').read_text())
        declared = state.get('map_class', CLASS_CANDIDATE)   # 11-30 이전 SAVE_OK에는 이 칸이 없다(파일 구성은 같다)
        assert isinstance(state.get('sha256'), dict) and isinstance(state.get('pose'), list)
    except (OSError, ValueError, AssertionError, AttributeError):
        return CLASS_INCOMPLETE, 'STATE_JSON_INVALID'
    if declared != CLASS_CANDIDATE:
        return CLASS_UNKNOWN, 'DECLARED_CLASS:%s' % str(declared)[:60]
    return CLASS_CANDIDATE, 'OK'


# ---------------------------------------------------------------- central_net 상태
def read_last_record(path: Path, tail_bytes: int = 65536) -> Optional[Dict[str, Any]]:
    """net_status.jsonl의 마지막 완전한 JSON 줄. 파일이 없거나 읽을 줄이 없으면 None. 큰 파일의 끝부분만 읽는다."""
    try:
        with open(path, 'rb') as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - tail_bytes))
            lines = f.read().split(b'\n')
    except OSError:
        return None
    for line in reversed(lines):
        if not line.strip():
            continue
        try:
            d = json.loads(line)
        except ValueError:
            continue                        # 쓰는 중인 마지막 줄은 건너뛴다
        if isinstance(d, dict):
            return d
    return None


def clock_view(record: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """판단에 쓰는 항목만 뽑는다. 없는 값은 None(정상으로 해석하지 않는다)."""
    r = record or {}
    a = r.get('adapter') if isinstance(r.get('adapter'), dict) else {}
    cs = a.get('clock_sync') if isinstance(a.get('clock_sync'), dict) else {}
    hb = cs.get('hb') if isinstance(cs.get('hb'), dict) else {}
    return {'t_mono': r.get('t_mono') if isinstance(r.get('t_mono'), (int, float)) else None,
            'latched': cs.get('net_latched'), 'ok': cs.get('ok'), 'reason': cs.get('reason'),
            'connected': a.get('connected'), 'block': a.get('block'), 'epoch': a.get('epoch'),
            'central_session_id': hb.get('central_session_id'), 'has_clock': bool(cs)}


class IncidentDetector:
    """net_status 흐름에서 '지금 지도를 보존해야 하는 사건'을 한 사건에 한 번 알린다(읽기만, 차단을 바꾸지 않는다).

    사건 종류
      CLOCK_LATCHED:<사유>   net_latched가 문자열(복구는 재시작 또는 승인된 운영자 복구뿐)
      INPUT_BLOCKED:<사유>   ok=false 또는 connected=false가 BLOCK_HOLD_S 이상
      NET_STATUS_STALE      마지막 t_mono가 STATUS_STALE_S 넘게 멈춤(central_net 종료·정지)
    지도를 받은 적이 없으면(map_seen=False) 보존할 것이 없으므로 알리지 않는다.
    확정 래치는 마지막 상태이므로, 직전 사건 뒤 정상이 짧았어도(다시 감시 전이어도) 처음 한 번은 반드시 알린다.
    """

    def __init__(self, block_hold_s: float = BLOCK_HOLD_S, stale_s: float = STATUS_STALE_S, rearm_s: float = HEALTHY_REARM_S):
        self.hold, self.stale, self.rearm = block_hold_s, stale_s, rearm_s
        self.armed = True
        self.latch_reported = False
        self.bad_since: Optional[float] = None
        self.good_since: Optional[float] = None
        self.last_good: Optional[float] = None      # 마지막으로 정상(시계 ok·연결)이던 net_status의 t_mono

    def feed(self, record: Optional[Dict[str, Any]], now: float, map_seen: bool) -> Optional[str]:
        v = clock_view(record)
        stale = v['t_mono'] is None or now - v['t_mono'] > self.stale
        healthy = (not stale and v['latched'] is None and v['connected'] is True
                   and (v['ok'] is True or not v['has_clock']))
        if healthy:
            self.last_good = v['t_mono']
            self.latch_reported = False          # 래치가 풀린 상태를 봤다(승인된 복구·재시작) → 다음 래치도 알린다
            self.bad_since = None
            self.good_since = self.good_since if self.good_since is not None else now
            if not self.armed and now - self.good_since >= self.rearm:
                self.armed = True
            return None
        self.good_since = None
        self.bad_since = self.bad_since if self.bad_since is not None else now
        new_latch = v['latched'] is not None and not self.latch_reported
        if not map_seen or not (self.armed or new_latch):
            return None
        why = None
        if new_latch:
            why, self.latch_reported = 'CLOCK_LATCHED:%s' % v['latched'], True
        elif not self.armed:
            return None
        elif stale:
            why = 'NET_STATUS_STALE'
        elif now - self.bad_since >= self.hold:
            why = 'INPUT_BLOCKED:%s' % (v['reason'] if v['ok'] is False else v['block'] or 'NOT_CONNECTED')
        if why is not None:
            self.armed = False
        return why


# ---------------------------------------------------------------- 복구 전 게이트 상태(I4)
def restore_gate_problem(status: Optional[Dict[str, Any]], publishers: int) -> Optional[str]:
    """복구(deserialize)를 해도 되는 게이트 상태인지. None이면 통과. 모르는 값은 거부한다(닫는 방향).

    통과 조건: 게이트 상태 발행자 정확히 1개, armed=False, arm 대기 없음, 맵핑 IDLE·STOPPED, 목표 상태 IDLE·활성 목표 없음.
    학습 메모: 지도를 바꾸면 위치·costmap이 순간적으로 달라진다. 승인이 남은 채로 바꾸면 옛 승인으로 새 지도 위를 움직일 수 있다."""
    if publishers != 1:
        return 'GATE_STATUS_PUBLISHERS:%s' % publishers
    if not isinstance(status, dict):
        return 'GATE_STATUS_UNAVAILABLE'
    if status.get('armed') is not False:
        return 'ARMED'
    if status.get('arm_pending') is not False:
        return 'ARM_PENDING'
    if status.get('mapping') not in ('IDLE', 'STOPPED'):
        return 'MAPPING_ACTIVE:%s' % str(status.get('mapping'))[:30]
    if status.get('state') != 'IDLE' or status.get('active') is not None:
        return 'GOAL_STATE:%s' % str(status.get('state'))[:30]
    return None


# ---------------------------------------------------------------- 비상 저장 메타데이터
def latest_checkpoint(root: Optional[Path]) -> Optional[Dict[str, Any]]:
    """체크포인트 저장소에서 가장 최근에 확정된 폴더(ckpt_NNNNNN)와 그 자세(참고용, 미검증). 없으면 None."""
    if root is None or not Path(root).is_dir():
        return None
    found = [p for p in Path(root).glob('*/ckpt_*') if p.is_dir() and p.name[5:].isdigit() and (p / 'manifest.json').is_file()]
    if not found:
        return None
    last = max(found, key=lambda p: (p / 'manifest.json').stat().st_mtime)
    out: Dict[str, Any] = {'path': str(last), 'manifest_mtime': (last / 'manifest.json').stat().st_mtime}
    try:
        m = json.loads((last / 'manifest.json').read_text())
        out['pose_map_frame_unverified'] = m.get('pose_map_frame')
        out['consistency'] = (m.get('consistency') or {}).get('level')
    except (OSError, ValueError, AttributeError):
        out['manifest_error'] = True
    return out


def emergency_record(reason: str, record: Optional[Dict[str, Any]], gate: Optional[Dict[str, Any]],
                     checkpoint: Optional[Dict[str, Any]], last_good_t_mono: Optional[float],
                     now_mono: float, now_wall: str) -> Dict[str, Any]:
    """EMERGENCY.json의 본문. 복구·주행 불가를 명시하고, 사람이 나중에 판단할 때 필요한 근거를 남긴다."""
    v = clock_view(record)
    g = gate if isinstance(gate, dict) else {}
    loc = g.get('localization') if isinstance(g.get('localization'), dict) else {}
    since = None if last_good_t_mono is None else round(now_mono - last_good_t_mono, 3)
    return {
        'schema': EMERGENCY_SCHEMA, 'map_class': CLASS_EMERGENCY, 'restore_allowed': False, 'driving_allowed': False,
        'tf_verified': False, 'complete': False, 'reason': str(reason)[:300],
        'saved_at': {'wall': now_wall, 'mono': round(now_mono, 3)},
        'clock': {k: v[k] for k in ('latched', 'ok', 'reason', 'connected', 'block', 'epoch', 'central_session_id', 't_mono')},
        'sensor_continuity': {'last_healthy_status_t_mono': last_good_t_mono, 'seconds_since_last_healthy': since,
                              'note': '정상 시각을 보지 못했으면 null. 이 값은 센서 연속성의 증명이 아니다.'},
        'gate_unverified': {k: g.get(k) for k in ('armed', 'mapping', 'state', 'central_session') if k in g},
        'localization_unverified': {k: loc.get(k) for k in ('ok', 'reason', 'age_s', 'pose') if k in loc},
        'last_checkpoint': checkpoint,
        'files': {},
        'note': 'TF·위치 정합을 확인하지 않은 보존본. 복구 도구는 불러오지 않으며 이 지도로 주행을 승인하지 않는다.',
    }


def write_json_new(path: Path, data: Dict[str, Any]) -> None:
    """덮어쓰지 않고 새로 쓴다."""
    with open(path, 'x', encoding='utf-8') as f:
        json.dump(data, f, ensure_ascii=False, indent=1)


def replace_json(path: Path, data: Dict[str, Any]) -> None:
    """이 도구가 방금 만든 표식 파일의 내용을 원자적으로 갱신한다(임시 파일 → 이름 바꾸기). 표식이 사라지는 순간이 없다."""
    tmp = Path(str(path) + '.tmp')
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding='utf-8')
    tmp.replace(path)


def file_hashes(folder: Path) -> Dict[str, Any]:
    out: Dict[str, Any] = {}
    for name in FILES:
        p = folder / name
        out[name] = {'bytes': p.stat().st_size, 'sha256': sha256(p)} if p.is_file() else None
    return out


def required_files_ok(hashes: Dict[str, Any], names: List[str] = list(FILES)) -> bool:
    return all(isinstance(hashes.get(n), dict) and hashes[n]['bytes'] > 0 for n in names)
