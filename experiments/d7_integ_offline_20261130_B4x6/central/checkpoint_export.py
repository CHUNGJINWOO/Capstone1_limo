#!/usr/bin/env python3
"""[통합 후보 2026-11-30 Claude-03] 확정된 지도 체크포인트 → 기존 Map Registry 업로드 요청(JSON) 변환기. ROS·네트워크를 쓰지 않는다.

왜 필요한가
  분산 모드의 웹 저장(save)은 map_saver_cli로 PGM·YAML만 남긴다. 체크포인트(map_checkpoint_core)는 pose graph까지 4개 파일을 검증해 두지만
  웹 등록으로 이어지는 경로가 없다. scripts/register_saved_map.py는 파일 이름이 다르고 'PGM과 pose graph가 같은 시점'이라고 고정해서 적으므로
  TIME_SKEWED 체크포인트에 쓰면 근거 없는 정보가 등록된다. 그래서 기존 API(POST /api/v1/map-registry/maps)의 요청 본문만 만든다.
하는 일과 하지 않는 일
  - 변환 전에 기존 CheckpointStore.verify로 manifest·크기·SHA-256·pose graph 머리표를 다시 확인한다(판정 코드를 새로 만들지 않는다).
  - 확인한 뒤 읽은 바이트의 해시를 manifest와 한 번 더 비교한다(확인과 읽기 사이에 파일이 바뀐 경우를 막는다).
  - 일관성 수준(CONSISTENT/TIME_SKEWED/UNKNOWN_MOTION)을 note에 그대로 남긴다. CONSISTENT가 아니면 --accept-level로 명시해야 한다.
  - 업로드·인증·지도 선택·적용·주행 승인은 하지 않는다. 서버는 항상 UNVERIFIED로 등록한다. 원본은 읽기만 하고 출력은 덮어쓰지 않는다.
한계: 파일 검증일 뿐이다. 지도가 실제 공간과 맞는지, pose graph를 불러올 수 있는지는 확인하지 않는다(복구는 candidate_restore1의 몫).
사용: checkpoint_export.py --central <candidate/central 폴더> --checkpoint <ckpt_NNNNNN> --floor-id F --label L --out <새 파일> [--area-id A] [--accept-level TIME_SKEWED|UNKNOWN_MOTION]
"""
import argparse
import base64
import hashlib
import json
import os
import sys
from pathlib import Path

MAX_BODY = 48 * 1024 * 1024        # 기존 서버 map_registry.MAX_HTTP_WRITE_BODY_BYTES와 같은 값(시험에서 대조)
LEVELS = ('CONSISTENT', 'TIME_SKEWED', 'UNKNOWN_MOTION')


class ExportError(Exception):
    def __init__(self, code, detail=''):
        super().__init__('%s %s' % (code, detail))
        self.code = code


def build_request(core, directory, floor_id, label, area_id=None, accept_level=None):
    """[학습 주석] core는 map_checkpoint_core 모듈이다(기존 검증 코드를 그대로 쓴다). 반환값은 업로드 요청 dict."""
    d = Path(directory)
    if d.is_symlink() or any((d / n).is_symlink() for n in list(core.FILES.values()) + ['manifest.json']):
        raise ExportError('SYMLINK_REFUSED')              # 확인한 파일과 다른 파일을 읽게 만드는 링크를 거부한다
    try:
        manifest = core.CheckpointStore.verify(d)
    except core.CheckpointError as exc:
        raise ExportError('CHECKPOINT_INVALID', str(exc)) from exc
    level = (manifest.get('consistency') or {}).get('level')
    if level not in LEVELS:
        raise ExportError('LEVEL_UNKNOWN', repr(level))
    if level != 'CONSISTENT' and accept_level != level:
        raise ExportError('LEVEL_NOT_ACCEPTED', level)
    blobs = {}
    for key, name in core.FILES.items():
        blobs[key] = (d / name).read_bytes()
        if hashlib.sha256(blobs[key]).hexdigest() != manifest['files'][key]['sha256']:
            raise ExportError('CHANGED_AFTER_VERIFY', name)
    raw = (d / 'manifest.json').read_bytes()
    if json.loads(raw) != manifest:
        raise ExportError('CHANGED_AFTER_VERIFY', 'manifest.json')
    msha = hashlib.sha256(raw).hexdigest()
    skew = manifest['consistency'].get('raster_to_graph_skew_s')
    note = ('checkpoint %s manifest_sha256=%s consistency=%s save_span_s=%s; raster and pose graph are separate saves; '
            'restore, localization and navigation NOT verified' % (d.name, msha, level, skew))
    body = {'floor_id': floor_id, 'label': label, 'source_mode': 'SLAM_SAVED_BUNDLE', 'verification_status': 'UNVERIFIED',
            'threshold_policy': 'reject', 'note': note,
            'lineage': {'mapping_mode': 'NEW_MAP', 'parent_map_version_id': None, 'session_id': 'ckpt_' + msha[:24]},
            'expected_checksums': {'yaml_sha256': manifest['files']['yaml']['sha256'], 'pgm_sha256': manifest['files']['pgm']['sha256']},
            'yaml_b64': base64.b64encode(blobs['yaml']).decode(), 'pgm_b64': base64.b64encode(blobs['pgm']).decode(),
            'posegraph_b64': base64.b64encode(blobs['posegraph']).decode(),
            'posegraph_data_b64': base64.b64encode(blobs['data']).decode()}
    if area_id is not None:
        body['area_id'] = area_id
    size = len(json.dumps(body).encode())
    if size > MAX_BODY:
        raise ExportError('REQUEST_TOO_LARGE', '%d > %d' % (size, MAX_BODY))     # 조용히 pose graph를 빼지 않는다
    return body


def main(argv=None):
    ap = argparse.ArgumentParser()
    for n in ('central', 'checkpoint', 'floor-id', 'label', 'out'):
        ap.add_argument('--' + n, required=True)
    ap.add_argument('--area-id')
    ap.add_argument('--accept-level', choices=LEVELS[1:])
    a = ap.parse_args(argv)
    sys.path.insert(0, str(Path(a.central).resolve()))
    import map_checkpoint_core as core
    try:
        body = build_request(core, a.checkpoint, a.floor_id, a.label, a.area_id, a.accept_level)
        fd = os.open(a.out, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)          # 있으면 실패(덮어쓰기 없음)
    except ExportError as exc:
        print('EXPORT_REFUSED', exc)
        return 2
    except FileExistsError:
        print('EXPORT_REFUSED OUTPUT_EXISTS')
        return 3
    with os.fdopen(fd, 'w') as f:
        json.dump(body, f)
        f.flush()
        os.fsync(f.fileno())
    print('EXPORT_READY %s (업로드하지 않음, 등록 상태는 UNVERIFIED) %s' % (a.out, body['note']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
