"""지도 체크포인트 '복구 묶음' 만들기·검증·되돌리기(ROS·네트워크 없음). 계약 초안 JOINT_CONTRACT §3·§4 대응 후보.

[왜 필요한가]
  restore1은 pose graph를 읽기 전에 체크포인트 폴더 **밖**의 앵커(<session>/anchors/ckpt_N.json)를 요구한다. ckpt 폴더만 옮기면 앵커가
  빠지고, 서버 지도 등록은 파일 이름이 다르다(graph.posegraph → map.posegraph). 그래서 저장소의 상대 배치를 그대로 담는 묶음과,
  서버 파일에서 원래 배치를 바이트 그대로 되돌리는 규칙이 필요하다.

[묶음 d5-map-checkpoint-bundle/1]
  <bundle>/<session>/ckpt_NNNNNN/{map.yaml, map.pgm, graph.posegraph, graph.data, manifest.json}
  <bundle>/<session>/anchors/ckpt_NNNNNN.json      ← 저장 노드가 확정 전에 만든 원본 바이트. 여기서 만들거나 고치지 않는다.
  <bundle>/BUNDLE.json                            ← 마지막에 원자적으로 씀. 전송 확인용 해시이며 **앵커가 아니다.**
  배치가 저장소와 같으므로 map_restore_core.static_verify(<bundle>, <ckpt>)가 그대로 동작한다.

[규칙]
  - 앵커 없는(또는 정적 검증에 실패한) 저장본으로는 복구 묶음을 만들지 않는다(보기 등록은 별도 경로).
  - 만들기·되돌리기는 새 폴더에만 한다. 중간 실패본은 '.staging'으로 남기고 지우지 않는다.
  - 등록·복구 검증 성공은 지도 VERIFIED, 지도 선택, 주행 승인과 무관하다.

단위: 크기 byte.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import shutil
import time
from pathlib import Path
from typing import Any, Callable, Dict, List

import map_checkpoint_core as core
import map_restore_core as restore

BUNDLE_SCHEMA = 'd5-map-checkpoint-bundle/1'
# 서버 지도 등록(map_registry)의 파일 이름 ↔ 체크포인트 이름. 내용은 바꾸지 않고 이름만 대응한다.
REGISTRY_NAMES = {'map.yaml': 'map.yaml', 'map.pgm': 'map.pgm', 'map.posegraph': 'graph.posegraph', 'map.posegraph.data': 'graph.data'}
HTTP_BODY_LIMIT = 48 * 1024 * 1024          # map_registry.MAX_HTTP_WRITE_BODY_BYTES와 같은 값(시험에서 대조)
POSEGRAPH_LIMIT = 128 * 1024 * 1024         # map_registry.MAX_POSEGRAPH_BYTES
_SESSION_RE = core.SESSION_RE


class BundleError(Exception):
    def __init__(self, code: str, detail: str = ''):
        super().__init__('%s %s' % (code, detail))
        self.code = code


def _sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _inside(a: Path, b: Path) -> bool:
    return a == b or b in a.parents


def _layout(session: str, name: str) -> List[str]:
    base = '%s/%s' % (session, name)
    return [base + '/' + f for f in list(core.FILES.values()) + ['manifest.json']] + ['%s/anchors/%s.json' % (session, name)]


def _write_new(path: Path, data: bytes) -> None:
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    with os.fdopen(fd, 'wb') as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())


def _finalize(staging: Path, final: Path, session: str, name: str, write_json: Callable[[Path, Any], None]) -> Dict[str, Any]:
    """staging의 파일로 BUNDLE.json을 쓰고, 묶음 전체를 정적 검증한 뒤 이름을 바꿔 확정한다."""
    entries = []
    for rel in _layout(session, name):
        data = (staging / rel).read_bytes()
        entries.append({'path': rel, 'size': len(data), 'sha256': _sha(data)})
    report = restore.static_verify(staging, staging / session / name)
    if not report.graph_load_permitted:
        raise BundleError('BUNDLE_SOURCE_NOT_VERIFIED', json.dumps(report.status))
    index = {'schema': BUNDLE_SCHEMA, 'session': session, 'checkpoint': name, 'files': entries,
             'manifest_sha256': report.manifest_sha256, 'consistency': report.manifest['consistency']['level'], 'created_wall': time.time(),
             'note': 'transfer checksums only; the anchor is anchors/*.json. Registration or restore never implies map VERIFIED or drive approval.'}
    write_json(staging / 'BUNDLE.json', index)
    if final.exists():
        raise BundleError('OUTPUT_EXISTS', str(final))
    os.rename(staging, final)
    return index


def _new_staging(bundle: Path, forbidden: Path = None) -> Path:
    bundle = Path(bundle).resolve()
    if bundle.exists():
        raise BundleError('OUTPUT_EXISTS', str(bundle))
    if forbidden is not None and (_inside(bundle, forbidden) or _inside(forbidden, bundle)):
        raise BundleError('OUTPUT_OVERLAPS_SOURCE', str(bundle))
    staging = bundle.with_name(bundle.name + '.staging')
    if staging.exists():
        raise BundleError('STAGING_EXISTS', str(staging))
    staging.mkdir(parents=True)
    return staging


def export_bundle(store_root: Path, checkpoint: Path, bundle: Path, write_json: Callable[[Path, Any], None]) -> Dict[str, Any]:
    """확정 저장본 → 새 묶음. 원본은 읽기만 한다."""
    store = Path(store_root).resolve()
    report = restore.static_verify(store, checkpoint)
    if not report.graph_load_permitted:
        raise BundleError('BUNDLE_SOURCE_NOT_VERIFIED', json.dumps(report.status))
    directory = Path(report.checkpoint)
    session, name = directory.parent.name, directory.name
    staging = _new_staging(bundle, store)
    for rel in _layout(session, name):
        src = store / rel
        if src.is_symlink() or not src.is_file():
            raise BundleError('SOURCE_FILE_MISSING', rel)
        (staging / rel).parent.mkdir(parents=True, exist_ok=True)
        _write_new(staging / rel, src.read_bytes())
    return _finalize(staging, Path(bundle).resolve(), session, name, write_json)


def verify_bundle(bundle: Path) -> Dict[str, Any]:
    """받은 묶음 검사. 문제 목록과 정적 검증 결과를 돌려준다(역직렬화하지 않는다)."""
    root = Path(bundle)
    out: Dict[str, Any] = {'ok': False, 'problems': [], 'static': None, 'checkpoint': None}
    problems = out['problems']
    if root.is_symlink() or not root.is_dir() or root.name.endswith('.staging'):
        problems.append('NOT_A_BUNDLE_DIR' if not root.name.endswith('.staging') else 'TRANSFER_INTERRUPTED')
        return out
    try:
        idx_path = root / 'BUNDLE.json'
        if idx_path.is_symlink() or not idx_path.is_file():
            problems.append('TRANSFER_INTERRUPTED')                       # 마지막에 쓰는 파일이 없다
            return out
        index = json.loads(idx_path.read_text())
        assert index['schema'] == BUNDLE_SCHEMA
        session, name = index['session'], index['checkpoint']
        assert isinstance(session, str) and _SESSION_RE.match(session) and restore.CONFIRMED_RE.match(name)
        listed = {e['path']: e for e in index['files']}
        assert set(listed) == set(_layout(session, name)) and len(index['files']) == len(listed)
    except (OSError, ValueError, KeyError, TypeError, AssertionError, AttributeError):
        problems.append('BUNDLE_INDEX_INVALID')
        return out
    present = set()
    for p in root.rglob('*'):
        if p.is_symlink():
            problems.append('SYMLINK:' + str(p.relative_to(root)))
        elif p.is_file():
            present.add(str(p.relative_to(root)))
    present.discard('BUNDLE.json')
    problems += ['BUNDLE_INCOMPLETE:' + p for p in sorted(set(listed) - present)]
    problems += ['BUNDLE_EXTRA_FILE:' + p for p in sorted(present - set(listed))]
    for rel in sorted(set(listed) & present):
        path = root / rel
        if path.stat().st_size != listed[rel]['size'] or core.sha256_file(path) != listed[rel]['sha256']:
            problems.append('TRANSFER_HASH_MISMATCH:' + rel)
    report = restore.static_verify(root, root / session / name)
    out['static'] = report.public()
    out['checkpoint'] = str(root / session / name)
    bad = ['%s=%s' % (k, v) for k, v in report.status.items() if v != restore.OK]
    problems += ['STATIC:' + b for b in bad]
    anchor_session = None
    try:
        anchor_session = json.loads((root / session / 'anchors' / (name + '.json')).read_text()).get('session')
    except (OSError, ValueError, AttributeError):
        pass
    if anchor_session is not None and anchor_session != session:
        problems.append('SESSION_MISMATCH')
    out['ok'] = not problems and report.graph_load_permitted
    return out


def registry_request(bundle: Path) -> Dict[str, Any]:
    """서버의 register_map_bundle_from_dir에 넘길 인자(관리자 로컬 등록, HTTP 48 MiB 한도와 무관). 호출은 서버 담당이 한다.

    manifest·anchor는 서버에 보관할 자리가 아직 없다(담당 협의 중). 여기서는 '보존해야 할 파일'로 함께 알려 준다."""
    checked = verify_bundle(bundle)
    if not checked['ok']:
        raise BundleError('BUNDLE_NOT_VERIFIED', ';'.join(checked['problems'])[:300])
    ckpt = Path(checked['checkpoint'])
    manifest = json.loads((ckpt / 'manifest.json').read_text())
    files = manifest['files']
    sizes = {k: files[k]['size'] for k in core.FILES}
    if max(sizes['posegraph'], sizes['data']) > POSEGRAPH_LIMIT:
        raise BundleError('POSEGRAPH_OVER_SERVER_LIMIT', str(sizes))
    base64_estimate = sum(4 * ((s + 2) // 3) for s in sizes.values())
    session = manifest['session']['central_session']
    return {'register_map_bundle_from_dir': {
                # 서버의 map_version_id는 label과 격자 내용으로 정해져, 같은 label·같은 격자에 pose graph만 다르면 충돌한다.
                'label': 'ckpt_%s_%s' % (session[:8], ckpt.name.split('_')[1]),
                'bundle_dir': str(ckpt), 'yaml_filename': 'map.yaml', 'pgm_filename': 'map.pgm', 'posegraph_filename': 'graph.posegraph',
                'posegraph_data_filename': 'graph.data', 'source_mode': 'SLAM_SAVED_BUNDLE', 'verification_status': 'UNVERIFIED',
                'expected_checksums': {'yaml_sha256': files['yaml']['sha256'], 'pgm_sha256': files['pgm']['sha256'],
                                       'posegraph_sha256': files['posegraph']['sha256'], 'posegraph_data_sha256': files['data']['sha256']}},
            'keep_with_registration': [str(ckpt / 'manifest.json'), str(ckpt.parent / 'anchors' / (ckpt.name + '.json'))],
            'size_bytes': sizes, 'http_base64_estimate_bytes': base64_estimate,
            'fits_http_limit': base64_estimate + 4096 <= HTTP_BODY_LIMIT, 'consistency': manifest['consistency']['level']}


def from_registry(files_dir: Path, manifest_bytes: bytes, anchor_bytes: bytes, bundle: Path,
                  write_json: Callable[[Path, Any], None]) -> Dict[str, Any]:
    """서버가 보관한 파일(map.*) + 원본 manifest·anchor → 원래 배치의 새 묶음. 바이트를 바꾸지 않으며, 다르면 검증에서 거부된다."""
    try:
        manifest = json.loads(manifest_bytes.decode('utf-8'))
        anchor = json.loads(anchor_bytes.decode('utf-8'))
        session, name = manifest['session']['central_session'], anchor['dir']
        assert _SESSION_RE.match(session) and restore.CONFIRMED_RE.match(name)
    except (ValueError, KeyError, TypeError, AssertionError, UnicodeDecodeError) as exc:
        raise BundleError('MANIFEST_OR_ANCHOR_INVALID', type(exc).__name__) from exc
    src = Path(files_dir).resolve()
    staging = _new_staging(bundle, src)
    ckpt = staging / session / name
    ckpt.mkdir(parents=True)
    for server_name, ckpt_name in REGISTRY_NAMES.items():
        p = src / server_name
        if p.is_symlink() or not p.is_file():
            raise BundleError('REGISTRY_FILE_MISSING', server_name)
        shutil.copyfile(p, ckpt / ckpt_name)
    _write_new(ckpt / 'manifest.json', manifest_bytes)
    (staging / session / 'anchors').mkdir()
    _write_new(staging / session / 'anchors' / (name + '.json'), anchor_bytes)
    return _finalize(staging, Path(bundle).resolve(), session, name, write_json)
