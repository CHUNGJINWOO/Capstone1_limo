#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 자동 맵핑 시험 기록을 한 번에 새 폴더로 보존한다. 원본은 읽기만 하고 지우지 않는다. ROS·네트워크 없음.

[모으는 것]
  --central <기록 폴더>(여러 번)  Central 로그·net_status·저장본·체크포인트·비상 저장본
  --v6 <V6 실행 사본>             그 기록의 시간 범위(시작~마지막 수정, 여유 120 s)와 겹치는 candidate/central/runs/*(gate_log·launcher 등)
  --server-data <서버 data>       같은 폴더의 collect_web_evidence.py로 뽑은 표(토큰 열 제외 — 그 도구의 규칙)
  --extra <폴더>(여러 번)          LIMO에서 이미 받아 둔 기록, 화면 캡처 등
[빼는 것] 키·인증서·토큰·비밀(이름 규칙), keystore·secrets 폴더, 소켓·심볼릭 링크. 뺀 항목은 이름만 manifest에 적는다.
  이름 규칙이므로 증명이 아니다 — 보존본은 외부에 올리지 않는다.
[남기는 것] manifest.json(출처·파일 수·저장본 등급·복구 판정), SHA256SUMS. 복사본의 해시를 원본과 다시 대조한다.
[종료값] 0 완료(EVIDENCE_OK), 1 해시 불일치·일부 실패, 2 인자 오류.

사용: collect_automap_evidence.py --out <새 폴더(/tmp 밖)> --central <OUT> [--central <OUT2>] [--v6 <V6>] [--server-data <dir>] [--extra <dir>]
"""
from __future__ import annotations

import argparse
import datetime
import fnmatch
import hashlib
import json
import os
import shutil
import stat
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / 'candidate' / 'central'))
import map_preserve_core as pc                                       # noqa: E402

SECRET_FILES = ('*.hmac', '*.pem', '*.key', '*.p7s', '*.p12', '*.token', 'auth.json', '*secret*', '*token*', '*password*',
                '*.env', 'id_rsa*', 'id_ed25519*')
SECRET_DIRS = ('secrets', 'keystore', 'ks', 'central_ks', 'enclaves', 'private', 'ipc')


def is_secret(name: str) -> bool:
    low = name.lower()
    return any(fnmatch.fnmatch(low, p) for p in SECRET_FILES)


def sha256(path: Path) -> str:
    return pc.sha256(path)


def copy_tree(src: Path, dst: Path, skipped: list, errors: list) -> int:
    """규칙에 맞는 일반 파일만 복사하고, 복사본의 해시를 원본과 대조한다. 반환: 복사한 파일 수."""
    n = 0
    for root, dirs, files in os.walk(src, followlinks=False):
        keep = []
        for d in sorted(dirs):
            p = Path(root) / d
            if d.lower() in SECRET_DIRS or p.is_symlink():
                skipped.append(str(p))
            else:
                keep.append(d)
        dirs[:] = keep
        for name in sorted(files):
            p = Path(root) / name
            try:
                mode = os.lstat(p).st_mode
                if not stat.S_ISREG(mode) or is_secret(name):
                    skipped.append(str(p))
                    continue
                target = dst / p.relative_to(src)
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(p, target)
                a, b = sha256(p), sha256(target)
                if a != b:                       # 실행 중인 로그는 복사 중에 늘어날 수 있다: 숨기지 않고 남긴다
                    errors.append('HASH_CHANGED_DURING_COPY %s' % p)
                n += 1
            except OSError as exc:
                errors.append('%s %s' % (type(exc).__name__, p))
    return n


def start_time(central: Path) -> float:
    """기록 폴더의 시작 시각(epoch s). central_real_log.txt 첫 줄의 ISO 시각, 없으면 폴더 수정 시각."""
    try:
        first = (central / 'central_real_log.txt').read_text().split()[0]
        return datetime.datetime.fromisoformat(first).timestamp()
    except (OSError, ValueError, IndexError):
        return central.stat().st_mtime


def file_times(folder: Path) -> list:
    out = []
    for p in folder.rglob('*'):
        try:
            if stat.S_ISREG(os.lstat(p).st_mode):
                out.append(p.stat().st_mtime)
        except OSError:
            continue
    return out


def runs_for(runs: Path, centrals: list) -> list:
    """Central 기록들의 시간 범위와 겹치는 실행 폴더만 고른다(다른 시각의 세션 기록이 섞이지 않게)."""
    windows = [(start_time(c) - 120.0, max(file_times(c), default=start_time(c)) + 120.0) for c in centrals]
    chosen = []
    for run in sorted(p for p in runs.glob('*') if p.is_dir()):
        times = file_times(run)
        if times and any(min(times) <= until and max(times) >= since for since, until in windows):
            chosen.append(run)
    return chosen


def describe_maps(root: Path) -> list:
    out = []
    for folder in sorted({p.parent for pat in ('map.pgm', 'graph.posegraph', pc.EMERGENCY_MARKER, pc.INCOMPLETE_MARKER)
                          for p in root.rglob(pat)}):
        grade, why = pc.classify(folder)
        if folder.name.startswith('ckpt_'):
            grade, why = 'CHECKPOINT', '복구 도구의 입력이 아닌 주기 저장본'
        out.append({'dir': str(folder.relative_to(root)), 'map_class': grade, 'reason': why})
    return out


def restore_results(root: Path) -> list:
    out = []
    for p in sorted(root.rglob('verify.json')):
        try:
            d = json.loads(p.read_text())
            out.append({'file': str(p.relative_to(root)), 'pass': d.get('pass'), 'compare': d.get('baseline_compare')})
        except (OSError, ValueError):
            out.append({'file': str(p.relative_to(root)), 'pass': None, 'error': 'UNREADABLE'})
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--central', action='append', default=[])
    ap.add_argument('--v6')
    ap.add_argument('--server-data')
    ap.add_argument('--extra', action='append', default=[])
    a = ap.parse_args(argv)
    out = Path(a.out).resolve()
    sources = [Path(p).resolve() for p in a.central + a.extra]
    if out.exists() or str(out).startswith('/tmp/') and not os.environ.get('EVIDENCE_ALLOW_TMP'):
        print('EVIDENCE_REFUSED 새 폴더(/tmp 밖)가 필요하다: %s' % out)
        return 2
    if not a.central and not a.extra:
        print('EVIDENCE_REFUSED --central 또는 --extra가 필요하다')
        return 2
    missing = [str(p) for p in sources if not p.is_dir()]
    if missing or any(out == p or p in out.parents for p in sources):
        print('EVIDENCE_REFUSED 없는 출처이거나 출처 안에 저장하려 한다: %s' % (missing or out))
        return 2
    out.mkdir(parents=True, mode=0o700)
    skipped, errors, manifest = [], [], {'created': datetime.datetime.now().astimezone().isoformat(), 'sources': []}
    for kind, folders in (('central', a.central), ('extra', a.extra)):
        for i, folder in enumerate(folders):
            src = Path(folder).resolve()
            name = '%s_%02d_%s' % (kind, i, src.name)
            manifest['sources'].append({'kind': kind, 'from': str(src), 'to': name,
                                        'files': copy_tree(src, out / name, skipped, errors)})
    if a.v6 and a.central:
        for run in runs_for(Path(a.v6).resolve() / 'candidate/central/runs', [Path(p).resolve() for p in a.central]):
            name = 'central_run_%s' % run.name
            manifest['sources'].append({'kind': 'central_run', 'from': str(run), 'to': name,
                                        'files': copy_tree(run, out / name, skipped, errors)})
    if a.server_data:
        tool = HERE / 'collect_web_evidence.py'
        r = subprocess.run([sys.executable, '-I', str(tool), '--data-dir', a.server_data, '--out', str(out / 'server_evidence')],
                           capture_output=True, text=True, timeout=180) if tool.is_file() else None
        if r is None or r.returncode != 0:
            errors.append('SERVER_EVIDENCE_FAILED %s' % ('tool missing' if r is None else (r.stderr or r.stdout)[-300:]))
        manifest['sources'].append({'kind': 'server_data', 'from': a.server_data, 'to': 'server_evidence'})
    left = [str(p) for p in out.rglob('*') if p.is_file() and is_secret(p.name)]
    if left:
        errors.append('SECRET_LIKE_FILES_IN_COPY %s' % left[:5])
    manifest.update(maps=describe_maps(out), restore_results=restore_results(out), skipped=sorted(skipped), errors=errors)
    pc.write_json_new(out / 'manifest.json', manifest)
    with open(out / 'SHA256SUMS', 'x') as f:
        for p in sorted(x for x in out.rglob('*') if x.is_file() and x.name != 'SHA256SUMS'):
            f.write('%s  ./%s\n' % (sha256(p), p.relative_to(out)))
    classes = {}
    for m in manifest['maps']:
        classes[m['map_class']] = classes.get(m['map_class'], 0) + 1
    print('%s dir=%s files=%d skipped=%d maps=%s errors=%d' % ('EVIDENCE_OK' if not errors else 'EVIDENCE_WITH_ERRORS', out,
          sum(s.get('files', 0) for s in manifest['sources']), len(skipped), classes, len(errors)))
    for e in errors[:10]:
        print('  ' + e)
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
