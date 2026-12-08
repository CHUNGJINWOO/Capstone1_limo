#!/usr/bin/env python3
"""vnet 시험의 원자료를 보관한 뒤에만 임시 폴더를 지운다. 시험 프로세스가 모두 끝난 뒤 실행기(바깥 단계)가 부른다.

사용: preserve_raw.py <실행 폴더> <보관 최상위> --repo <저장소> [--test-rc N] [--keep]
입력: <실행 폴더>/tmp_paths.tsv — 이 실행이 만든 임시 폴더 목록("종류<TAB>경로").
  ipc    원시 패킷 기록(link.pcap, cap.bin) 등 일반 파일을 보관한다(소켓은 자료가 아니라 제외).
  fleet  Fleet 서버 data/와 Agent agent_state/를 그대로 복사한다. 인증 자료(secrets/, auth.json, *.token·*.key 등)는 보관하지 않는다.
  sec·clk  시험용 인증 키만 있는 폴더라 보관하지 않는다.
원칙: 원본은 읽기만 한다(원본 DB를 SQLite로 열지 않는다. 무결성 검사는 따로 만든 검사용 사본에서 한다).
      복사본·원본의 SHA-256이 모두 같아야 한다. 하나라도 실패하면 어떤 임시 폴더도 지우지 않고 종료 코드 76으로 알린다.
      지우기 전에 evidence_rules(검증 도구와 같은 규칙)로 보관본을 다시 읽는다. 필수 증거 누락·불일치도 '실패'다.
      보관 폴더는 새로 만들며(0700, 파일 0600) 덮어쓰지 않는다. 저장소에서 git이 무시하는 경로가 아니면 실패다.
시험 판정(PASS/FAIL)은 바꾸지 않는다. 중단된 시험도 남아 있는 자료를 같은 방법으로 보관한다.
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import sqlite3
import stat
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))      # -I 실행은 스크립트 폴더를 찾지 않는다
import evidence_rules                                         # noqa: E402

NAME = {'ipc': r'd5ipc-[A-Za-z0-9]{6}', 'sec': r'd5sec-[A-Za-z0-9]{6}', 'clk': r'd5clk-[A-Za-z0-9]{6}', 'fleet': r'd5fleet-[a-z0-9_]{8}'}
KEY_ONLY = ('sec', 'clk')
CREDENTIAL_SUFFIX = ('.token', '.key', '.hmac', '.pem', '.p7s')


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def excluded(kind, rel):
    """보관하지 않는 사유(없으면 None)."""
    if kind == 'fleet' and rel.parts[0] == 'secrets':
        return 'credential directory'
    if rel.name.lower() == 'auth.json' or rel.name.lower().endswith(CREDENTIAL_SUFFIX):
        return 'credential file'
    return None


def copy_verified(src, dst):
    dst.parent.mkdir(parents=True, exist_ok=True)
    h = hashlib.sha256()
    fd = os.open(dst, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with open(src, 'rb') as s, os.fdopen(fd, 'wb') as d:
        for block in iter(lambda: s.read(1 << 20), b''):
            h.update(block)
            d.write(block)
        d.flush()
        os.fsync(d.fileno())
    digest = h.hexdigest()
    if sha(dst) != digest or sha(src) != digest:
        raise RuntimeError('hash mismatch (source changed or copy damaged)')
    return digest


def allowed_roots(kind, test_root):
    """임시 폴더가 있어야 하는 최상위. 실행기는 ipc·sec·clk를 /tmp에 만들고, Fleet은 파이썬 기본 위치(TMPDIR이 있으면 그곳)에 만든다."""
    if test_root:
        return {test_root.rstrip('/') or '/'}
    roots = {'/tmp'}
    if kind == 'fleet' and os.environ.get('TMPDIR'):
        roots.add(os.environ['TMPDIR'].rstrip('/') or '/')
    return roots


def read_records(out, test_root, problems):
    rows = []
    try:
        lines = (out / 'tmp_paths.tsv').read_text().splitlines()
    except OSError as exc:
        problems.append('NO_TEMP_RECORD:%s' % type(exc).__name__)
        return rows
    for line in lines:
        kind, _, text = line.partition('\t')
        p = Path(text)
        if kind not in NAME or str(p.parent) not in allowed_roots(kind, test_root) or not re.fullmatch(NAME[kind], p.name):
            problems.append('INVALID_TEMP_RECORD:%s' % line[:120])
        elif p.is_symlink() or not p.is_dir() or p.stat().st_uid != os.getuid():
            problems.append('TEMP_NOT_OWN_DIRECTORY:%s' % p)
        elif (kind, p) not in rows:
            rows.append((kind, p))
    if not any(k == 'ipc' for k, _ in rows):
        problems.append('NO_IPC_DIRECTORY_RECORDED')
    return rows


def check_database(dest, kind_dir, rel, problems):
    """보관본의 SQLite를 검사용 사본에서 연다(보관본도 바꾸지 않는다)."""
    verify = dest / 'verify_copy' / kind_dir / rel.parent
    for suffix in ('', '-wal', '-shm'):
        src = dest / kind_dir / rel.parent / (rel.name + suffix)
        if src.exists():
            copy_verified(src, verify / (rel.name + suffix))
    try:
        con = sqlite3.connect(verify / rel.name)
        result = [r[0] for r in con.execute('PRAGMA integrity_check')]
        con.close()
    except sqlite3.Error as exc:
        result = ['ERROR:%s' % exc]
    if result != ['ok']:
        problems.append('DB_INTEGRITY:%s/%s:%s' % (kind_dir, rel, str(result)[:120]))
    return result


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('run_dir')
    ap.add_argument('dest_root')
    ap.add_argument('--repo', required=True)
    ap.add_argument('--test-rc', default='unknown')
    ap.add_argument('--keep', action='store_true', help='보관만 하고 임시 폴더를 지우지 않는다(누수 의심 등)')
    a = ap.parse_args(argv)
    os.umask(0o077)
    out, repo = Path(a.run_dir).resolve(), Path(a.repo).resolve()
    dest_root = Path(a.dest_root).resolve()
    # 오프라인 검증용: 임시 폴더 최상위를 바꾸면 git 검사를 건너뛰는 대신 어떤 경우에도 지우지 않는다.
    test_root = os.environ.get('D5_RAW_TEMP_ROOT')
    keep = a.keep or bool(test_root)
    dest = dest_root / out.name
    problems, files, skipped, databases, rows = [], [], [], {}, []
    try:
        rows = read_records(out, test_root, problems)
        if not test_root and subprocess.run(['git', '-C', str(repo), 'check-ignore', '-q', str(dest / 'x')]).returncode != 0:
            raise RuntimeError('destination is not ignored by git')
        dest_root.mkdir(parents=True, exist_ok=True)
        note = dest_root / 'DO_NOT_SYNC.txt'
        if not note.exists():
            note.write_text('시험 원자료(민감). Git 추적·Google Drive 동기화·업로드·공유 대상에서 제외한다.\n')
        dest.mkdir(mode=0o700)                      # 이미 있으면 실패: 덮어쓰지 않는다
        for index, (kind, path) in enumerate(rows):
            if kind in KEY_ONLY:
                skipped.append({'kind': kind, 'path': '(전체)', 'reason': 'test credentials only'})
                continue
            kind_dir = '%02d_%s' % (index, kind)
            found = set()
            for src in sorted(path.rglob('*')):
                rel = src.relative_to(path)
                st = os.lstat(src)
                if stat.S_ISDIR(st.st_mode):
                    continue
                why = excluded(kind, rel) or (None if stat.S_ISREG(st.st_mode) else 'not a regular file')
                if why:
                    skipped.append({'kind': kind, 'path': str(rel), 'bytes': st.st_size, 'reason': why})
                    continue
                digest = copy_verified(src, dest / kind_dir / rel)
                files.append({'kind': kind, 'path': '%s/%s' % (kind_dir, rel), 'bytes': st.st_size, 'sha256': digest})
                found.add(str(rel))
            for name in sorted(found):
                if name.endswith('.db'):
                    databases['%s/%s' % (kind_dir, name)] = check_database(dest, kind_dir, Path(name), problems)
            # 평문 토큰이 보관본에 섞였는지 확인한다(값은 출력·기록하지 않는다).
            if kind == 'fleet':
                tokens = [t.read_bytes().strip() for t in (path / 'secrets').glob('*.token')]
                for f in (dest / kind_dir).rglob('*'):
                    if f.is_file() and any(t and t in f.read_bytes() for t in tokens):
                        problems.append('PLAINTEXT_TOKEN_IN_EVIDENCE:%s' % f.relative_to(dest))
        problems += evidence_rules.evidence_problems(dest, evidence_rules.run_scenario(out), {k for k, _ in rows}, files)
        status = 'OK' if not problems else 'FAILED'
        manifest = {'run': out.name, 'created': time.strftime('%Y-%m-%dT%H:%M:%S%z'), 'test_rc': a.test_rc, 'status': status,
                    'problems': problems, 'files': files, 'excluded': skipped, 'database_integrity_on_copy': databases,
                    'handling': 'sensitive; not for git, Drive sync, upload or sharing'}
        (dest / 'MANIFEST.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=1))
    except Exception as exc:                        # 어떤 실패든 삭제하지 않는다
        problems.append('PRESERVE_ERROR:%s:%s' % (type(exc).__name__, str(exc)[:160]))
        manifest = {'run': out.name, 'test_rc': a.test_rc, 'status': 'FAILED', 'problems': problems, 'files': files, 'excluded': skipped,
                    'database_integrity_on_copy': databases}
    temps = []
    delete = manifest['status'] == 'OK' and not keep
    for kind, path in rows:
        action = 'kept'
        if delete:
            try:
                shutil.rmtree(path)
                action = 'deleted'
            except OSError as exc:
                action = 'delete_failed:%s' % type(exc).__name__
        temps.append({'kind': kind, 'path': str(path), 'action': action})
    try:
        where = str(dest.relative_to(repo))
    except ValueError:
        where = str(dest)
    manifest.update(archive=where, temp_directories=temps)
    with open(out / 'raw_evidence.json', 'x') as f:
        json.dump(manifest, f, ensure_ascii=False, indent=1)
    print('RAW_PRESERVE=%s files=%d archive=%s temp=%s' % (manifest['status'], len(files), where, sorted({t['action'] for t in temps})))
    for p in problems:
        print('RAW_PRESERVE_PROBLEM ' + p)
    return 0 if manifest['status'] == 'OK' else 76


if __name__ == '__main__':
    sys.exit(main())
