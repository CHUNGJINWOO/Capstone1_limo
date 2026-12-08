#!/usr/bin/env python3
"""[통합 준비 2026-11-30 Claude-03] 수정 후보 접수 검사기. 동결본은 읽기만 하고, 패치는 임시 사본에만 적용한다.

결과의 뜻(통과·승인·통합을 뜻하는 결과는 없다)
  READY_FOR_REVIEW(0): 형식·해시·경계·적용이 맞아 사람이 검토하고 시험을 시작할 수 있다. 시험 통과나 통합 승인이 아니다.
  HOLD(10)           : 형식은 맞지만 미해결 항목·통과하지 못한 시험·남의 담당 파일·보존 대상 변경이 있다. 통합하지 않고 검토만 한다.
  REJECTED(20)       : 기준선·해시·패치·경로·신고 내용이 맞지 않는다. 다시 제출해야 한다.
제출 폴더의 submission.json(schema 'limo.intake/1')
  owner: Claude-03|04|05|06 · base_manifest_sha256: V3e baseline/candidate.sha256 파일의 SHA-256
  patch, patch_sha256: candidate/ 기준 -p1 통합 diff · files: {"candidate/...": {"base": sha256|null(새 파일), "new": sha256}}
  tests: [{name, level, status, log, log_sha256}]  level: static|unit|isolated|gazebo  status: PASS|FAIL|SKIP|NOT_RUN
         (NOT_RUN·SKIP은 log 없이 적을 수 있다. PASS·FAIL은 비어 있지 않은 로그가 필요하다)
  unverified: [미검증 항목]  ·  blocking: [해결 전에는 통합하면 안 되는 항목]
확인하지 못하는 것: 코드가 올바른지·안전한지, 로그 내용이 사실인지, 시험이 충분한지. 이 도구는 시험을 실행하지 않는다.
사용: candidate_intake.py --base <V3e 폴더> --submission <제출 폴더> [--out <새 json>]
"""
import argparse
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path, PurePosixPath

SCHEMA = 'limo.intake/1'
CODES = {'READY_FOR_REVIEW': 0, 'HOLD': 10, 'REJECTED': 20}
OWNERS = ('Claude-03', 'Claude-04', 'Claude-05', 'Claude-06')
LEVELS, STATUSES = ('static', 'unit', 'isolated', 'gazebo'), ('PASS', 'FAIL', 'SKIP', 'NOT_RUN')
SHARED = re.compile(r'^candidate/(gate|launch|edge_link|safety)/')
CENTRAL05 = re.compile(r'^candidate/central/map_(checkpoint|restore)_')
AGENT = 'candidate/fleet_control/agent/limo_robot_agent/limo_robot_agent/'
JOINT_AGENT = {AGENT + n for n in ('map_save_worker.py', 'supervisor.py', 'agent_node.py', 'motion_watchdog.py')}
ADAPTER = AGENT + 'distributed_adapter.py'
# 사용자가 보존하라고 한 V3e의 강화된 하트비트 검사(문자열이 그대로 있어야 한다. 바뀌면 사람이 검토하도록 HOLD로 둔다)
HEARTBEAT_LINES = ("hb_age = binder.get('edge_heartbeat_age_s')",
                   "'connected': e.get('link_connected') is True and type(hb_age) in (int, float) and 0 <= hb_age < 0.5,")
HEX = re.compile(r'^[0-9a-f]{64}$')


class Reject(Exception):
    pass


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def safe_rel(text, prefix=''):
    """[학습 주석] 제출자가 적은 경로로 폴더 밖을 읽거나 쓰지 못하게 막는다('..', 절대 경로, 이상한 문자 거부)."""
    if not isinstance(text, str) or not re.fullmatch(r'[A-Za-z0-9_./+-]+', text):
        raise Reject('UNSAFE_PATH %r' % (text,))
    p = PurePosixPath(text)
    if p.is_absolute() or '..' in p.parts or str(p) != text or not text.startswith(prefix):
        raise Reject('UNSAFE_PATH %r' % text)
    return text


def inside(root, rel):
    """root 아래의 일반 파일만 허용한다(중간 폴더나 파일이 심볼릭 링크면 거부)."""
    cur = Path(root)
    for part in PurePosixPath(rel).parts:
        cur = cur / part
        if cur.is_symlink():
            raise Reject('SYMLINK ' + rel)
    if not cur.is_file():
        raise Reject('FILE_MISSING ' + rel)
    return cur


def load_base(base):
    """동결본 전체를 기준선 목록과 대조한다. 하나라도 다르거나 목록에 없는 파일이 있으면 어떤 후보도 받지 않는다."""
    mf, want = inside(base, 'baseline/candidate.sha256'), {}
    for line in mf.read_text().splitlines():
        digest, _, name = line.partition('  ')
        # V3e 목록에는 clock_ingest 등 candidate 밖의 제품 파일도 있다(첫 시험 u1에서 발견). 모두 대조하되 패치는 candidate/만 받는다.
        want[safe_rel(name.removeprefix('./'))] = digest
    if not any(n.startswith('candidate/') for n in want):
        raise Reject('BASE_MANIFEST_EMPTY')
    for name, digest in want.items():
        if sha(inside(base, name)) != digest:
            raise Reject('BASE_CHANGED ' + name)
    for p in (Path(base) / 'candidate').rglob('*'):
        rel = p.relative_to(base).as_posix()
        if (p.is_symlink() or p.is_file()) and rel not in want and '__pycache__' not in p.parts and not rel.startswith('candidate/central/runs/'):
            raise Reject('BASE_EXTRA_FILE ' + rel)
    return want, sha(mf)


def patch_paths(text):
    """패치가 건드리는 경로. 이름 변경·삭제·권한 변경·이진 패치는 이 검사기로 확인할 수 없으므로 거부한다."""
    bad = re.search(r'^(rename |copy |similarity |dissimilarity |old mode|new mode|deleted file|GIT binary|Binary files |Index: |Prereq:)', text, re.M)
    if bad:
        raise Reject('PATCH_UNSUPPORTED ' + bad.group(0).strip())
    for m in re.finditer(r'^new file mode (\d+)', text, re.M):
        if m.group(1) != '100644':
            raise Reject('PATCH_UNSUPPORTED new file mode ' + m.group(1))
    strip = lambda h: h.split('\t')[0].strip()
    out, lines, i = [], text.splitlines(), 0
    while i < len(lines):
        if not (lines[i].startswith('--- ') and i + 1 < len(lines) and lines[i + 1].startswith('+++ ')):
            if lines[i].startswith(('--- ', '+++ ', '@@ ', '*** ')):
                raise Reject('PATCH_MALFORMED line %d' % (i + 1))
            i += 1
            continue
        old, new = strip(lines[i][4:]), strip(lines[i + 1][4:])
        if not new.startswith('b/') or (old != '/dev/null' and old != 'a/' + new[2:]):
            raise Reject('PATCH_HEADER %s -> %s' % (old, new))
        out.append((safe_rel(new[2:], 'candidate/'), old == '/dev/null'))
        i, hunks = i + 2, 0
        while i < len(lines) and lines[i].startswith('@@ '):
            m = re.match(r'@@ -\d+(?:,(\d+))? \+\d+(?:,(\d+))? @@', lines[i])
            if not m:
                raise Reject('PATCH_MALFORMED line %d' % (i + 1))
            o, n = (int(x) if x is not None else 1 for x in m.groups())
            i, hunks = i + 1, hunks + 1
            while o > 0 or n > 0:                          # 덩어리 안의 '--- ' 줄을 파일 머리말로 잘못 읽지 않게 줄 수로 센다
                c = lines[i][:1] if i < len(lines) else None
                if c in (' ', ''):
                    o, n = o - 1, n - 1
                elif c == '-':
                    o -= 1
                elif c == '+':
                    n -= 1
                elif c != '\\':
                    raise Reject('PATCH_MALFORMED line %d' % (i + 1))
                i += 1
            if o < 0 or n < 0:
                raise Reject('PATCH_MALFORMED hunk_count')
        if not hunks:
            raise Reject('PATCH_NO_HUNK ' + out[-1][0])
    names = [p for p, _ in out]
    if not names or len(set(names)) != len(names):
        raise Reject('PATCH_EMPTY_OR_DUPLICATE_FILES')
    return dict(out)


def boundary(owner, path):
    """담당 경계. 문제가 없으면 None, 다른 담당과 합의해야 하면 그 이유."""
    if owner == 'Claude-03':
        return None
    if SHARED.match(path):
        return 'SHARED_NEEDS_CLAUDE03'
    if owner == 'Claude-06':
        return 'DDS_CHANGE_NEEDS_FILE_OWNER'
    if path in JOINT_AGENT or (path.startswith('candidate/fleet_control/') and 'watchdog' in path.rsplit('/', 1)[-1]):
        return 'JOINT_OR_WATCHDOG_FILE'
    if owner == 'Claude-04' and path == ADAPTER:
        return 'ADAPTER_SHUTDOWN_SHARED_WITH_CLAUDE06'
    if owner == 'Claude-04' and path.startswith('candidate/fleet_control/'):
        return None
    if owner == 'Claude-05' and CENTRAL05.match(path):
        return None
    return 'OUTSIDE_OWNER_SCOPE'


def check(base, subdir):
    hold, sub = [], json.loads(inside(subdir, 'submission.json').read_text())
    if not isinstance(sub, dict) or sub.get('schema') != SCHEMA or sub.get('owner') not in OWNERS:
        raise Reject('SCHEMA_OR_OWNER')
    files, tests = sub.get('files'), sub.get('tests')
    if not isinstance(files, dict) or not files or not isinstance(tests, list) or not tests:
        raise Reject('FILES_OR_TESTS_MISSING')
    for key in ('unverified', 'blocking'):
        if not isinstance(sub.get(key), list) or not all(isinstance(x, str) and x.strip() for x in sub[key]):
            raise Reject('FIELD ' + key)
    want, base_id = load_base(base)
    if sub.get('base_manifest_sha256') != base_id:
        raise Reject('WRONG_BASE')
    patch = inside(subdir, safe_rel(sub.get('patch')))
    raw = patch.read_bytes()
    if hashlib.sha256(raw).hexdigest() != sub.get('patch_sha256'):
        raise Reject('PATCH_HASH')
    try:
        touched = patch_paths(raw.decode('utf-8'))
    except UnicodeDecodeError as exc:
        raise Reject('PATCH_NOT_UTF8') from exc
    if set(touched) != set(files):
        raise Reject('DECLARED_FILES_DIFFER %s' % sorted(set(touched) ^ set(files)))
    for path, created in touched.items():
        ent = files[path]
        if not isinstance(ent, dict) or not HEX.match(str(ent.get('new'))) or 'base' not in ent:
            raise Reject('FILE_ENTRY ' + path)
        if ent['base'] != want.get(path) or created != (path not in want):
            raise Reject('FILE_BASE ' + path)
        why = boundary(sub['owner'], path)
        if why:
            hold.append('BOUNDARY %s %s' % (why, path))
    with tempfile.TemporaryDirectory(prefix='limo_intake_') as t:
        root = Path(t)
        for name in want:                                   # 목록에 있는 파일만 임시 폴더에 복사한다(동결본에는 쓰지 않음)
            dst = root / name
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(Path(base) / name, dst)
        # fuzz=0: 주변 줄이 조금이라도 다르면 적용하지 않는다. 다른 판에서 만든 패치가 엉뚱한 곳에 들어가는 것을 막는다.
        r = subprocess.run(['patch', '-p1', '--batch', '--forward', '--fuzz=0', '--no-backup-if-mismatch', '--reject-file=-', '-d', t],
                           input=raw, capture_output=True, timeout=60)
        if r.returncode != 0:
            raise Reject('PATCH_DOES_NOT_APPLY ' + r.stdout.decode(errors='replace')[-160:])
        if b'offset' in r.stdout:
            raise Reject('PATCH_OFFSET ' + r.stdout.decode(errors='replace')[-160:])
        after = {p.relative_to(root).as_posix(): sha(p) for p in root.rglob('*') if p.is_file()}
        expected = dict(want, **{p: files[p]['new'] for p in files})
        diff = sorted(p for p in set(after) | set(expected) if after.get(p) != expected.get(p))
        if diff:
            raise Reject('RESULT_DIFFERS %s' % diff[:5])
        same = [p for p in files if after[p] == want.get(p)]
        if same:
            raise Reject('NO_CHANGE %s' % same)
        kept = [ln.strip() for ln in (root / ADAPTER).read_text().splitlines()]
        if any(not any(ln.endswith(need) for ln in kept) for need in HEARTBEAT_LINES):
            hold.append('PRESERVED_HEARTBEAT_CHECK_CHANGED')
    passed = False
    for n in tests:
        if not isinstance(n, dict) or not n.get('name') or n.get('level') not in LEVELS or n.get('status') not in STATUSES:
            raise Reject('TEST_ENTRY %r' % (n,))
        if n['status'] in ('PASS', 'FAIL') or n.get('log'):
            log = inside(subdir, safe_rel(n.get('log')))
            if log.stat().st_size == 0 or sha(log) != n.get('log_sha256'):
                raise Reject('TEST_LOG ' + str(n['name']))      # 빈 로그를 시험 결과로 세지 않는다
        if n['status'] != 'PASS':
            hold.append('TEST_%s %s' % (n['status'], n['name']))
        elif n['level'] != 'static':
            passed = True
    if not passed:
        hold.append('NO_EXECUTED_TEST_PASS')
    hold += ['BLOCKING ' + b for b in sub['blocking']]
    return {'verdict': 'HOLD' if hold else 'READY_FOR_REVIEW', 'owner': sub['owner'], 'base': base_id, 'patch_sha256': sub['patch_sha256'],
            'files': sorted(files), 'hold': hold, 'unverified': sub['unverified'],
            'levels_passed': sorted({n['level'] for n in tests if n['status'] == 'PASS'}),
            'meaning': 'not a test pass, not an integration approval; tests were not run by this tool'}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--base', required=True); ap.add_argument('--submission', required=True); ap.add_argument('--out')
    a = ap.parse_args(argv)
    try:
        res = check(a.base, a.submission)
    except Reject as exc:
        res = {'verdict': 'REJECTED', 'reason': str(exc)}
    except (OSError, ValueError, KeyError, TypeError, AttributeError, subprocess.SubprocessError) as exc:
        res = {'verdict': 'REJECTED', 'reason': 'INTERNAL %s: %s' % (type(exc).__name__, str(exc)[:160])}   # 검사 중 오류는 통과가 아니다
    text = json.dumps(res, indent=1, ensure_ascii=False)
    if a.out:
        with os.fdopen(os.open(a.out, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w') as f:
            f.write(text)
    print(text)
    return CODES[res['verdict']]


if __name__ == '__main__':
    sys.exit(main())
