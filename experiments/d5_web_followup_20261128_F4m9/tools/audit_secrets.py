#!/usr/bin/env python3
"""인증 정보 노출 읽기 전용 감사. **값은 메모리에만 두고 어떤 출력에도 쓰지 않는다**(표지 C1, A1 … 로만 부른다).

기존 d5_stabilize_20261128_R2k7/tools/secret_scan.py 의 이름·형식 정의를 그대로 가져와 다음을 더한다.
  1) 값별 중복 기록과 실제 값/시험 문자열 구분
  2) Git 객체 전수(도달 불가 객체 포함)·색인·원격 추적 참조에서 같은 값 검색
  3) 평문 압축본 내부 검색
  4) 지금 살아 있는 프로세스·소켓과의 대조(해시 비교만, 연결하지 않는다)
파일을 고치거나 지우지 않고, 네트워크를 쓰지 않으며, 프로세스에 신호를 보내지 않는다.
사용: nice -n 19 ionice -c3 python3 -I -B audit_secrets.py <검사 뿌리> <secret_scan.py 폴더> <결과.json>
"""
import collections
import importlib.util
import json
import os
import re
import stat
import subprocess
import sys
import tarfile
import time
import zipfile

root, scan_dir, out_path = sys.argv[1:4]
spec = importlib.util.spec_from_file_location('secret_scan', os.path.join(scan_dir, 'secret_scan.py'))
base = importlib.util.module_from_spec(spec); spec.loader.exec_module(base)

SECRET_NAME = re.compile(r'(TOKEN|SECRET|PASSWORD|PASSWD|API_KEY|ACCESS_KEY|PRIVATE_KEY|CREDENTIAL|COOKIE)')
SKIP_BULK = ('.db3', '.mcap', '.bag', '.pgm', '.png', '.jpg', '.jpeg', '.mp4', '.mkv', '.gpg', '.stl', '.dae', '.pt')
ARCHIVE = ('.tar', '.tar.gz', '.tgz', '.tar.zst', '.zip')
LIMIT = 60_000_000
KEYWORD = re.compile(rb'TOKEN|SECRET|PASSWORD|API_KEY|ACCESS_KEY|PRIVATE KEY|CREDENTIAL|COOKIE')
result = {'started': time.strftime('%F %T %z'), 'root': root, 'limits': {'max_file_bytes': LIMIT, 'skipped_ext': SKIP_BULK}}
t0 = time.monotonic()


def say(*a):
    print(f'[{time.monotonic() - t0:6.1f}s]', *a, flush=True)


def files():
    for d, dirs, names in os.walk(root):
        dirs[:] = [x for x in dirs if x not in ('.git', '__pycache__')]
        for n in names:
            p = os.path.join(d, n)
            try:
                st = os.lstat(p)
            except OSError:
                continue
            if stat.S_ISREG(st.st_mode):
                yield p, n.lower(), st


def kind(path):
    n = os.path.basename(path)
    if n == 'events.log':
        return 'colcon_events_log'
    if n.endswith('.env'):
        return 'colcon_or_env_dump'
    if n.endswith(('.py', '.sh', '.js', '.cjs', '.mjs', '.cpp', '.hpp')) and not n.startswith('colcon_command_prefix'):
        return 'source_code'
    if n.endswith(('.md', '.txt', '.json', '.jsonl', '.yaml', '.log')):
        return 'log_or_document'
    return 'other'


def shape(v):
    if re.fullmatch(r'[0-9a-f]+', v):
        return 'hex'
    if re.fullmatch(r'[0-9a-f]{8}(-[0-9a-f]{4}){3}-[0-9a-f]{12}', v):
        return 'uuid'
    if re.fullmatch(r'[A-Za-z0-9_\-+/=]+', v):
        classes = sum(bool(re.search(c, v)) for c in ('[a-z]', '[A-Z]', '[0-9]'))
        return f'base64like_{classes}classes'
    return 'text_with_symbols'


# ---------------- 1단계: 이름과 함께 기록된 값
hits = collections.defaultdict(lambda: collections.defaultdict(set))      # 값 → 이름 → 파일
pairs = collections.defaultdict(set)                                       # 값 → 같은 파일에 기록된 메시지 소켓 경로
counts = collections.Counter()
for p, low, st in files():
    if st.st_size > LIMIT:
        counts['skipped_large'] += 1; continue
    if low.endswith(base.SKIP_EXT):
        counts['skipped_ext_pass1'] += 1; continue
    try:
        raw = open(p, 'rb').read()
    except OSError:
        counts['unreadable'] += 1; continue
    if b'\x00' in raw[:4096]:
        counts['binary_pass1'] += 1; continue
    counts['text_scanned'] += 1
    if not KEYWORD.search(raw):
        continue
    text = raw.decode('utf-8', 'replace')
    sockets, found = set(), []
    for form in base.FORMS:
        for m in form.finditer(text):
            name, value = m.group(1), m.group(2)
            if base.state(value) != 'present':
                continue
            if name == 'CLAUDE_CODE_MESSAGING_SOCKET':
                sockets.add(value.strip('\'" '))
            elif SECRET_NAME.search(name):
                found.append((name, value.strip('\'" ;,')))
    for name, value in found:
        if len(value) >= 6:
            hits[value][name].add(p)
            if name == 'CLAUDE_CODE_MESSAGING_TOKEN':
                pairs[value] |= sockets
say('pass1', dict(counts), 'distinct values', len(hits))

# ---------------- 값 분류와 표지
PREFIX = {'CLAUDE_CODE_MESSAGING_TOKEN': 'C', 'ANTIGRAVITY_CSRF_TOKEN': 'A'}
labels, values = {}, {}
seq = collections.Counter()
for v, names in sorted(hits.items(), key=lambda kv: min(os.path.getmtime(p) for ps in kv[1].values() for p in ps)):
    paths = sorted({p for ps in names.values() for p in ps})
    kinds = collections.Counter(kind(p) for p in paths)
    runtime = bool(kinds['colcon_events_log'] or kinds['colcon_or_env_dump'])
    random_like = len(v) >= 24 and shape(v) in ('hex', 'uuid', 'base64like_2classes', 'base64like_3classes')
    verdict = 'REAL_RUNTIME_RECORD' if runtime and random_like else ('LIKELY_TEST_OR_PLACEHOLDER' if not runtime and not random_like else 'NEEDS_REVIEW')
    main = sorted(names)[0] if len(names) == 1 else next((n for n in PREFIX if n in names), sorted(names)[0])
    prefix = PREFIX.get(main, 'X'); seq[prefix] += 1
    label = f'{prefix}{seq[prefix]}'
    labels[v] = label
    contexts = []
    if verdict != 'REAL_RUNTIME_RECORD':
        for p in paths[:6]:
            for line in open(p, encoding='utf-8', errors='replace'):
                if v in line:
                    masked = re.sub(r'[A-Za-z0-9+/=]{20,}', '<긴문자열>', line.replace(v, '<값>')).strip()
                    contexts.append({'file': p, 'line': masked[:200]}); break
    mt = [os.path.getmtime(p) for p in paths]
    values[label] = {'names': sorted(names), 'length': len(v), 'shape': shape(v), 'verdict': verdict, 'file_count': len(paths),
                     'kinds': dict(kinds), 'first_record': time.strftime('%F %T', time.localtime(min(mt))),
                     'last_record': time.strftime('%F %T', time.localtime(max(mt))), 'files': paths, 'masked_context': contexts}
secrets = {v: l for v, l in labels.items() if values[l]['verdict'] != 'LIKELY_TEST_OR_PLACEHOLDER'}
result['values'] = values
result['pass1_counts'] = dict(counts)
say('values', dict(collections.Counter(x['verdict'] for x in values.values())))
needle = re.compile(b'|'.join(re.escape(v.encode()) for v in sorted(secrets, key=len, reverse=True))) if secrets else None
earliest = min((os.path.getmtime(p) for v in secrets for ps in hits[v].values() for p in ps), default=time.time())


def find_labels(data):
    return {secrets[m.group(0).decode()] for m in needle.finditer(data)} if needle else set()


# ---------------- 2단계: 같은 값의 다른 기록(이름 없이 기록된 경우 포함, 이진 파일 포함)
extra, counts2 = collections.defaultdict(list), collections.Counter()
for p, low, st in files():
    if st.st_size > LIMIT or low.endswith(SKIP_BULK) or low.endswith(ARCHIVE):
        counts2['skipped'] += 1; continue
    try:
        data = open(p, 'rb').read()
    except OSError:
        counts2['unreadable'] += 1; continue
    counts2['searched'] += 1
    for label in find_labels(data):
        if p not in values[label]['files']:
            extra[label].append(p)
result['extra_copies'] = dict(extra)
result['pass2_counts'] = dict(counts2)
say('pass2', dict(counts2), 'values with extra copies', len(extra))

# ---------------- 3단계: 평문 압축본
arch = []


def scan_stream(read):
    found, tail = set(), b''
    while True:
        chunk = read(1 << 22)
        if not chunk:
            return found
        found |= find_labels(tail + chunk)
        tail = chunk[-256:]


for p, low, st in files():
    if not low.endswith(ARCHIVE):
        continue
    entry = {'path': p, 'bytes': st.st_size, 'mtime': time.strftime('%F %T', time.localtime(st.st_mtime))}
    if st.st_mtime < earliest:
        entry['status'] = 'older_than_first_record'      # 값이 처음 기록되기 전에 만들어진 파일
    else:
        try:
            found = set()
            if low.endswith('.zip'):
                with zipfile.ZipFile(p) as z:
                    for m in z.infolist():
                        with z.open(m) as f:
                            found |= scan_stream(f.read)
            elif low.endswith('.tar.zst'):
                proc = subprocess.Popen(['zstd', '-dcq', p], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
                found = scan_stream(proc.stdout.read)
                if proc.wait() != 0:
                    raise RuntimeError('zstd failed')
            else:
                with tarfile.open(p, 'r|*') as t:
                    for m in t:
                        if m.isfile():
                            found |= scan_stream(t.extractfile(m).read)
            entry.update(status='searched', labels=sorted(found))
        except Exception as e:
            entry['status'] = 'error:' + type(e).__name__
    arch.append(entry)
result['archives'] = arch
result['archive_cutoff'] = time.strftime('%F %T', time.localtime(earliest))
say('archives', dict(collections.Counter(a['status'] for a in arch)), 'with values', sum(bool(a.get('labels')) for a in arch))

# ---------------- 4단계: Git
repos = []
for d, dirs, names in os.walk(root):
    if '.git' in dirs or '.git' in names:
        repos.append(d)
    dirs[:] = [x for x in dirs if x not in ('.git', '__pycache__', 'node_modules')]
git_out, seen_common = [], {}


def git(repo, *args):
    return subprocess.run(['git', '--no-optional-locks', '-C', repo, *args], capture_output=True, text=True, errors='replace').stdout


for repo in sorted(repos):
    common = git(repo, 'rev-parse', '--path-format=absolute', '--git-common-dir').strip()
    if not common:
        git_out.append({'repo': repo, 'status': 'not_a_repository'}); continue
    staged = [x for x in git(repo, 'diff', '--cached', '--name-only', '-z').split('\0') if x]
    flagged = {p for l in values if values[l]['verdict'] != 'LIKELY_TEST_OR_PLACEHOLDER' for p in values[l]['files'] + extra.get(l, [])}
    entry = {'repo': repo, 'common_dir': common, 'staged_files': len(staged),
             'staged_flagged': [s for s in staged if os.path.join(repo, s) in flagged]}
    if common in seen_common:
        entry['objects'] = 'shared_with ' + seen_common[common]; git_out.append(entry); continue
    seen_common[common] = repo
    remotes = [re.sub(r'//[^/@]*@', '//<자격 생략>@', line) for line in git(repo, 'remote', '-v').splitlines() if line.endswith('(fetch)')]
    entry['remotes'] = remotes
    entry['remote_url_embeds_credential'] = any('<자격 생략>' in r for r in remotes)
    proc = subprocess.Popen(['git', '--no-optional-locks', '-C', repo, 'cat-file', '--batch-all-objects', '--batch'], stdout=subprocess.PIPE)
    n, matched = 0, []
    while True:
        head = proc.stdout.readline()
        if not head:
            break
        oid, otype, size = head.split()
        body = proc.stdout.read(int(size)); proc.stdout.read(1)
        n += 1
        found = find_labels(body)
        if found:
            oid = oid.decode()
            reach = git(repo, 'log', '--all', '--format=%H', '--find-object=' + oid).split() if otype == b'blob' else [oid]
            remote_hit = [c for c in reach if git(repo, 'branch', '-r', '--contains', c).strip()]
            index = oid in git(repo, 'ls-files', '-s')
            matched.append({'oid': oid, 'type': otype.decode(), 'labels': sorted(found), 'commits': reach[:5], 'in_remote_tracking': bool(remote_hit), 'in_index': index})
    proc.wait()
    entry.update(objects=n, matched_objects=matched)
    git_out.append(entry)
    say('git', repo.replace(root, ''), 'objects', n, 'matched', len(matched))
result['git'] = git_out

# ---------------- 5단계: 지금 유효해 보이는가(대조만 한다. 소켓에 연결하거나 값을 사용하지 않는다)
live = collections.defaultdict(list)
mine = os.getuid()
for pid in filter(str.isdigit, os.listdir('/proc')):
    try:
        if os.stat('/proc/' + pid).st_uid != mine:
            continue
        env = open(f'/proc/{pid}/environ', 'rb').read()
        cmd = open(f'/proc/{pid}/cmdline', 'rb').read()
        comm = open(f'/proc/{pid}/comm').read().strip()
    except OSError:
        continue
    where = collections.defaultdict(set)
    for l in find_labels(env):
        where[l].add('environ')
    for l in find_labels(cmd):
        where[l].add('cmdline')
    for l, w in where.items():
        live[l].append({'pid': int(pid), 'comm': comm, 'where': sorted(w), 'self_tree': int(pid) in (os.getpid(), os.getppid())})
unix = open('/proc/net/unix', errors='replace').read()
validity = {}
for v, label in secrets.items():
    socks = sorted(pairs.get(v, ()))
    validity[label] = {'live_processes': live.get(label, []), 'recorded_sockets': len(socks),
                       'sockets_existing': sum(os.path.exists(s) for s in socks), 'sockets_listed_in_proc': sum(s in unix for s in socks)}
result['validity'] = validity
result['finished'] = time.strftime('%F %T %z')
# 마지막 확인: 결과 문서에 어떤 값도 들어가지 않았는지 검사한 뒤에만 쓴다.
dump = json.dumps(result, ensure_ascii=False, indent=1)
if any(v in dump for v in secrets):
    sys.exit('refused: a secret value would have been written')
open(out_path, 'w').write(dump)
say('done', 'values', len(values), 'written', os.path.basename(out_path))
