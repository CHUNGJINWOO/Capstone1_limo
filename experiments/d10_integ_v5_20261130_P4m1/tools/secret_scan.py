"""로그·산출물에 기록된 인증/식별 환경변수를 찾는 읽기 전용 검사기. **값은 어떤 경우에도 출력하지 않는다.**
무엇: 파일마다 (1) 민감한 이름의 환경변수가 값과 함께 기록됐는지, (2) 알려진 비밀 문자열 형식이 있는지를 센다.
출력: 파일 경로·소유자·권한·수정 시각·Git 상태, 변수 이름, 값의 상태(redacted/empty/present), 값의 짧은 해시(같은 값인지 비교용), 길이 구간.
해시는 sha256('scan-v1:'+값) 앞 8자라 값을 복원할 수 없다."""
import collections
import hashlib
import json
import os
import re
import stat
import subprocess
import sys
import time

CREDENTIAL = re.compile(r'(TOKEN|SECRET|PASSWORD|PASSWD|API_KEY|ACCESS_KEY|PRIVATE_KEY|CREDENTIAL|COOKIE)')
IDENT = ('CLAUDE_CODE_USER_EMAIL', 'CLAUDE_CODE_ACCOUNT_UUID', 'CLAUDE_CODE_ORGANIZATION_UUID', 'CLAUDE_CODE_SESSION_ID',
         'CLAUDE_CODE_HOST_SESSION_ID', 'CLAUDE_CODE_MESSAGING_SOCKET', 'BAGGAGE', 'SSH_AUTH_SOCK', 'XAUTHORITY', 'SESSION_MANAGER')
NAME = r'(?:[A-Z][A-Z0-9_]*(?:TOKEN|SECRET|PASSWORD|PASSWD|API_KEY|ACCESS_KEY|PRIVATE_KEY|CREDENTIAL|COOKIE)[A-Z0-9_]*|%s)' % '|'.join(IDENT)
FORMS = [re.compile(r"\('(%s)',\s*'([^']*)'\)" % NAME),            # colcon events.log: OrderedDict 표기
         re.compile(r"^(?:export )?(%s)=([^\n]*)$" % NAME, re.M),    # *.env, 환경 덤프
         re.compile(r'"(%s)"\s*:\s*"((?:[^"\\]|\\.)*)"' % NAME)]     # JSON
RAW = {'anthropic_key_or_oauth': re.compile(r'sk-ant-[A-Za-z0-9_\-]{24,}'),
       'github_token': re.compile(r'\b(?:ghp|gho|ghu|ghs)_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{40,}'),
       'tailscale_key': re.compile(r'tskey-[a-z]+-[A-Za-z0-9]{10,}'),
       'aws_access_key': re.compile(r'\bAKIA[0-9A-Z]{16}\b'),
       'google_oauth': re.compile(r'\bya29\.[A-Za-z0-9_\-]{30,}'),
       'openai_key': re.compile(r'\bsk-(?:proj-)?[A-Za-z0-9]{32,}'),
       'private_key_block': re.compile(r'-----BEGIN (?:RSA |OPENSSH |EC )?PRIVATE KEY-----'),
       'bearer_header': re.compile(r'Authorization["\']?\s*[:=]\s*["\']?Bearer [A-Za-z0-9._\-]{30,}')}
SKIP_EXT = ('.db3', '.mcap', '.bag', '.pgm', '.png', '.jpg', '.mp4', '.mkv', '.tar', '.gz', '.zip', '.so', '.a', '.o', '.pyc', '.pcap',
            '.npz', '.gpg', '.deb', '.whl', '.pt', '.bin', '.stl', '.dae')


def vhash(v):
    return hashlib.sha256(('scan-v1:' + v).encode('utf-8', 'replace')).hexdigest()[:8]


def state(v):
    if v.strip() in ('', "''", '""'):
        return 'empty'
    if 'REDACTED' in v or v.startswith('<'):
        return 'redacted'
    return 'present'


def git_state(path, cache={}):
    d = os.path.dirname(path)
    try:
        top = cache.get(d)
        if top is None:
            r = subprocess.run(['git', '-C', d, 'rev-parse', '--show-toplevel'], capture_output=True, text=True)
            top = cache[d] = r.stdout.strip() if r.returncode == 0 else ''
        if not top:
            return 'outside_git'
        if subprocess.run(['git', '-C', top, 'ls-files', '--error-unmatch', path], capture_output=True).returncode == 0:
            return 'TRACKED'
        if subprocess.run(['git', '-C', top, 'check-ignore', '-q', path]).returncode == 0:
            return 'ignored'
        return 'untracked'
    except OSError:
        return 'unknown'


def main():
    roots = sys.argv[2:]
    out = {'scanned': 0, 'skipped_large': 0, 'files': []}
    for root in roots:
        walker = [(os.path.dirname(root), [], [os.path.basename(root)])] if os.path.isfile(root) else os.walk(root)
        for base, dirs, files in walker:
            dirs[:] = [x for x in dirs if x not in ('.git', 'node_modules', '__pycache__')]
            for f in files:
                p = os.path.join(base, f)
                try:
                    st = os.lstat(p)
                except OSError:
                    continue
                if not stat.S_ISREG(st.st_mode) or f.lower().endswith(SKIP_EXT):
                    continue
                if st.st_size > 60_000_000:
                    out['skipped_large'] += 1
                    continue
                try:
                    raw = open(p, 'rb').read()
                except OSError:
                    continue
                if b'\x00' in raw[:4096]:
                    continue
                out['scanned'] += 1
                if not (re.search(rb'TOKEN|SECRET|PASSWORD|API_KEY|ACCESS_KEY|PRIVATE KEY|CREDENTIAL|COOKIE|CLAUDE_CODE_|BAGGAGE|SSH_AUTH_SOCK|XAUTHORITY|SESSION_MANAGER|sk-|ghp_|gho_|tskey-|AKIA|ya29\.|Bearer ', raw)):
                    continue
                s = raw.decode('utf-8', 'replace')
                found = collections.defaultdict(set)
                for form in FORMS:
                    for m in form.finditer(s):
                        name, value = m.group(1), m.group(2)
                        stt = state(value)
                        found[name].add((stt, vhash(value) if stt == 'present' else '', len(value) // 16 * 16))
                raws = {k: len({vhash(x) for x in rx.findall(s)}) for k, rx in RAW.items() if rx.search(s)}
                present = {n: v for n, v in found.items() if any(x[0] == 'present' for x in v)}
                if present or raws:
                    out['files'].append({'path': p, 'uid': st.st_uid, 'mode': oct(stat.S_IMODE(st.st_mode)),
                                         'mtime': time.strftime('%Y-%m-%d %H:%M', time.localtime(st.st_mtime)), 'git': git_state(p),
                                         'vars': {n: sorted(v) for n, v in present.items()}, 'raw_patterns': raws})
    json.dump(out, open(sys.argv[1], 'w'), indent=1)
    names = collections.Counter(n for r in out['files'] for n in r['vars'])
    raws = collections.Counter(k for r in out['files'] for k in r['raw_patterns'])
    print('scanned', out['scanned'], 'files with hits', len(out['files']), 'skipped_large', out['skipped_large'])
    print('env names with values (file count):', dict(names.most_common()))
    print('raw secret formats (file count):', dict(raws))


if __name__ == '__main__':
    main()
