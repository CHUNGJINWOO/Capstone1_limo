#!/usr/bin/env python3
"""모든 워크트리에서 '지금 git add 하면 들어갈 수 있는' 파일(추적 + 미추적·미무시)과 staged 파일에 인증 값 기록이 있는지 본다.

읽기 전용. 값은 출력하지 않는다. 판정 규칙은 기존 secret_scan.py 를 그대로 쓴다.
사용: python3 -I -B scan_committable.py <주 저장소> <secret_scan.py 폴더> <결과 json>
"""
import importlib.util
import json
import os
import re
import subprocess
import sys
import time

repo, scan_dir, out = sys.argv[1:4]
spec = importlib.util.spec_from_file_location('secret_scan', os.path.join(scan_dir, 'secret_scan.py'))
base = importlib.util.module_from_spec(spec); spec.loader.exec_module(base)
SESSION = ('CLAUDE_CODE_MESSAGING_TOKEN', 'ANTIGRAVITY_CSRF_TOKEN')


def git(w, *a):
    return subprocess.run(['git', '--no-optional-locks', '-C', w, *a], capture_output=True, check=True).stdout


trees = [l[9:] for l in git(repo, 'worktree', 'list', '--porcelain').decode().splitlines() if l.startswith('worktree ')]
result = {'time': time.strftime('%F %T %z'), 'worktrees': []}
for w in trees:
    entry = {'worktree': w, 'hits': []}
    groups = {'untracked_not_ignored': git(w, 'ls-files', '--others', '--exclude-standard', '-z'),
              'tracked': git(w, 'ls-files', '-z'), 'staged': git(w, 'diff', '--cached', '--name-only', '-z')}
    for kind, raw in groups.items():
        names = [n for n in raw.decode('utf-8', 'replace').split('\0') if n]
        scanned = large = 0
        for n in names:
            p = os.path.join(w, n)
            if not os.path.isfile(p) or os.path.islink(p):
                continue
            if os.path.getsize(p) > 60_000_000:
                large += 1; continue
            data = open(p, 'rb').read()
            if b'\x00' in data[:4096]:
                continue
            scanned += 1
            if not any(s.encode() in data for s in SESSION):
                continue
            text = data.decode('utf-8', 'replace')
            found = {m.group(1): len(m.group(2)) for f in base.FORMS for m in f.finditer(text)
                     if m.group(1) in SESSION and base.state(m.group(2)) == 'present'}
            if found:
                source = n.endswith(('.py', '.sh', '.js'))and not os.path.basename(n).startswith('colcon_command_prefix')
                entry['hits'].append({'kind': kind, 'path': n, 'names': sorted(found), 'looks_like': 'source_code' if source else 'runtime_record'})
        entry[kind] = {'files': len(names), 'text_scanned': scanned, 'skipped_large': large}
    result['worktrees'].append(entry)
    print(os.path.basename(w), {k: entry[k]['text_scanned'] for k in groups}, 'hits',
          [(h['kind'], h['looks_like'], h['path']) for h in entry['hits']], flush=True)
json.dump(result, open(out, 'w'), indent=1, ensure_ascii=False)
