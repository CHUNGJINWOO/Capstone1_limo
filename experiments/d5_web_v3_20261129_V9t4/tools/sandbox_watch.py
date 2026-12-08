#!/usr/bin/env python3
"""시험 프로세스 아래의 Chrome이 sandbox를 켠 상태인지 host 쪽 /proc에서 기록한다(읽기만).

사용: sandbox_watch.py <뿌리 pid> <결과 tsv> <요약 json>. 뿌리 pid의 자손만 본다(사용자의 개인 Chrome은 보지 않는다).
뿌리가 끝나면 요약을 쓰고 끝난다. 명령줄 전체는 남기지 않고 sandbox 관련 항목만 남긴다.
"""
import json
import os
import sys
import time

root, out, summary = int(sys.argv[1]), sys.argv[2], sys.argv[3]
FLAGS = ('--no-sandbox', '--disable-setuid-sandbox', '--disable-seccomp-filter-sandbox', '--disable-namespace-sandbox', '--no-zygote')


def read(path):
    try:
        with open(path, 'rb') as f:
            return f.read()
    except OSError:
        return b''


def descendants():
    children = {}
    for name in os.listdir('/proc'):
        if name.isdigit():
            stat = read(f'/proc/{name}/stat')
            if stat:
                children.setdefault(int(stat.rsplit(b')', 1)[1].split()[1]), []).append(int(name))
    todo, seen = [root], []
    while todo:
        for child in children.get(todo.pop(), []):
            seen.append(child); todo.append(child)
    return seen


def ns(pid, kind):
    try:
        return os.readlink(f'/proc/{pid}/ns/{kind}')
    except OSError:
        return 'unreadable'


rows = {}
my_user_ns = ns(os.getpid(), 'user')
while os.path.exists(f'/proc/{root}'):
    for pid in descendants():
        args = read(f'/proc/{pid}/cmdline').split(b'\0')
        if not args or b'chrome' not in os.path.basename(args[0].split(b' ')[0]):
            continue
        text = b' '.join(args).decode('utf-8', 'replace')
        words = text.split()
        kind = next((w[7:] for w in words if w.startswith('--type=')), 'browser')
        status = dict(line.split(':', 1) for line in read(f'/proc/{pid}/status').decode('utf-8', 'replace').splitlines() if ':' in line)
        profile = next((w.split('=', 1)[1] for w in words if w.startswith('--user-data-dir=')), '')
        row = {'pid': pid, 'type': kind, 'flags': ','.join(f for f in FLAGS if f in words) or '-',
               'seccomp': status.get('Seccomp', '?').strip(), 'nonewprivs': status.get('NoNewPrivs', '?').strip(),
               'nspid_depth': len(status.get('NSpid', '').split()), 'user_ns': ns(pid, 'user'), 'net_ns': ns(pid, 'net'), 'profile': profile}
        old = rows.get((pid, kind))
        if old is None or row['seccomp'] > old['seccomp'] or old['profile'] == '':      # 가장 강한(나중) 상태를 남긴다
            rows[(pid, kind)] = row
    time.sleep(0.2)
keys = ('pid', 'type', 'flags', 'seccomp', 'nonewprivs', 'nspid_depth', 'user_ns', 'net_ns', 'profile')
with open(out, 'x') as f:
    f.write('\t'.join(keys) + '\n')
    for row in rows.values():
        f.write('\t'.join(str(row[k]) for k in keys) + '\n')
renderers = [r for r in rows.values() if r['type'] == 'renderer']
json.dump({'chrome_processes': len(rows), 'renderers': len(renderers),
           'processes_with_sandbox_disable_flag': sum(r['flags'] != '-' for r in rows.values()),
           'renderers_seccomp_filter': sum(r['seccomp'] == '2' for r in renderers),
           'renderers_in_nested_pid_ns': sum(r['nspid_depth'] > 1 for r in renderers),
           'host_net_ns': ns(os.getpid(), 'net'), 'processes_in_host_net_ns': sum(r['net_ns'] == ns(os.getpid(), 'net') for r in rows.values()),
           'profiles': sorted({r['profile'] for r in rows.values() if r['profile']}), 'watcher_user_ns': my_user_ns},
          open(summary, 'x'), indent=1)
