"""[시험 도구] 4C 내부 통로의 보유자·상속·접근 확인(S1·S2). 읽기 전용(프로세스에 신호를 보내지 않는다).

사용: clock_fd_audit.py <실행 폴더>   — net.pid·ingest.pid를 읽어 $실행폴더/fd_audit.json에 결과를 쓴다. 통과하면 종료 0, 아니면 1.
확인: (1) 각 끝의 보유자가 정확히 하나(수신부 끝 = 수신부, Central 끝 = central_net) — 이름공간의 모든 프로세스 기술자를 조사
      (2) 통로에 파일 경로·추상 이름이 없음 (3) 두 기술자에 close-on-exec (4) 같은 사용자의 다른 프로세스가 /proc 경로로 열 수 없음
한계: 보이는 PID 이름공간 안의 프로세스만 본다. 읽을 수 없는 프로세스는 수를 남기고 **통과로 보지 않는다**. ptrace·pidfd_getfd 권한을
      가진 같은 사용자의 접근은 이 확인이 막거나 부정하지 못한다(설정값만 기록).
"""
import json
import os
import re
import sys
from pathlib import Path

CLOEXEC = 0o2000000


def arguments(proc, pid):
    return (Path(proc) / str(pid) / 'cmdline').read_bytes().split(b'\0')


def channel_fd(argv, role):
    """명령줄에서 통로 기술자 번호. 수신부: --fd=N, central_net: --clock-frame-fd N."""
    if role == 'ingest':
        for a in argv:
            m = re.fullmatch(rb'--fd=(\d+)', a)
            if m:
                return int(m.group(1))
    elif b'--clock-frame-fd' in argv:
        return int(argv[argv.index(b'--clock-frame-fd') + 1])
    raise ValueError('NO_CHANNEL_ARGUMENT:' + role)


def audit(net_pid, ingest_pid, proc='/proc', self_pid=None):
    self_pid = os.getpid() if self_pid is None else self_pid
    pids = {'net': net_pid, 'ingest': ingest_pid}
    fds = {role: channel_fd(arguments(proc, pid), role) for role, pid in pids.items()}
    inode = {role: os.readlink('%s/%d/fd/%d' % (proc, pids[role], fds[role])) for role in pids}
    holders, unreadable = {inode['net']: [], inode['ingest']: []}, []
    for entry in os.listdir(proc):
        if not entry.isdigit() or int(entry) == self_pid:
            continue
        try:
            names = os.listdir('%s/%s/fd' % (proc, entry))
        except FileNotFoundError:
            continue
        except OSError:
            unreadable.append(int(entry))
            continue
        for name in names:
            try:
                target = os.readlink('%s/%s/fd/%s' % (proc, entry, name))
            except OSError:
                continue
            if target in holders:
                holders[target].append(int(entry))
    numbers = {role: v[len('socket:['):-1] for role, v in inode.items()}
    with open('%s/%d/net/unix' % (proc, net_pid)) as f:
        rows = {r[6]: r[7:] for r in (line.split() for line in f.read().splitlines()[1:]) if len(r) >= 7}
    cloexec, opened = {}, {}
    for role, pid in pids.items():
        info = Path('%s/%d/fdinfo/%d' % (proc, pid, fds[role])).read_text()
        cloexec[role] = bool(int(re.search(r'^flags:\s*(\d+)', info, re.M).group(1), 8) & CLOEXEC)
        try:
            os.close(os.open('%s/%d/fd/%d' % (proc, pid, fds[role]), os.O_RDWR))
            opened[role] = True
        except OSError:
            opened[role] = False
    try:
        ptrace = Path('%s/sys/kernel/yama/ptrace_scope' % proc).read_text().strip()
    except OSError:
        ptrace = 'unreadable'
    result = {'pids': pids, 'inode': inode, 'holders': {role: sorted(holders[inode[role]]) for role in pids},
              'nameless': {role: rows.get(numbers[role]) == [] for role in pids}, 'cloexec': cloexec, 'opened_via_proc': opened,
              'unreadable_pids': sorted(unreadable), 'ptrace_scope': ptrace}
    result['pass'] = (inode['net'] != inode['ingest'] and all(result['holders'][r] == [pids[r]] for r in pids)
                      and all(result['nameless'].values()) and all(cloexec.values()) and not any(opened.values())
                      and not unreadable)
    return result


def main(out):
    try:
        result = audit(*(int(Path(out, n).read_text()) for n in ('net.pid', 'ingest.pid')))
    except (OSError, ValueError) as exc:
        result = {'pass': False, 'error': '%s: %s' % (type(exc).__name__, str(exc)[:120])}
    tmp = os.path.join(out, 'fd_audit.tmp')
    with open(tmp, 'w') as f:
        json.dump(result, f)
    os.replace(tmp, os.path.join(out, 'fd_audit.json'))
    print(json.dumps(result))
    return 0 if result['pass'] else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
