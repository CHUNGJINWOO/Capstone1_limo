#!/usr/bin/env python3
"""s0_up.py 로 만든 run 의 프로세스를 감독→서버 순으로 SIGINT 종료하고, 남으면 SIGKILL. Domain 231 잔류를 확인한다."""
import os, signal, subprocess, sys, time
from pathlib import Path
RUN = Path(sys.argv[1]).resolve()
groups = [l.split() for l in (RUN / 'pgids').read_text().splitlines()]
for name, pg in sorted(groups, key=lambda x: 0 if x[0] == 'supervisor' else 1):
    try:
        os.killpg(int(pg), signal.SIGINT)
    except ProcessLookupError:
        continue
    for _ in range(150):
        time.sleep(0.2)
        try:
            os.killpg(int(pg), 0)
        except ProcessLookupError:
            break


def domain_procs():
    out = subprocess.run(['bash', '-c', 'for p in /proc/[0-9]*; do tr "\\0" "\\n" < $p/environ 2>/dev/null | grep -qx ROS_DOMAIN_ID=231 && echo "${p#/proc/} $(tr "\\0" " " < $p/cmdline | cut -c1-120)"; done'], capture_output=True, text=True).stdout.splitlines()
    return [l for l in out if str(os.getpid()) not in l.split()[:1]]


left = domain_procs()
(RUN / 'down_leftover_after_sigint.txt').write_text('\n'.join(left))
for l in left:
    try:
        os.kill(int(l.split()[0]), signal.SIGKILL)
    except Exception:
        pass
time.sleep(1)
print('leftover after SIGINT:', len(left)); [print('  ', l) for l in left[:20]]
print('remaining now:', len(domain_procs()))
