"""실제 센서나 기존 프로세스를 사용하지 않는 소유 프로세스 정리 회귀."""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

root = Path(sys.argv[1]).resolve()
out = Path(sys.argv[2]).resolve()
out.mkdir()
guard = subprocess.Popen(['sleep', '120'], start_new_session=True)
results = []
try:
    for mode, sig in [('normal', None), ('error', None), ('sigint', signal.SIGINT), ('sigterm', signal.SIGTERM), ('stubborn', None)]:
        run = out / mode
        run.mkdir()
        proc = subprocess.Popen(['bash', str(root/'cleanup_regression/fixture.sh'), str(root), str(run),
                                 'signal' if sig else mode], start_new_session=True)
        for _ in range(100):
            if (run/'ready').exists() or proc.poll() is not None:
                break
            time.sleep(.05)
        if not (run/'ready').exists():
            raise RuntimeError(f'{mode}: 준비 실패, 종료={proc.poll()}')
        if sig:
            os.kill(proc.pid, sig)
        rc = proc.wait(timeout=15)
        pids = [int(x) for x in (run/'owned_pids').read_text().split()]
        remaining = []
        for pid in pids:
            try:
                os.kill(pid, 0)
                remaining.append(pid)
            except ProcessLookupError:
                pass
        groups = subprocess.check_output(['ps', '-u', str(os.getuid()), '-o', 'pgid=,sid=,stat='], text=True)
        active_groups = [line for line in groups.splitlines() if len(line.split()) >= 3 and int(line.split()[0]) in pids and line.split()[2][0] != 'Z']
        result = {'case': mode, 'exit': rc, 'cleanup_exit': (run/'cleanup_rc').read_text().strip(),
                  'remaining_leaders': remaining, 'guard_alive': guard.poll() is None,
                  'active_groups': active_groups,
                  'cleanup_log': (run/'cleanup.log').read_text()}
        expected = {'normal': 0, 'error': 42, 'sigint': 130, 'sigterm': 143, 'stubborn': 0}[mode]
        expected_cleanup = '1' if mode == 'stubborn' else '0'
        result['pass'] = rc == expected and result['cleanup_exit'] == expected_cleanup and not remaining and not active_groups and result['guard_alive']
        results.append(result)
        if not result['pass']:
            raise AssertionError(result)
    check = subprocess.run(['bash', '-c', 'source "$1"; owned_signal "$2" 0 TERM', '_',
                            str(root/'ab_tools/owned_processes.sh'), str(guard.pid)],
                           capture_output=True, text=True, timeout=5)
    result = {'case': 'pid_identity_mismatch', 'exit': check.returncode,
              'guard_alive': guard.poll() is None, 'stderr': check.stderr,
              'pass': check.returncode != 0 and guard.poll() is None}
    results.append(result)
    if not result['pass']:
        raise AssertionError(result)
finally:
    guard.terminate()
    guard.wait(timeout=5)
    (out/'results.json').write_text(json.dumps(results, ensure_ascii=False, indent=2))
print(json.dumps(results, ensure_ascii=False, indent=2))
