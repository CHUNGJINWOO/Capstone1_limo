"""다음 실행 전 확인: 앞 실행의 프로세스·통신 자원·승인/세션 상태가 남지 않았는가.

사용: clean_check.py <run id | -> <실행 폴더 | -> <시작 전 /dev/shm fastrtps 개수>
확인: 그 실행의 D5_RUN 프로세스 0, 시험 프로세스 0, 공용 잠금 보유자 0, 호스트 UDP 7400–7900 0, netns 0, /dev/shm fastrtps 파일 증가 0,
실행이 기록한 임시 폴더(IPC 소켓·시험 키·시계 키)가 모두 없어짐. 승인·세션은 실행마다 새 이름공간·새 저장소에만 있으므로 위 자원이
없어진 것으로 확인한다. 종료값 0 = 깨끗함.
"""
import os
import re
import subprocess
import sys
from pathlib import Path


def main(run_id, run_dir, shm_before):
    problems = []
    mine = ('D5_RUN=%s' % run_id).encode() if run_id != '-' else None
    for pid in os.listdir('/proc'):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            cmd = Path('/proc/%s/cmdline' % pid).read_bytes().replace(b'\0', b' ').decode(errors='replace')
            env = Path('/proc/%s/environ' % pid).read_bytes() if mine else b''
        except OSError:
            continue
        if mine and mine in env.split(b'\0') and 'clean_check' not in cmd:
            problems.append('RUN_PROCESS_ALIVE:%s %s' % (pid, cmd[:80]))
        elif 'shell-snapshots' not in cmd and re.search(r'run_vnet\.sh|clock_ingest_node|central_net\.py|edge_clock_reporter\.py|ros2 launch|goal_gate_node|mock_edge\.py', cmd):
            problems.append('TEST_PROCESS:%s %s' % (pid, cmd[:80]))
    lock = '/tmp/d5-testbench-%d.lock' % os.getuid()
    ino = os.stat(lock).st_ino
    if any((':%d ' % ino) in line for line in open('/proc/locks')):
        problems.append('BENCH_LOCK_HELD')
    udp = subprocess.run(['ss', '-uan'], capture_output=True, text=True).stdout.splitlines()[1:]
    ports = [int(l.split()[3].rsplit(':', 1)[1]) for l in udp if len(l.split()) > 3 and l.split()[3].rsplit(':', 1)[-1].isdigit()]
    if any(7400 <= p <= 7900 for p in ports):
        problems.append('UDP_IN_USE')
    if subprocess.run(['ip', 'netns', 'list'], capture_output=True, text=True).stdout.strip():
        problems.append('NETNS_LEFT')
    shm = sum('fastrtps' in n for n in os.listdir('/dev/shm'))
    if shm > int(shm_before):
        problems.append('SHM_GREW:%d->%s' % (int(shm_before), shm))
    temps = []
    if run_dir != '-':
        try:
            temps = [l.split('\t', 1) for l in (Path(run_dir) / 'tmp_paths.tsv').read_text().splitlines()]
        except OSError:
            problems.append('NO_TEMP_RECORD')
        problems += ['TEMP_LEFT:%s %s' % (k, p) for k, p in temps if os.path.lexists(p)]
    print('CLEAN_CHECK run=%s %s temps=%d shm=%d' % (run_id, 'OK' if not problems else 'FAILED %s' % problems[:8], len(temps), shm))
    return 1 if problems else 0


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:4]))
