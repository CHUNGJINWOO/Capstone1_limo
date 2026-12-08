#!/usr/bin/env python3
"""rclpy 3.3.22 결함의 직접 증폭 시험: 'SIGINT 가드 컨디션 해제'와 '지연 신호 스레드의 trigger'가 동기화 없이 겹치는지.

ROS 런타임을 쓴다 → 공용 잠금 아래에서만 실행. DDS 통신·보안·launch는 쓰지 않는다(노드도 만들지 않는다).
방법(증폭): 자식이 실행기 N개를 미리 만든다(각각 SIGINT 가드 컨디션 1개 등록 → 등록 배열 길이 N). 부모가 SIGINT를 촘촘히 계속 보내는
  동안 자식이 실행기를 하나씩 shutdown한다(등록 해제 = 배열 교체 후 이전 배열 즉시 해제, 가드 컨디션 fini).
  - baseline: rclpy 처리기·신호 스레드가 살아 있는 채로 해제한다(A형 main이 인터프리터 종료 때 겪는 상태).
  - fixed   : 해제 전에 rclpy.signals.uninstall_signal_handlers()로 신호 스레드를 합류시킨다(수정 후보의 순서).
  자식의 Python SIGINT 처리기는 아무 일도 안 하는 함수다(KeyboardInterrupt가 시험을 끊지 않게). rclpy의 C 처리기는 그대로 설치된다.
해석: baseline에서 SIGSEGV/SIGABRT가 나고 fixed에서 0이면 '이 경쟁이 실재하고 순서 변경으로 닫힌다'는 근거다.
  **빈도는 증폭된 값이며 실제 시스템의 빈도가 아니다.** 실제 k12a 충돌이 이 경로였다는 증명도 아니다(충돌 주소 대조는 호출자가 journalctl로 한다).
사용: repro_rclpy_gc_race.py --out <새 폴더> [--n 30] [--child baseline|fixed] [--executors 1500] [--gap-us 100]
단위: 간격 [µs], 시간 [s].
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time

CHILD = r'''
import signal, sys, time
signal.signal(signal.SIGINT, lambda *a: None)       # rclpy.init 전에: rclpy C 처리기가 이것을 사슬로 부른다
import rclpy
from rclpy.executors import SingleThreadedExecutor
mode, n = sys.argv[1], int(sys.argv[2])
rclpy.init()
exs = [SingleThreadedExecutor() for _ in range(n)]
print('READY', flush=True)
time.sleep(0.5)                                     # 부모의 신호가 시작돼 컨텍스트가 닫힐 때까지
if mode == 'fixed':
    rclpy.signals.uninstall_signal_handlers()       # 신호 스레드 합류 → 이후 trigger 없음
for e in exs:
    e.shutdown()                                    # 등록 해제 + 가드 컨디션 해제
print('DONE', flush=True)
rclpy.try_shutdown()
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--n', type=int, default=30)
    ap.add_argument('--child', choices=('baseline', 'fixed'), default='baseline')
    ap.add_argument('--executors', type=int, default=1500)
    ap.add_argument('--gap-us', type=float, default=100.0)
    a = ap.parse_args()
    os.makedirs(a.out)
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=os.environ.get('D5_REPRO_DOMAIN', '197'),
               ROS_SECURITY_ENABLE='false', PYTHONUNBUFFERED='1')
    env.pop('ROS_SECURITY_KEYSTORE', None)
    counts = {}
    with open(os.path.join(a.out, 'trials.jsonl'), 'w') as log:
        for i in range(a.n):
            p = subprocess.Popen([sys.executable, '-s', '-B', '-c', CHILD, a.child, str(a.executors)], env=env,
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True)
            line = p.stdout.readline()
            sent = 0
            if b'READY' in line:
                end = time.monotonic() + 30
                while p.poll() is None and time.monotonic() < end:
                    try:
                        os.kill(p.pid, signal.SIGINT)
                        sent += 1
                    except ProcessLookupError:
                        break
                    time.sleep(a.gap_us / 1e6)
                try:
                    rc = p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
                    rc = 'TIMEOUT'
            else:
                p.kill()
                p.wait()
                rc = 'NOT_READY'
            done = b'DONE' in p.stdout.read()
            err = p.stderr.read().decode(errors='replace')[-300:]
            counts[str(rc)] = counts.get(str(rc), 0) + 1
            log.write(json.dumps({'i': i, 'rc': rc, 'pid': p.pid, 'signals_sent': sent, 'reached_done': done, 'stderr_tail': err},
                                 ensure_ascii=False) + '\n')
            log.flush()
    summary = {'child': a.child, 'n': a.n, 'executors': a.executors, 'gap_us': a.gap_us, 'rc_counts': counts,
               'note': '증폭 시험. 빈도는 실제 빈도가 아니다. rc<0 = 신호 사망(-11 SIGSEGV, -6 SIGABRT, -2 SIGINT).'}
    with open(os.path.join(a.out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1, ensure_ascii=False)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main()
