#!/usr/bin/env python3
"""D1 최소 재현기: rclpy 노드에 SIGINT를 두 번 보낸다(프로세스 그룹 신호 + launch의 개별 신호를 흉내 낸다).

**ROS 런타임을 쓴다 → 공용 잠금(/tmp/d5-testbench-<uid>.lock)과 시험 슬롯을 확보한 뒤에만 실행한다.** 2026-11-30 작성 시점에는 실행하지 않았다.
무엇을 가르나: 가설 "두 번째 SIGINT가 정리 단계에 도착하면 rclpy 지연 신호 스레드가 해제 중인 가드 컨디션을 trigger해 죽는다"가 맞으면
  - mode=double 에서만 rc −11(또는 −6)이 나오고 mode=single 에서는 0건이어야 한다.
  - 보안(SROS2)·상대 참가자·launch 없이도 나와야 한다(DDS와 무관한 rclpy 내부 경쟁이므로).
  - child=fixed(수정 후보의 종료 순서)에서는 double에서도 0건이어야 한다.
  어느 하나라도 어긋나면 가설을 버리거나 고친다.
격리: ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID(기본 197 — WORKTREES.md 할당표에 없는 값), 보안 끔, 발행·구독 없음(타이머만).
사용: repro_double_sigint.py --out <새 폴더> [--n 200] [--mode double|single|storm] [--child baseline|fixed] [--delay-ms 0:250]
  storm: 첫 신호 뒤 1 ms 간격으로 SIGINT를 계속 보낸다(경쟁 창을 넓히는 진단용 증폭 — 빈도 수치는 실제 빈도가 아니다).
출력: <out>/trials.jsonl(시도마다 rc·지연·stderr 꼬리), <out>/summary.json. 기존 폴더는 덮어쓰지 않는다.
단위: 지연 [ms], 시간 [s].
"""
import argparse
import json
import os
import random
import signal
import subprocess
import sys
import time

CHILD = r'''
import signal, sys
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

FIXED = sys.argv[1] == 'fixed'

class N(Node):
    def __init__(self):
        super().__init__('d5_sigint_probe', enable_rosout=False, start_parameter_services=False)
        self.create_timer(0.05, lambda: None)
        self.create_timer(0.2, lambda: None)

def main():
    rclpy.init()
    node = N()
    print('READY', flush=True)
    try:
        rclpy.spin(node)                      # V3e 게이트 main과 같은 구조
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if FIXED:                             # 수정 후보: candidate/gate_shutdown_order.diff 와 같은 순서
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            rclpy.signals.uninstall_signal_handlers()
        node.destroy_node()
        rclpy.try_shutdown()

main()
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--n', type=int, default=200)
    ap.add_argument('--mode', choices=('double', 'single', 'storm'), default='double')
    ap.add_argument('--child', choices=('baseline', 'fixed'), default='baseline')
    ap.add_argument('--delay-ms', default='0:250', help='두 번째 신호 지연 범위 lo:hi (double)')
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    os.makedirs(a.out)                                        # 이미 있으면 실패(덮어쓰지 않는다)
    lo, hi = (float(x) for x in a.delay_ms.split(':'))
    rng = random.Random(a.seed)
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=os.environ.get('D5_REPRO_DOMAIN', '197'),
               ROS_SECURITY_ENABLE='false', PYTHONUNBUFFERED='1')
    env.pop('ROS_SECURITY_KEYSTORE', None)
    counts = {}
    with open(os.path.join(a.out, 'trials.jsonl'), 'w') as log:
        for i in range(a.n):
            p = subprocess.Popen([sys.executable, '-s', '-B', '-c', CHILD, a.child], env=env, stdout=subprocess.PIPE,
                                 stderr=subprocess.PIPE, start_new_session=True)
            line = p.stdout.readline()
            if b'READY' not in line:
                p.kill()
                rc, delay = 'NOT_READY', None
            else:
                time.sleep(0.3)                               # spin이 rcl_wait에 들어가도록
                delay = rng.uniform(lo, hi)
                p.send_signal(signal.SIGINT)
                if a.mode == 'double':
                    time.sleep(delay / 1000.0)
                    if p.poll() is None:
                        p.send_signal(signal.SIGINT)
                elif a.mode == 'storm':
                    end = time.monotonic() + 1.0
                    while p.poll() is None and time.monotonic() < end:
                        p.send_signal(signal.SIGINT)
                        time.sleep(0.001)
                try:
                    rc = p.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    p.kill()
                    rc = 'TIMEOUT'
            err = p.stderr.read().decode(errors='replace')[-400:]
            counts[str(rc)] = counts.get(str(rc), 0) + 1
            log.write(json.dumps({'i': i, 'rc': rc, 'delay_ms': delay, 'stderr_tail': err}) + '\n')
            log.flush()
    summary = {'mode': a.mode, 'child': a.child, 'n': a.n, 'delay_ms': a.delay_ms, 'rc_counts': counts,
               'note': 'rc<0 은 신호로 죽음(-11 SIGSEGV, -6 SIGABRT, -2 SIGINT). storm의 빈도는 증폭된 값이다.'}
    with open(os.path.join(a.out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1, ensure_ascii=False)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main()
