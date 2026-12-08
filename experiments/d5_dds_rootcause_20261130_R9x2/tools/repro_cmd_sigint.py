#!/usr/bin/env python3
"""실제 노드 명령에 종료 신호를 보내 종료 결과를 센다(repro_double_sigint.py의 일반화). ROS 런타임을 쓴다 → 공용 잠금 아래에서만 실행.

모드: single(SIGINT 1회) | double(SIGINT + 지연 뒤 SIGINT) | term(SIGTERM 1회) | int_term(SIGINT + 지연 뒤 SIGTERM) | storm(1 ms 간격 SIGINT, 증폭용)
명령 안의 {dir}은 시도별 새 폴더(<out>/t<번호>)로 바뀐다. 준비 판정은 --ready-s 대기(출력 없는 노드용).
격리: ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID(기본 197), 보안 끔(--secure-env로 넘기지 않는 한). start_new_session으로 띄워 신호는 그 PID에만 간다
  (프로세스 그룹 신호가 아니다 — launch 없이 '두 번째 신호'만 흉내 낸다).
출력: <out>/trials.jsonl (rc, 지연[ms], 첫 신호부터 종료까지[ms], stderr 꼬리), <out>/summary.json, 시도별 stderr 전체 <out>/t<번호>/stderr.txt
사용: repro_cmd_sigint.py --out <새 폴더> --n 50 --mode double --delay-ms 0:400 [--ready-s 4] [--prefix 'gdb …'] -- <명령...>
단위: 지연·시간 [ms], 대기 [s].
"""
import argparse
import json
import os
import random
import signal
import subprocess
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--n', type=int, default=50)
    ap.add_argument('--mode', choices=('single', 'double', 'term', 'int_term', 'storm'), default='double')
    ap.add_argument('--delay-ms', default='0:400')
    ap.add_argument('--ready-s', type=float, default=4.0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--env', action='append', default=[], help='추가 환경변수 K=V')
    ap.add_argument('--sigint-ignored-at-start', action='store_true',
                    help='자식을 SIGINT 무시(SIG_IGN) 상태로 exec한다 — 비대화형 셸의 백그라운드 작업(setsid ros2 launch … &) 아래와 같은 조건. '
                         '이때 Python은 KeyboardInterrupt 처리기를 설치하지 않고 rclpy의 C 처리기만 남는다')
    ap.add_argument('cmd', nargs=argparse.REMAINDER)
    a = ap.parse_args()
    cmd = a.cmd[1:] if a.cmd and a.cmd[0] == '--' else a.cmd
    if not cmd:
        raise SystemExit('명령이 없다')
    os.makedirs(a.out)                                        # 이미 있으면 실패(덮어쓰지 않는다)
    lo, hi = (float(x) for x in a.delay_ms.split(':'))
    rng = random.Random(a.seed)
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=os.environ.get('D5_REPRO_DOMAIN', '197'),
               ROS_SECURITY_ENABLE='false', PYTHONUNBUFFERED='1')
    env.pop('ROS_SECURITY_KEYSTORE', None)
    env.update(dict(item.split('=', 1) for item in a.env))
    counts = {}
    with open(os.path.join(a.out, 'trials.jsonl'), 'w') as log:
        for i in range(a.n):
            d = os.path.join(os.path.abspath(a.out), 't%03d' % i)
            os.makedirs(d)
            err = open(os.path.join(d, 'stderr.txt'), 'wb')
            out = open(os.path.join(d, 'stdout.txt'), 'wb')
            p = subprocess.Popen([c.replace('{dir}', d) for c in cmd], env=env, stdout=out, stderr=err, start_new_session=True,
                                 preexec_fn=(lambda: signal.signal(signal.SIGINT, signal.SIG_IGN)) if a.sigint_ignored_at_start else None)
            time.sleep(a.ready_s)
            delay, t0 = rng.uniform(lo, hi), None
            if p.poll() is not None:
                rc = 'EXITED_BEFORE_SIGNAL:%s' % p.returncode
            else:
                t0 = time.monotonic()
                p.send_signal(signal.SIGTERM if a.mode == 'term' else signal.SIGINT)
                if a.mode in ('double', 'int_term'):
                    time.sleep(delay / 1000.0)
                    if p.poll() is None:
                        p.send_signal(signal.SIGINT if a.mode == 'double' else signal.SIGTERM)
                    else:
                        delay = -delay                        # 음수 = 두 번째 신호를 보내기 전에 이미 끝남
                elif a.mode == 'storm':
                    end = time.monotonic() + 2.0
                    while p.poll() is None and time.monotonic() < end:
                        p.send_signal(signal.SIGINT)
                        time.sleep(0.001)
                try:
                    rc = p.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
                    rc = 'TIMEOUT'
            exit_ms = None if t0 is None else round((time.monotonic() - t0) * 1000, 1)
            err.close()
            out.close()
            tail = open(os.path.join(d, 'stderr.txt'), errors='replace').read()[-500:]
            counts[str(rc)] = counts.get(str(rc), 0) + 1
            log.write(json.dumps({'i': i, 'rc': rc, 'delay_ms': None if a.mode in ('single', 'term', 'storm') else round(delay, 1),
                                  'exit_ms': exit_ms, 'stderr_tail': tail}, ensure_ascii=False) + '\n')
            log.flush()
    summary = {'sigint_ignored_at_start': a.sigint_ignored_at_start, 'mode': a.mode, 'n': a.n, 'delay_ms': a.delay_ms, 'cmd': cmd, 'rc_counts': counts}
    with open(os.path.join(a.out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1, ensure_ascii=False)
    print(json.dumps({k: summary[k] for k in ('mode', 'n', 'rc_counts')}, ensure_ascii=False))


if __name__ == '__main__':
    main()
