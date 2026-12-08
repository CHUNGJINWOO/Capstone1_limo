#!/usr/bin/env python3
"""F1·D2 최소 재현기: 서로 발견된 rclpy 프로세스 K개를 **동시에** 한 번씩 SIGINT로 내린다(상대 writer가 사라지는 중에 자기 reader를 지우는 조건).

ROS 런타임을 쓴다 → 공용 잠금 아래에서만 실행. 각 프로세스는 주제 M개에 발행·구독을 하나씩 만든다. 신호는 프로세스마다 정확히 한 번(이중 SIGINT 영향 배제).
A/B: --overlay <prefix>를 주면 그 prefix의 lib를 LD_LIBRARY_PATH·AMENT_PREFIX_PATH 앞에 둔다(시스템 설치는 건드리지 않는다).
  자식은 준비되면 실제로 매핑된 libfastrtps·librmw_fastrtps_cpp 경로를 READY 줄에 찍는다(양성 대조). 기대와 다르면 그 시도는 INVALID.
격리: ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID(기본 197), 보안은 --secure-env K=V 들로만 켠다(기본 끔).
출력: <out>/trials.jsonl (시도별 각 프로세스 rc·stderr 꼬리·적재 라이브러리), <out>/summary.json. 커널 trap은 호출자가 journalctl로 따로 대조한다.
사용: repro_teardown_group.py --out <새 폴더> [--n 40] [--procs 6] [--topics 20] [--overlay P] [--expect-lib 부분문자열] [--preload so]
단위: 시간 [s].
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time

CHILD = r'''
import sys
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

idx, topics = int(sys.argv[1]), int(sys.argv[2])

class N(Node):
    def __init__(self):
        super().__init__('d5_td_%d' % idx, enable_rosout=False, start_parameter_services=False)
        self.pubs = [self.create_publisher(String, '/d5_td/t%d' % i, 10) for i in range(topics)]
        self.subs = [self.create_subscription(String, '/d5_td/t%d' % i, lambda m: None, 10) for i in range(topics)]
        self.k = 0
        self.create_timer(0.02, self.tick)

    def tick(self):
        self.k += 1
        m = String(data='x' * 64)
        self.pubs[self.k % len(self.pubs)].publish(m)

rclpy.init()
node = N()
libs = sorted({l.split()[-1] for l in open('/proc/self/maps') if 'libfastrtps' in l or 'librmw_fastrtps_cpp' in l or 'libfastcdr' in l or 'uafwatch' in l})
print('READY ' + ' '.join(libs), flush=True)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
finally:
    node.destroy_node()
    rclpy.try_shutdown()
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--n', type=int, default=40)
    ap.add_argument('--procs', type=int, default=6)
    ap.add_argument('--topics', type=int, default=20)
    ap.add_argument('--settle-s', type=float, default=2.5, help='발견·매칭 대기')
    ap.add_argument('--overlay', default='')
    ap.add_argument('--expect-lib', default='', help='READY 줄에 있어야 하는 문자열(예: libfastrtps.so.2.14)')
    ap.add_argument('--preload', default='')
    ap.add_argument('--secure-env', action='append', default=[])
    a = ap.parse_args()
    os.makedirs(a.out)
    env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=os.environ.get('D5_REPRO_DOMAIN', '197'), PYTHONUNBUFFERED='1')
    if not a.secure_env:
        env['ROS_SECURITY_ENABLE'] = 'false'
        env.pop('ROS_SECURITY_KEYSTORE', None)
    env.update(dict(x.split('=', 1) for x in a.secure_env))
    if a.overlay:
        ov = os.path.abspath(a.overlay)
        env['LD_LIBRARY_PATH'] = ov + '/lib:' + env.get('LD_LIBRARY_PATH', '')
        env['AMENT_PREFIX_PATH'] = ov + ':' + env.get('AMENT_PREFIX_PATH', '')
    if a.preload:
        env['LD_PRELOAD'] = os.path.abspath(a.preload)
    counts, invalid = {}, 0
    with open(os.path.join(a.out, 'trials.jsonl'), 'w') as log:
        for i in range(a.n):
            penv = dict(env)
            if a.preload:
                os.makedirs(os.path.join(a.out, 'uaf'), exist_ok=True)
                penv['UAFWATCH_LOG'] = os.path.join(os.path.abspath(a.out), 'uaf', 't%03d' % i)
            ps = [subprocess.Popen([sys.executable, '-s', '-B', '-c', CHILD, str(k), str(a.topics)], env=penv,
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE, start_new_session=True) for k in range(a.procs)]
            ready = [p.stdout.readline().decode(errors='replace').strip() for p in ps]
            ok = all(r.startswith('READY') and (a.expect_lib in r) for r in ready)
            time.sleep(a.settle_s)
            for p in ps:                                      # 거의 동시에, 프로세스마다 한 번
                if p.poll() is None:
                    p.send_signal(signal.SIGINT)
            rcs, tails = [], []
            for p in ps:
                try:
                    rc = p.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    p.kill()
                    p.wait()
                    rc = 'TIMEOUT'
                rcs.append(rc)
                tails.append(p.stderr.read().decode(errors='replace')[-300:])
            if not ok:
                invalid += 1
            for rc in rcs:
                key = str(rc) if ok else 'INVALID'
                counts[key] = counts.get(key, 0) + 1
            log.write(json.dumps({'i': i, 'valid': ok, 'rcs': rcs, 'ready': ready[0], 'stderr_tails': [t for t in tails if t.strip()]},
                                 ensure_ascii=False) + '\n')
            log.flush()
    summary = {'n_trials': a.n, 'procs': a.procs, 'topics': a.topics, 'overlay': a.overlay, 'expect_lib': a.expect_lib,
               'preload': a.preload, 'secure': bool(a.secure_env), 'invalid_trials': invalid, 'process_rc_counts': counts}
    with open(os.path.join(a.out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1, ensure_ascii=False)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    main()
