#!/usr/bin/env python3
"""[LIMO에서 실행, 접속·시험 승인 뒤에만] 짧은 RGB-D 동시 기록 + 부하 감시. 구독(기록)만 하며 아무것도 발행·설정 변경하지 않는다.

사용: rgbd_record.py <새 폴더> [--seconds 30] (--guard-log <launch.log> | --stationary) [--baseline] [--topics topics_rgbd.txt]
  --baseline   기록 없이 같은 감시만(켬/끔 비교용). --stationary 모터 차단·정지 상태에서만(명령 지연 로그가 없을 때)
먼저 필요한 것: 컬러가 켜진 스택(camera rgb:=true, LIMO 에서 확인 전). 같은 UVC 장치를 쓰는 d31 limo_cam_record 와 함께 켜지 않는다.

학습 메모
  * 기록이 안전이나 주행에 영향을 주면 '기록'을 먼저 끈다. 이 스크립트는 로봇의 어떤 것도 정지·해제하지 않는다.
  * 원본 영상은 크다(컬러 640x480x3, 깊이 640x400x2). 30 s 에 1 GB 안팎이 될 수 있어 시작 전에 디스크를 본다.
  * 감시는 영상을 구독하지 않는다(부하를 더하지 않게). /safety/status 와 /proc, 드라이버 로그만 읽는다.
  * 감시 입력을 못 읽으면 '정상'이 아니라 중단이다.
"""
import argparse
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

GUARD = re.compile(rb'GUARD_STATE .*?stamp_age_ms=([0-9.]+)')
BAD_AGE_MS = 70.0
MAX_TEMP_C = 85.0
SAFETY_GAP_S = 2.0
BYTES_PER_S = 45e6                       # 컬러 30 Hz 까지 가정한 넉넉한 추정
RESERVE = 3e9
H = Path(__file__).resolve().parent


def read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def temperature():
    v = []
    for hw in glob.glob('/sys/class/hwmon/hwmon*'):
        if read(hw + '/name') == 'coretemp':
            v += [int(x) / 1000 for x in map(read, glob.glob(hw + '/temp*_input')) if x]
    return max(v) if v else None


def throttle():
    v = [int(x) for x in map(read, glob.glob('/sys/devices/system/cpu/cpu*/thermal_throttle/package_throttle_count')) if x]
    return max(v) if v else None


def cpu_times():
    f = [int(x) for x in read('/proc/stat').splitlines()[0].split()[1:]]
    return sum(f), f[3] + f[4]


class GuardLog:
    def __init__(self, path):
        self.f = open(path, 'rb')
        self.f.seek(0, 2)
        self.last_seen = time.monotonic()

    def worst(self):
        ages = [float(x) for x in GUARD.findall(self.f.read())]
        if ages:
            self.last_seen = time.monotonic()
        return max(ages) if ages else None


def load_topics(path):
    out = []
    for line in Path(path).read_text().splitlines():
        t = line.strip()
        if t and not t.startswith('#'):
            req, t = t.startswith('!'), t.lstrip('!')
            if t.rstrip('/').endswith('/cmd_vel') or t == 'cmd_vel':
                raise SystemExit('거부: 최종 /cmd_vel 은 구독하지 않는다')
            out.append((t, req))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--seconds', type=float, default=30.0)
    ap.add_argument('--guard-log')
    ap.add_argument('--stationary', action='store_true')
    ap.add_argument('--baseline', action='store_true')
    ap.add_argument('--topics', default=str(H / 'topics_rgbd.txt'))
    ap.add_argument('--no-temp', action='store_true', help='노트북 격리 시험 전용(coretemp 없는 환경)')
    a = ap.parse_args()
    if not 5 <= a.seconds <= 60:
        raise SystemExit('--seconds 는 5~60 (짧은 선택 시험)')
    if bool(a.guard_log) == bool(a.stationary):
        raise SystemExit('--guard-log <launch.log> 또는 --stationary 중 하나가 필요하다')
    topics = load_topics(a.topics)
    out = Path(a.out)
    out.mkdir(parents=True)                                   # 있으면 실패(덮어쓰지 않음)

    def finish(reason, ok, **extra):
        (out / 'session.json').write_text(json.dumps(dict(reason=reason, ok=ok, baseline=a.baseline, **extra), indent=1, ensure_ascii=False))
        print(('RGBD_DONE ' if ok else 'RGBD_STOP ') + reason)
        raise SystemExit(0 if ok else 3)

    need = 0 if a.baseline else a.seconds * BYTES_PER_S + RESERVE
    free = shutil.disk_usage(out).free
    if free < need:
        finish(f'refused: disk free {free / 1e9:.1f} GB < {need / 1e9:.1f} GB', False)
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('rgbd_record_monitor')
    status = {'t': None, 'v': {}}

    def on(m):
        try:
            status['v'], status['t'] = json.loads(m.data), time.monotonic()
        except ValueError:
            pass
    node.create_subscription(String, '/safety/status', on, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    end = time.monotonic() + 8
    missing = [t for t, r in topics if r]
    while time.monotonic() < end and (missing or status['t'] is None):
        rclpy.spin_once(node, timeout_sec=0.2)
        missing = [t for t, r in topics if r and node.count_publishers(t) < 1]
    if missing:
        finish('refused: no publisher for ' + ', '.join(missing), False)
    if status['t'] is None:
        finish('refused: /safety/status not received', False)
    if status['v'].get('latched') is not False:
        finish(f"refused: safety latched or unknown ({status['v'].get('reason')})", False)
    temp = temperature()
    if not a.no_temp and (temp is None or temp >= MAX_TEMP_C):
        finish(f'refused: temperature {temp}', False)
    guard = GuardLog(a.guard_log) if a.guard_log else None
    rec, log = None, None
    if not a.baseline:
        log = open(out / 'bag.log', 'wb')
        rec = subprocess.Popen(['ros2', 'bag', 'record', '--include-hidden-topics', '--max-cache-size', '200000000', '-o', str(out / 'bag')]
                               + [t for t, _ in topics], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: stop.append('operator'))
    t0, th0, prev, why = time.monotonic(), throttle(), cpu_times(), None
    worst_age = None
    with open(out / 'monitor.jsonl', 'w') as mon:
        next_row = t0
        while why is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            if status['v'].get('latched') is not False:
                why = f"safety latched ({status['v'].get('reason')})"
            elif now - status['t'] > SAFETY_GAP_S:
                why = '/safety/status lost'
            elif stop:
                why = 'operator'
            elif rec is not None and rec.poll() is not None:
                why = f'recorder exited {rec.returncode}'
            if now >= next_row:
                next_row += 1.0
                cur = cpu_times()
                busy = 100 * (1 - (cur[1] - prev[1]) / max(1, cur[0] - prev[0]))
                prev = cur
                temp, th = temperature(), throttle()
                age = guard.worst() if guard else None
                if age is not None:
                    worst_age = max(worst_age or 0, age)
                size = sum(p.stat().st_size for p in (out / 'bag').glob('*')) if rec is not None and (out / 'bag').exists() else 0
                mon.write(json.dumps({'t': round(now - t0, 1), 'cpu_pct': round(busy, 1), 'temp_c': temp, 'throttle': th, 'cmd_age_ms': age,
                                      'bag_bytes': size, 'safety': status['v'].get('state')}) + '\n')
                mon.flush()
                if why is None:
                    if not a.no_temp and (temp is None or temp >= MAX_TEMP_C):
                        why = f'temperature {temp}'
                    elif th0 is not None and th is not None and th > th0:
                        why = 'thermal throttle'
                    elif age is not None and age >= BAD_AGE_MS:
                        why = f'command age {age} ms'
                    elif guard and now - guard.last_seen > 5:
                        why = 'guard log silent'
                    elif shutil.disk_usage(out).free < RESERVE and not a.baseline:
                        why = 'disk low'
            if why is None and now - t0 >= a.seconds:
                why = 'completed'
    if rec is not None and rec.poll() is None:
        os.killpg(rec.pid, signal.SIGINT)
        try:
            rec.wait(30)
        except subprocess.TimeoutExpired:
            os.killpg(rec.pid, signal.SIGKILL)
            rec.wait(5)
            why += ' (recorder killed; bag may be unusable)'
    if not a.baseline and not list((out / 'bag').glob('*.db3')):
        why += ' (no bag file)'
    finish(why, why == 'completed', seconds=round(time.monotonic() - t0, 1), max_cmd_age_ms=worst_age, stationary=a.stationary)


if __name__ == '__main__':
    main()
