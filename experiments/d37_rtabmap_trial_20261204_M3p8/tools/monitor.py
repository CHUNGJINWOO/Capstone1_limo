#!/usr/bin/env python3
"""시험 중 자원·센서 감시. 1 초마다 한 줄(JSON)을 새 파일에 쓴다.

사용: monitor.py <새 파일.jsonl> [--seconds 600]
기록: CPU 코어별 사용률, 온도(thermal zone), 사용 가능 메모리, 상위 CPU 프로세스, 토픽별 수신율·데이터 지연(지금-헤더 시각),
      안전 상태 발행 간격의 최댓값(제어 주기가 밀리는지 보는 대용값).

학습 메모
  * 영상은 raw=True(직렬화된 바이트)로 받아 헤더 시각만 읽는다. 그래도 구독자가 늘면 DDS 복사가 늘어 부하가 생긴다
    (카메라 원본 영상은 --images 를 줄 때만 구독한다).
  * 이 프로파일은 속도 명령을 만들지 않아 '명령 지연'(명령→바퀴)은 여기서 잴 수 없다. 구동 시험에서 따로 잰다.
  * 수신이 없는 토픽은 rate 0, latency null 로 남긴다. 값이 없는 것을 정상으로 쓰지 않는다.
"""
import argparse
import json
import os
import struct
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import String

TOPICS = {'/camera/color/camera_info': CameraInfo, '/camera/depth/camera_info': CameraInfo, '/scan': LaserScan, '/odom': Odometry,
          '/imu': Imu, '/odometry/filtered': Odometry}
IMAGES = {'/camera/color/image_raw': Image, '/camera/depth/image_raw': Image, }


def cpu_times():
    out = {}
    for line in Path('/proc/stat').read_text().splitlines():
        f = line.split()
        if f[0].startswith('cpu') and f[0] != 'cpu':
            v = list(map(int, f[1:9]))
            out[f[0]] = (sum(v), v[3] + v[4])
    return out


def temps():
    out = {}
    for z in sorted(Path('/sys/class/thermal').glob('thermal_zone*')):
        try:
            out[z.name + ':' + (z / 'type').read_text().strip()] = int((z / 'temp').read_text()) / 1000
        except (OSError, ValueError):
            pass
    return out


def processes():
    out = {}
    for d in Path('/proc').glob('[0-9]*'):
        try:
            stat = (d / 'stat').read_text()
            f = stat[stat.rindex(')') + 2:].split()
            argv = (d / 'cmdline').read_bytes().split(b'\0')
        except (OSError, ValueError):
            continue
        name = next((os.path.basename(a.decode(errors='replace')) for a in argv if a.endswith(b'.py')), stat[stat.index('(') + 1:stat.rindex(')')])
        out[int(d.name)] = (name, int(f[11]) + int(f[12]), int(f[21]) * os.sysconf('SC_PAGE_SIZE'))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--seconds', type=float, default=600)
    ap.add_argument('--images', action='store_true')
    a, ros = ap.parse_known_args()
    rclpy.init(args=ros)
    node = rclpy.create_node('rtab_trial_monitor')
    seen, status = {}, []

    def stamp_cb(topic):
        def cb(m):
            if isinstance(m, bytes):                      # CDR: 4바이트 머리 뒤에 sec(int32), nanosec(uint32)
                s, ns = struct.unpack('<iI' if m[1] == 1 else '>iI', m[4:12])
            else:
                s, ns = m.header.stamp.sec, m.header.stamp.nanosec
            seen.setdefault(topic, []).append(node.get_clock().now().nanoseconds * 1e-9 - (s + ns * 1e-9))
        return cb

    topics = dict(TOPICS, **(IMAGES if a.images else {}))
    for t, kind in topics.items():
        node.create_subscription(kind, t, stamp_cb(t), qos_profile_sensor_data, raw=kind is Image)
    node.create_subscription(String, '/safety/status', lambda m: status.append(time.monotonic()), 20)
    maps = []
    node.create_subscription(OccupancyGrid, '/rtabmap/map', lambda m: maps.append((m.info.width, m.info.height)), 1)
    tick = os.sysconf('SC_CLK_TCK')
    prev_cpu, prev_proc, prev_t = cpu_times(), processes(), time.monotonic()
    last_status = None
    end = time.monotonic() + a.seconds
    with open(a.out, 'x', buffering=1) as f:
        try:
            while time.monotonic() < end and rclpy.ok():
                nxt = prev_t + 1.0
                while time.monotonic() < nxt:
                    rclpy.spin_once(node, timeout_sec=0.05)
                now, cpu, proc = time.monotonic(), cpu_times(), processes()
                dt = now - prev_t
                cores = {k: round(100 * (1 - (v[1] - prev_cpu[k][1]) / max(1, v[0] - prev_cpu[k][0])), 1) for k, v in cpu.items() if k in prev_cpu}
                top = sorted(((round(100 * (v[1] - prev_proc[p][1]) / tick / dt, 1), v[0], p, v[2] >> 20) for p, v in proc.items() if p in prev_proc), reverse=True)[:8]
                gaps = []
                for t in status:
                    if last_status is not None:
                        gaps.append(t - last_status)
                    last_status = t
                mem = {l.split(':')[0]: int(l.split()[1]) >> 10 for l in Path('/proc/meminfo').read_text().splitlines()
                       if l.startswith(('MemAvailable', 'SwapFree'))}
                rec = {'t': round(time.time(), 2), 'cpu_pct': cores, 'temp_c': temps(), 'mem_mb': mem,
                       'top': [{'pct': p, 'name': n, 'pid': i, 'rss_mb': r} for p, n, i, r in top],
                       'topics': {t: {'hz': round(len(seen.get(t, [])) / dt, 1),
                                      'latency_ms': None if not seen.get(t) else round(1000 * sorted(seen[t])[len(seen[t]) // 2], 1),
                                      'latency_max_ms': None if not seen.get(t) else round(1000 * max(seen[t]), 1)} for t in topics},
                       'safety_status_gap_max_ms': None if not gaps else round(1000 * max(gaps), 1),
                       'rtabmap_map_size': maps[-1] if maps else None}
                f.write(json.dumps(rec) + '\n')
                seen.clear()
                status.clear()
                prev_cpu, prev_proc, prev_t = cpu, proc, now
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
