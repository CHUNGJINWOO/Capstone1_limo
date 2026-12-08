#!/usr/bin/env python3
"""[Claude-05 12-01] 실차 기록의 /scan_slam·TF를 **지연·누락·순서만 바꿔** slam_toolbox에 재생한다(격리 netns 안에서만 실행).

[입력] rosbag2 sqlite(.db3). /tf의 map→odom(원래 SLAM의 출력)은 버린다. 헤더 시각(stamp)은 **바꾸지 않는다**.
[시간] /clock은 원래 수신 시각 축을 --rate 배속으로 흐른다. 메시지는 '원래 수신 시각 + 넣은 지연'이 지나면 보낸다 → 노드가 보는
  나이(clock − stamp)가 넣은 지연만큼 커진다.
[조건] 지연은 폭주 구간에서만 준다(평균 간격 BURST_GAP_S, 길이 0.5~3 s, 지연 0.25~2.0 s; 시드 고정). 12-01 관측(odom 표본 나이
  p99 1.24 s·최대 2.1 s)의 범위를 쓰되 **발생 빈도는 관측값이 아니라 시험용 가정(더 가혹한 쪽)**이다.
  base      : 변경 없음
  late      : scan·odom TF를 같은 지연으로, 보낸 순서 유지(대기열 밀림)
  reorder   : scan·odom TF 각 메시지에 따로 지연(순서 뒤바뀜)
  tflate    : odom TF만 지연(scan은 제때)
  fence     : late와 같은 지연에서 지연 > 0.5 s인 scan·odom TF를 버림(현재 central_ingress의 500 ms 한도 모사; 세션 재설정은 모사 안 함)
  jitter    : (대조) scan·odom TF에 0~20 ms 지연, 순서 유지
  drop1/2   : (대조) 지연 없이, 60 s / 150 s 뒤 기준 재생이 처리한 스캔 하나만 버림
[출력] <out>/result.json(처리 스캔 수=/pose 수, map→odom 이력), map.npz(마지막 /map), events.json(조건 적용 통계).
"""
import argparse
import json
import math
import random
import sqlite3
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

BURST_GAP_S, BURST_LEN_S, DELAY_S, FENCE_S = 6.0, (0.5, 3.0), (0.25, 2.0), 0.5
CONDITIONS = ('base', 'late', 'reorder', 'tflate', 'fence', 'jitter', 'drop1', 'drop2')
JITTER_S = 0.02
DROP_AT_S = {'drop1': 60.0, 'drop2': 150.0}     # [s] 이 뒤에 기준 재생(out/base1)이 처음 **처리한** 스캔 하나를 버린다


def read(bag, limit_s):
    f = sorted(Path(bag).glob('*.db3'))
    if len(f) != 1:
        raise SystemExit('db3가 하나가 아니다')
    c = sqlite3.connect('file:%s?mode=ro&immutable=1' % f[0], uri=True)
    ids = {n: i for i, n in c.execute('select id,name from topics')}
    out, t0 = [], None
    for name, cls in (('/scan_slam', LaserScan), ('/tf', TFMessage), ('/tf_static', TFMessage)):
        for ts, data in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids[name],)):
            msg = deserialize_message(data, cls)
            if name == '/tf':
                msg.transforms = [t for t in msg.transforms if not (t.header.frame_id == 'map')]
                if not msg.transforms:
                    continue
            out.append((ts * 1e-9, name, msg))
    out.sort(key=lambda e: e[0])
    t0 = min(e[0] for e in out if e[1] == '/scan_slam')
    return [e for e in out if e[1] == '/tf_static' or t0 - 2 <= e[0] <= t0 + limit_s], t0


def is_odom_tf(name, msg):
    return name == '/tf' and any(t.header.frame_id == 'odom' for t in msg.transforms)


def schedule(events, cond, seed, t0):
    """(보낼 시각, 이름, 메시지) 목록과 통계. 같은 seed면 late·fence·tflate의 폭주 구간이 같다."""
    rng = random.Random(seed)
    bursts, t = [], t0
    end = events[-1][0]
    while t < end:
        t += rng.expovariate(1 / BURST_GAP_S)
        n = rng.uniform(*BURST_LEN_S)
        bursts.append((t, t + n, rng.uniform(*DELAY_S)))
        t += n
    victim = None
    if cond in DROP_AT_S:
        poses = json.loads((Path(__file__).resolve().parent / 'out/base1/result.json').read_text())['poses']
        victim = next(p[0] for p in poses if p[0] >= t0 + DROP_AT_S[cond])
    per = random.Random(seed + 1)
    out, last = [], {}
    stats = dict(total=0, delayed=0, dropped=0, max_delay=0.0, bursts=len(bursts),
                 burst_fraction=round(sum(b - a for a, b, _ in bursts) / (end - t0), 3))
    for ts, name, msg in events:
        target = name == '/scan_slam' or is_odom_tf(name, msg)
        if cond == 'tflate':
            target = is_odom_tf(name, msg)
        d = 0.0
        if target and cond != 'base':
            stats['total'] += 1
            hit = next((x for a, b, x in bursts if a <= ts < b), None)
            if hit is not None:
                d = per.uniform(*DELAY_S) if cond == 'reorder' else hit
        # [대조 22:3x] 의미 없을 만큼 작은 변화에도 결과가 크게 달라지는지 본다(달라지면 위 조건의 차이를 지연 탓이라 할 수 없다).
        if cond == 'jitter' and target:
            d = per.uniform(0.0, JITTER_S)
        if cond in DROP_AT_S:                       # 지연 없이 스캔 1개만 뺀다
            d = 0.0
            if name == '/scan_slam' and abs(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 - victim) < 1e-6:
                stats['dropped'] += 1
                stats['dropped_stamp'] = victim
                continue
        if d > 0:
            stats['delayed'] += 1
            stats['max_delay'] = max(stats['max_delay'], d)
        if cond == 'fence' and d > FENCE_S:
            stats['dropped'] += 1
            continue
        release = ts + d
        if cond in ('late', 'tflate', 'fence', 'jitter') and name != '/tf_static':      # 대기열: 같은 토픽 안에서 순서 유지
            key = 'odom' if is_odom_tf(name, msg) else name
            release = max(release, last.get(key, release))
            last[key] = release
        out.append((release, name, msg))
    out.sort(key=lambda e: e[0])
    return out, stats


class Replay(Node):
    def __init__(self):
        super().__init__('slam_delay_replay')
        latched = QoSProfile(depth=100, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pubs = {'/scan_slam': self.create_publisher(LaserScan, '/scan_slam', 50),
                     '/tf': self.create_publisher(TFMessage, '/tf', 100),
                     '/tf_static': self.create_publisher(TFMessage, '/tf_static', latched)}
        self.clock = self.create_publisher(Clock, '/clock', 100)
        self.poses, self.map_odom, self.map = [], [], None
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self.on_pose, 100)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 200)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)

    def on_pose(self, m):
        s = m.header.stamp
        self.poses.append([s.sec + s.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y,
                           2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)])

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map':
                s = t.header.stamp
                self.map_odom.append([s.sec + s.nanosec * 1e-9, t.transform.translation.x, t.transform.translation.y,
                                      2 * math.atan2(t.transform.rotation.z, t.transform.rotation.w)])

    def on_map(self, m):
        self.map = m

    def tick(self, t):
        c = Clock()
        c.clock.sec, c.clock.nanosec = int(t), int((t % 1) * 1e9)
        self.clock.publish(c)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--cond', choices=CONDITIONS, required=True)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--rate', type=float, default=2.0)
    ap.add_argument('--seconds', type=float, default=300.0)
    a, _ = ap.parse_known_args()
    out = Path(a.out)
    out.mkdir(parents=True)
    events, t0 = read(a.bag, a.seconds)
    plan, stats = schedule(events, a.cond, a.seed, t0)
    (out / 'events.json').write_text(json.dumps(dict(stats, cond=a.cond, seed=a.seed, rate=a.rate, events=len(plan)), indent=1))
    rclpy.init()
    node = Replay()
    start_sim = min(plan[0][0], t0 - 2)
    # slam_toolbox가 구독을 붙일 때까지 시계만 흐르게 한다.
    wall0 = time.monotonic()
    while time.monotonic() - wall0 < 6 or node.pubs['/scan_slam'].get_subscription_count() == 0:
        node.tick(start_sim)
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() - wall0 > 30:
            raise SystemExit('slam_toolbox가 /scan_slam을 구독하지 않는다')
    i, wall0 = 0, time.monotonic()
    end_sim = plan[-1][0] + 8.0
    while True:
        sim = start_sim + (time.monotonic() - wall0) * a.rate
        node.tick(min(sim, end_sim))
        while i < len(plan) and plan[i][0] <= sim:
            node.pubs[plan[i][1]].publish(plan[i][2])
            i += 1
        rclpy.spin_once(node, timeout_sec=0.004)
        if sim >= end_sim:
            break
    for _ in range(200):
        rclpy.spin_once(node, timeout_sec=0.01)
    (out / 'result.json').write_text(json.dumps({'processed_scans': len(node.poses), 'published': i, 'poses': node.poses,
                                                  'map_odom': node.map_odom[::5] + node.map_odom[-1:], 't0': t0}))
    if node.map is not None:
        m = node.map
        np.savez_compressed(out / 'map.npz', data=np.array(m.data, np.int8).reshape(m.info.height, m.info.width),
                            res=m.info.resolution, origin=[m.info.origin.position.x, m.info.origin.position.y])
    print('REPLAY_DONE', a.cond, 'processed', len(node.poses), 'map', node.map is not None, flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
