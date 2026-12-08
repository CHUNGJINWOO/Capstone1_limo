"""[현장 F5] LIMO에서 센서 토픽의 수신·주기·신선도·내용·TF를 잰다. 구독만 하며 아무것도 발행·설정하지 않는다.

사용: python3 -s -B f5_probe.py <출력.json> [측정 시간 s]   (Edge와 같은 ROS 환경, enclave /d5/edge_sensors)
학습 메모
- Enforce 보안에서는 일반 CLI(ros2 topic hz)의 파라미터 서비스가 거부되므로, 파라미터 서비스와 rosout을 끈 노드를 쓴다.
- 영상은 raw=True(직렬화된 바이트)로 받아 헤더 시각만 읽는다. 매 장을 역직렬화하면 측정기가 느려 주기가 낮게 나온다.
- '나이' = 받은 순간의 벽시계 − 메시지 header.stamp. 같은 LIMO 안의 값이라 두 컴퓨터의 시계 차이는 들어가지 않는다.
- 받은 것이 없으면 NO_DATA다(성공이 아니다).
"""
import json
import math
import statistics
import struct
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

BEST = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
STATIC = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TOPICS = [('/scan', LaserScan), ('/camera/depth/image_raw', Image), ('/camera/depth/camera_info', CameraInfo),
          ('/camera/color/image_raw', Image), ('/camera/ir/image_raw', Image), ('/camera/depth/points', PointCloud2),
          ('/camera/depth/ldc', None), ('/depth_obstacles/points', PointCloud2), ('/depth_obstacles/clearing_points', PointCloud2),
          ('/auto_mapping/depth_status', String), ('/odometry/lidar_odom', Odometry), ('/odom_nav2', Odometry),
          ('/diagnostics/f4_latency', None), ('/stall_detector/status_json', String), ('/odom', Odometry), ('/imu', Imu)]


def stamp_of(raw):
    """CDR 직렬화에서 header.stamp(첫 필드)를 읽는다: 4바이트 캡슐화 헤더 뒤 int32 sec, uint32 nanosec(리틀 엔디언)."""
    if len(raw) < 12 or raw[1] != 1:
        return None
    sec, nsec = struct.unpack_from('<iI', raw, 4)
    return sec + nsec * 1e-9


def main():
    out, seconds = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
    rclpy.init()
    node = Node('f5_probe', start_parameter_services=False, enable_rosout=False)
    data = {t: {'n': 0, 'rx': [], 'age': [], 'last_raw': None, 'type': m} for t, m in TOPICS}
    edges = {}

    def on_raw(topic):
        def cb(raw):
            d = data[topic]
            d['n'] += 1
            d['rx'].append(time.monotonic())
            d['last_raw'] = raw
            if d['type'] not in (None, String):
                s = stamp_of(raw)
                if s:
                    d['age'].append((time.time() - s) * 1000.0)
        return cb

    # 형식을 모르는 토픽(압축 depth, 지연 진단)은 그래프에서 형식을 알아낸 뒤 구독한다.
    from rosidl_runtime_py.utilities import get_message
    time.sleep(1.0)
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)
    graph = dict(node.get_topic_names_and_types())
    for topic, mtype in TOPICS:
        if mtype is None:
            if topic not in graph:
                continue
            mtype = get_message(graph[topic][0])
            data[topic]['type'] = None
        node.create_subscription(mtype, topic, on_raw(topic), BEST, raw=True)

    def on_tf(static):
        def cb(msg):
            for t in msg.transforms:
                key = (t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'))
                e = edges.setdefault(key, {'static': static, 'n': 0, 'age_ms': []})
                e['n'] += 1
                if not static:
                    e['age_ms'].append((time.time() - t.header.stamp.sec - t.header.stamp.nanosec * 1e-9) * 1000.0)
        return cb

    node.create_subscription(TFMessage, '/tf', on_tf(False), 100)
    node.create_subscription(TFMessage, '/tf_static', on_tf(True), STATIC)
    start = time.monotonic()
    while time.monotonic() - start < seconds:
        rclpy.spin_once(node, timeout_sec=0.05)
    elapsed = time.monotonic() - start

    result = {'seconds': round(elapsed, 2), 'wall': time.time(), 'topics': {}, 'tf': [], 'frames': {}}
    for topic, _ in TOPICS:
        d = data[topic]
        r = {'publishers': node.count_publishers(topic), 'received': d['n']}
        if d['n'] == 0:
            r['verdict'] = 'NO_DATA'
        else:
            rx = d['rx']
            gaps = [b - a for a, b in zip(rx, rx[1:])]
            if gaps:
                r.update(rate_hz=round(len(gaps) / (rx[-1] - rx[0]), 2) if rx[-1] > rx[0] else None,
                         max_gap_s=round(max(gaps), 3), tail_silence_s=round(start + elapsed - rx[-1], 3))
            if d['age']:
                a = sorted(d['age'])
                r.update(age_ms_p50=round(statistics.median(a), 1), age_ms_p95=round(a[int(.95 * (len(a) - 1))], 1), age_ms_max=round(a[-1], 1))
            mtype = dict(TOPICS)[topic]
            if mtype is not None:
                try:
                    m = deserialize_message(d['last_raw'], mtype)
                    if hasattr(m, 'header'):
                        r['frame_id'] = m.header.frame_id
                        result['frames'][topic] = m.header.frame_id.lstrip('/')
                    if mtype is LaserScan:
                        ok = [x for x in m.ranges if math.isfinite(x) and m.range_min <= x <= m.range_max and x > 0]
                        r.update(points=len(m.ranges), valid=len(ok), median_range_m=round(statistics.median(ok), 3) if ok else None)
                    elif mtype is Image:
                        buf = bytes(m.data)
                        r.update(width=m.width, height=m.height, encoding=m.encoding, bytes=len(buf), nonzero_bytes_ratio=round(1 - buf.count(0) / max(1, len(buf)), 3))
                        if m.encoding in ('16UC1', 'mono16') and not m.is_bigendian:
                            v = [x for x in struct.unpack('<%dH' % (len(buf) // 2), buf)[::17] if x > 0]
                            r.update(valid_pixel_ratio=round(len(v) / max(1, (len(buf) // 2 + 16) // 17), 3), median_raw=statistics.median(v) if v else None)
                    elif mtype is PointCloud2:
                        r.update(points=m.width * m.height, point_step=m.point_step)
                    elif mtype is String:
                        r['last'] = m.data[:700]
                except Exception as exc:                                   # 내용 확인 실패는 기록만 한다(수신 자체는 위 값)
                    r['decode_error'] = '%s: %s' % (type(exc).__name__, exc)
            r['verdict'] = 'RECEIVED'
        result['topics'][topic] = r
    for (p, c), e in sorted(edges.items()):
        a = sorted(e['age_ms'])
        result['tf'].append({'parent': p, 'child': c, 'static': e['static'], 'n': e['n'],
                             'age_ms_p50': round(statistics.median(a), 1) if a else None, 'age_ms_max': round(a[-1], 1) if a else None})
    parent = {c: p for p, c in edges}
    chains = {}
    for topic, frame in result['frames'].items():
        path, f = [frame], frame
        while f in parent and len(path) < 20:
            f = parent[f]
            path.append(f)
        chains[topic] = ' <- '.join(path)
    result['frame_chains_to_root'] = chains
    node.destroy_node()
    rclpy.shutdown()
    with open(out, 'x') as fh:
        json.dump(result, fh, indent=1, ensure_ascii=False)
    for topic, r in result['topics'].items():
        print(topic, json.dumps({k: v for k, v in r.items() if k != 'last'}, ensure_ascii=False))
    for t in result['tf']:
        print('TF', t['parent'], '->', t['child'], 'static' if t['static'] else 'dyn', t['n'], t['age_ms_p50'], t['age_ms_max'])
    print('CHAINS', json.dumps(chains, ensure_ascii=False))


if __name__ == '__main__':
    main()
