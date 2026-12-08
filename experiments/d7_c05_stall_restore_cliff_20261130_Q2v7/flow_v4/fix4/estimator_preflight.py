#!/usr/bin/env python3
"""[Claude-05 2026-11-30] Gazebo 시작 확인(Edge 도메인, 구독만): 추정기 출력과 odom TF의 발행자가 하나씩인지.

왜: 추정기를 바꿔 시험할 때 같은 토픽·TF를 두 노드가 내면 SLAM·Nav2·Safety Gate가 섞인 값을 받는다.
확인: (1) 각 odometry·진단 토픽의 발행 노드가 정확히 기대한 하나 (2) /tf 발행 노드는 relay와 robot_state_publisher뿐이며 relay 포함
  (3) 실제로 odom→base_footprint가 도착(양성 대조) 하고 이 도메인에 map→odom은 없음 (4) 두 odometry 메시지가 도착.
좌표: odom→base_footprint, 단위 m·rad(여기서는 존재만 본다). 어떤 것도 발행하지 않는다.
사용: estimator_preflight.py <f4|plicp> <결과 json(새 파일)> · 종료 0 통과, 1 실패
"""
import json
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

F4, PLICP, RELAY = 'lidar_scan_matcher_odom_node', 'plicp_lidar_odom_candidate', 'odom_tf_relay_node'
EXPECT = {
    'f4': {'/odometry/lidar_odom': [F4], '/diagnostics/f4_latency': [F4], '/odom_nav2': [RELAY]},
    'plicp': {'/odometry/lidar_odom': [PLICP], '/diagnostics/f4_latency': [PLICP], '/odom_nav2': [RELAY],
              '/odometry/f4_odom': [F4], '/diagnostics/f4_shadow': [F4]},
}
TF_ALLOWED = {RELAY, 'robot_state_publisher'}
WAIT_S = 20.0


def evaluate(estimator, publishers, tf_publishers, seen):
    """ROS 없는 판정부: 문제 목록(비면 통과)."""
    bad = ['%s publishers %s != %s' % (t, publishers.get(t), v) for t, v in EXPECT[estimator].items()
           if sorted(publishers.get(t) or []) != v]
    extra = sorted(set(tf_publishers) - TF_ALLOWED)
    if extra or tf_publishers.count(RELAY) != 1:
        bad.append('/tf publishers %s (unexpected %s, relay must be 1)' % (sorted(tf_publishers), extra))
    if not seen.get('odom_tf'):
        bad.append('odom->base_footprint TF not received')
    if seen.get('map_odom_tf'):
        bad.append('unexpected map->odom TF in edge domain')
    odom_topics = [t for t in EXPECT[estimator] if t.startswith('/odometry/')]
    bad += ['no message on ' + t for t in odom_topics if not seen.get(t)]
    return bad


def main(argv):
    estimator, out = argv[1], argv[2]
    assert estimator in EXPECT
    rclpy.init()
    node = rclpy.create_node('d5_estimator_preflight')
    seen = {'odom_tf': 0, 'map_odom_tf': 0}

    def on_tf(msg):
        for t in msg.transforms:
            pair = (t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'))
            seen['odom_tf'] += pair == ('odom', 'base_footprint')
            seen['map_odom_tf'] += pair == ('map', 'odom')

    node.create_subscription(TFMessage, '/tf', on_tf, 100)
    for topic in [t for t in EXPECT[estimator] if t.startswith('/odometry/')]:
        node.create_subscription(Odometry, topic, lambda m, k=topic: seen.__setitem__(k, seen.get(k, 0) + 1),
                                 qos_profile_sensor_data)
    names = lambda topic: [i.node_name for i in node.get_publishers_info_by_topic(topic)]
    t0, bad = time.monotonic(), ['not evaluated']
    while time.monotonic() - t0 < WAIT_S:
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.monotonic() - t0 < 3.0:                     # 발견이 안정되기 전에는 판정하지 않는다
            continue
        pubs = {t: names(t) for t in EXPECT[estimator]}
        tf_pubs = names('/tf')
        bad = evaluate(estimator, pubs, tf_pubs, seen)
        if not bad:
            break
    result = {'estimator': estimator, 'ok': not bad, 'problems': bad, 'publishers': {t: names(t) for t in EXPECT[estimator]},
              'tf_publishers': names('/tf'), 'received': seen}
    with open(out, 'x') as f:
        json.dump(result, f, indent=1)
    print('ESTIMATOR_PREFLIGHT', 'PASS' if not bad else 'FAIL', bad)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if not bad else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
