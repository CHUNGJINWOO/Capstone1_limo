"""원본 bag 하나를 D3 Edge staging 네임스페이스로 재생한다. 원본 추정기를 실행하지 않는다."""
import argparse
from importlib.util import module_from_spec, spec_from_file_location
from itertools import chain
import json
from pathlib import Path
import time
import uuid

import rclpy
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml

from central_ingress import Ingress
from replay_checks import TYPES, rows

HERE = Path(__file__).resolve().parent
TOPICS = {'/scan': 'scan', '/odom_nav2': 'odom', '/tf': 'tf', '/tf_static': 'static',
          '/camera/depth/image_raw': 'depth', '/camera/depth/camera_info': 'camera_info'}


def run(node, bag, stream, duration, hold):
    config = yaml.safe_load((HERE / 'central_remaps.yaml').read_text())
    keys = ('depth', 'camera_info', 'static') if stream == 'depth' else ('scan', 'odom', 'tf', 'static')
    selected = [topic for topic, key in TOPICS.items() if key in keys]
    samples = rows(bag, selected)
    first = next(samples, None)
    if first is None:
        raise ValueError('지정한 스트림이 bag에 없습니다')
    publishers = {
        t: node.create_publisher(TYPES[t], config['inputs'][TOPICS[t]], Ingress.qos(TOPICS[t])) for t in selected
    }
    edge = node.create_publisher(String, config['inputs']['session'], Ingress.qos('session'))
    clock = node.create_publisher(Clock, '/clock', 10)
    start_ns = first[1]
    # 같은 기록 내부의 header stamp는 기록 시각보다 앞설 수 있다. 이 세션은 오프라인 bag 하나에만 유효하다.
    state = String(data=json.dumps({'session_id': 'bag-' + uuid.uuid4().hex,
                                    'epoch': 1, 'since_ns': start_ns - 1_000_000_000, 'connected': True}))
    deadline = time.monotonic() + 8
    while edge.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if edge.get_subscription_count() == 0:
        raise RuntimeError('D3 ingress가 발견되지 않았습니다')
    start_wall = time.monotonic()
    last_heartbeat = 0.0

    def wait(until):
        nonlocal last_heartbeat
        while True:
            now = time.monotonic()
            if now - last_heartbeat >= 0.2:
                edge.publish(state)
                last_heartbeat = now
            if now >= until:
                break
            rclpy.spin_once(node, timeout_sec=min(0.05, until - now))
    for topic, when, msg in chain([first], samples):
        seconds = (when - start_ns) / 1e9
        if duration and seconds > duration:
            break
        wait(start_wall + seconds)
        sec, nsec = divmod(when, 1_000_000_000)
        clock.publish(Clock(clock=Time(sec=sec, nanosec=nsec)))
        if topic == '/tf':
            msg = TFMessage(transforms=[t for t in msg.transforms
                                        if (t.header.frame_id, t.child_frame_id) == ('odom', 'base_footprint')])
            if not msg.transforms:
                continue
        publishers[topic].publish(msg)
    # 마지막 sim 시각을 유지하면서 map_saver가 latched map을 받을 시간을 둔다.
    wait(time.monotonic() + hold)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--stream', choices=('depth', 'mapping'), required=True)
    parser.add_argument('--duration', type=float, default=0)
    parser.add_argument('--hold', type=float, default=15)
    args = parser.parse_args()
    if min(args.duration, args.hold) < 0:
        parser.error('시간은 0 이상이어야 합니다')
    spec = spec_from_file_location('d3_launch', HERE / 'central_replay.launch.py')
    launch = module_from_spec(spec)
    spec.loader.exec_module(launch)
    launch.require_isolation()
    rclpy.init()
    node = rclpy.create_node('d3_bag_edge')
    try:
        run(node, args.bag, args.stream, args.duration, args.hold)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
