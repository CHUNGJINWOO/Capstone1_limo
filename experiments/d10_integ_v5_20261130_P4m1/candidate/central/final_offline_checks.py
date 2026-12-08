"""ROS 참가자 없이 V3의 실제 관측·시간 판정과 Depth 전달 차단을 검증한다."""
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from builtin_interfaces.msg import Time

import depth_delivery
from obstacle_memory_node_v3 import ObstacleMemory
from central_core import Fence


def fixture():
    # 생성자 설정을 그대로 사용한다. ROS 통신 객체만 대용품으로 주입한다.
    settings = {}
    node = ObstacleMemory.__new__(ObstacleMemory)
    def declare(name, value):
        settings[name] = '/clearing' if name == 'clearing_topic' else value
    node.declare_parameter = declare
    node.get_parameter = lambda name: SimpleNamespace(value=settings[name])
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=10_000_000_000, to_msg=lambda: Time(sec=10)))
    node.create_subscription = node.create_service = node.create_timer = lambda *args: None
    node.create_publisher = lambda *args: SimpleNamespace(publish=lambda msg: None)
    from obstacle_memory_node_v3 import Node, tf2_ros
    with patch.object(Node, '__init__', lambda *args: None), patch.object(tf2_ros, 'Buffer'), patch.object(tf2_ros, 'TransformListener'):
        ObstacleMemory.__init__(node)
    node.tf = lambda *args: (0., 0., 0.)
    return node


def check_observations():
    n = fixture()
    n.scan_t = n.depth_t = 9.95
    base = (0., 0., 0.)
    rot = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    tf = (rot, np.array([0.10, 0., 0.19]))
    cell = (22, 0)
    n.cells[cell] = dict(src='depth', free=0, hits=1, t_first=7., t_hit=7., travel=0.)
    # 센서가 계속 정상이어도 셀이 재관측됐다는 뜻이 아니다.
    n.tick()
    assert cell in n.cells and n.ttl_expired_retained == 1 and n.cells[cell]['free'] == 0
    h = Header(stamp=Time(sec=10), frame_id='camera_depth_optical_frame')
    empty = point_cloud2.create_cloud_xyz32(h, [])
    far = [(0.001*j, 0., 2.0) for j in (-1, 0, 1)]
    occluded = point_cloud2.create_cloud_xyz32(h, far + [(0., 0., 0.60)])
    wrong = point_cloud2.create_cloud_xyz32(Header(stamp=Time(sec=10), frame_id='other'), far)
    short = point_cloud2.create_cloud_xyz32(h, [(0., 0., 0.98)] * 3)
    for clearing in (None, empty, occluded, wrong, short):
        n.proc_depth(empty, tf, base, clearing)
        assert n.cells[cell]['free'] == 0
    # 각기 다른 수신 stamp의 실제 반환만 연속 해제 근거로 사용한다.
    for k in range(n.p['n_free_depth']):
        hh = Header(stamp=Time(sec=10, nanosec=k), frame_id=h.frame_id)
        n.proc_depth(point_cloud2.create_cloud_xyz32(hh, []), tf, base,
                     point_cloud2.create_cloud_xyz32(hh, far))
    assert cell not in n.cells
    # LiDAR invalid beam도 미관측이다.
    n.cells[cell] = dict(src='scan', free=0, hits=1, t_first=7., t_hit=7., travel=0.)
    scan = LaserScan(header=Header(stamp=Time(sec=10), frame_id='laser_link'), angle_increment=0.05,
                     range_min=0.12, range_max=10., ranges=[float('nan'), float('inf')])
    n.proc_scan(scan, base)
    assert n.cells[cell]['free'] == 0
    print('PASS TTL 보존, 미관측·가림·잘못된 프레임·근거리 반환 거부, 실제 반환 해제, LiDAR invalid')


def check_delivery():
    messages = []
    node = SimpleNamespace(started=0., received_at=None, stamp=0, reason=None,
                           pub=SimpleNamespace(publish=lambda msg: messages.append(json.loads(msg.data))),
                           get_logger=lambda: SimpleNamespace(error=lambda reason: None))
    with patch.object(depth_delivery.time, 'monotonic', return_value=9.0):
        depth_delivery.Delivery.check(node)
    assert node.reason == 'DEPTH_DELIVERY_STARTUP_TIMEOUT' and not messages[-1]['ready']
    node.reason = None
    with patch.object(depth_delivery.time, 'monotonic', return_value=10.0):
        depth_delivery.Delivery.receive(node, PointCloud2(width=640, height=400, point_step=16, row_step=10240,
            header=Header(stamp=Time(sec=10), frame_id='camera_depth_optical_frame'), data=bytes(4096000)))
        depth_delivery.Delivery.check(node)
    assert messages[-1]['ready'] and not messages[-1]['drive_authority']
    with patch.object(depth_delivery.time, 'monotonic', return_value=11.26):
        depth_delivery.Delivery.check(node)
    assert node.reason == 'DEPTH_DELIVERY_STALE' and not messages[-1]['ready']
    print('PASS Depth 초기 미수신·수신·중단 진단, 주행 권한 독립')


if __name__ == '__main__':
    check_observations()
    check_delivery()
    old = {'session_id': 'edge', 'epoch': 3, 'since_ns': 1, 'connected': True, 'boot_id': 'boot1'}
    fence = Fence()
    assert fence.edge_state(old)
    assert not fence.edge_state(dict(old, boot_id='boot2'))
    assert fence.block == 'RESTART_REQUIRED'
    # 새 Central 프로세스가 센서 세션을 받더라도 주행 승인 데이터는 재생하지 않는다.
    new = Fence()
    assert new.edge_state(dict(old, boot_id='boot2'))
    assert new.boot_id == 'boot2'
    print('PASS Edge boot 교체 시 기존 그래프 차단 및 새 센서 세션 분리')
