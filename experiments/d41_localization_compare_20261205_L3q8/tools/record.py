#!/usr/bin/env python3
"""위치 추정 재생 시험의 관측자: map->odom, odom->base, 스캔, 추정 자세를 받은 순간의 재생 시각과 함께 저장한다.
사용: record.py <결과.npz> <estimator: amcl|slamloc|carto> <초기 x> <y> <yaw>   (SIGINT 로 끝낸다)
학습 메모
  * 지표는 여기서 계산하지 않는다. 원자료만 남기고 metrics.py 가 같은 방법으로 계산한다.
  * amcl 은 정지 중에는 갱신하지 않으므로, Agent(localization_worker)처럼 아직 자세가 확정 전이면 /request_nomotion_update 를 1 Hz 로 부른다.
  * /map 발행자와 map->odom 발행 노드 수를 기록한다(중복 TF 발행 확인).
"""
import math, signal, sys
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_srvs.srv import Empty

out, est = sys.argv[1], sys.argv[2]
init = [float(v) for v in sys.argv[3:6]]
rclpy.init()
n = Node('loc_record', parameter_overrides=[Parameter('use_sim_time', value=True)])
now = lambda: n.get_clock().now().nanoseconds * 1e-9
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
mo, ob, pose, scans, scan_t = [], [], [], [], []
meta = {}
laser = {}

def on_tf(m):
    for t in m.transforms:
        row = (now(), t.header.stamp.sec + t.header.stamp.nanosec * 1e-9, t.transform.translation.x, t.transform.translation.y, yaw(t.transform.rotation))
        k = (t.header.frame_id, t.child_frame_id)
        if k == ('map', 'odom'): mo.append(row)
        elif k == ('odom', 'base_footprint'): ob.append(row)

def on_scan(m):
    scan_t.append((now(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angle_min, m.angle_increment, m.range_min, m.range_max))
    scans.append(np.asarray(m.ranges, np.float32))

def on_pose(m):
    c = m.pose.covariance; p = m.pose.pose
    pose.append((now(), p.position.x, p.position.y, yaw(p.orientation), c[0], c[7], c[35]))

n.create_subscription(TFMessage, '/tf', on_tf, 500)
n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose' if est == 'amcl' else '/pose', on_pose, 50)
ip = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
nm = n.create_client(Empty, '/request_nomotion_update')
state = dict(sent=0, t=None)

def drive():
    # amcl 만: 구독이 연결되면 초기 위치를 보낸다(Agent 와 같은 공분산). slamloc/carto 는 시작 매개변수로 받는다.
    if est != 'amcl' or now() <= 0:
        return
    if not state['sent'] and ip.get_subscription_count() >= 1:
        m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'; m.header.stamp = n.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = init[0], init[1]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(init[2] / 2), math.cos(init[2] / 2)
        c = [0.0] * 36; c[0] = c[7] = .06; c[35] = .06; m.pose.covariance = c
        ip.publish(m); state['sent'] = 1; state['t'] = now()
    elif state['sent'] and now() - state['t'] < 60 and nm.service_is_ready():
        nm.call_async(Empty.Request())

def graph():
    meta['map_publishers'] = max(meta.get('map_publishers', 0), n.count_publishers('/map'))
    meta['nodes'] = sorted({a for a, _ in n.get_node_names_and_namespaces()} | set(meta.get('nodes', [])))
    meta['tf_publishers'] = sorted({i.node_name for i in n.get_publishers_info_by_topic('/tf')} | set(meta.get('tf_publishers', [])))

from rclpy.clock import Clock, ClockType
n.create_timer(1.0, drive, clock=Clock(clock_type=ClockType.STEADY_TIME))
n.create_timer(5.0, graph, clock=Clock(clock_type=ClockType.STEADY_TIME))
stop = []
signal.signal(signal.SIGINT, lambda *a: stop.append(1))
while not stop:
    rclpy.spin_once(n, timeout_sec=0.1)
L = max((len(s) for s in scans), default=0)
S = np.full((len(scans), L), np.nan, np.float32)
for i, s in enumerate(scans): S[i, :len(s)] = s
import json
np.savez_compressed(out, mo=np.array(mo), ob=np.array(ob), pose=np.array(pose), scan_t=np.array(scan_t), scans=S, init=np.array(init),
                    meta=json.dumps(dict(meta, estimator=est, nomotion_after_init=True)))
print('mo', len(mo), 'ob', len(ob), 'pose', len(pose), 'scan', len(scans), meta)
assert len(scans) > 100 and len(ob) > 100, '입력 미수신: 성공으로 세지 않는다'
