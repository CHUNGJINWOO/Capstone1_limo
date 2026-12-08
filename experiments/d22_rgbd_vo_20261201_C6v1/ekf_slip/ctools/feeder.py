#!/usr/bin/env python3
"""[Claude-04] 격리 netns 안의 EKF 후보 시험 입력·기록기. 실제 central_ingress·tf_audit·어댑터·ekf_node에 Edge 쪽 토픽을 흘려 넣는다.

입력: --synth <이름>(합성 구간) 또는 --bag <실차 bag> [--skip s] [--dur s](시각을 지금으로 옮겨 실시간 재생; 참값 없음).
기록: /odom_nav2, /tf의 odom→base_footprint, /d3/central/state, tf_fault, /d5/ekf/health → <out>.json. 로봇·네트워크에 닿지 않는다."""
import argparse, json, math, sys, time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped

wrap = lambda a: math.atan2(math.sin(a), math.cos(a))
ANG = np.linspace(-1.92, 1.92, 244)


def ranges(kind):
    with np.errstate(divide='ignore'):
        r = np.abs(1.0 / np.sin(ANG))                       # 평행 벽 y=±1
        if kind == 'room':
            r = np.minimum(r, np.where(np.cos(ANG) > 0, 2.0 / np.cos(ANG), np.inf))
    r[r > 8] = np.inf
    return r


def seg(name, dur, v=0.0, w=0.0, scan='room', drop=(), delay=0.11, **over):
    d = dict(name=name, dur=dur, v=v, w=w, scan=scan, drop=set(drop), delay=delay,
             wheel_v=v, wheel_w=w, icp_v=v, icp_w=w, gyro_w=w)
    d.update(over)
    return d


SYNTH = {
    'basic': [seg('warmup', 4), seg('straight', 6, v=0.1), seg('stop1', 4), seg('rotate', 6, w=0.4), seg('stop2', 4),
              seg('rotate_icp_under14', 6, w=-0.4, icp_w=-0.344), seg('stop3', 4),
              seg('straight_corridor', 6, v=0.1, scan='corridor'), seg('stop4', 3)],
    'slip': [seg('warmup', 4), seg('slip_room', 5, wheel_v=0.14), seg('rest1', 4), seg('slip_corridor', 5, scan='corridor', wheel_v=0.14),
             seg('rest2', 4), seg('slip_rotate', 5, wheel_w=0.4), seg('rest3', 3)],
    'loss': [seg('warmup', 4), seg('corridor_icp_short', 8, v=0.14, scan='corridor', icp_v=0.025), seg('rest1', 3),
             seg('room_icp_short', 8, v=0.14, scan='room', icp_v=0.025), seg('rest2', 3)],
    'drop': [seg('warmup', 4), seg('go', 3, v=0.1), seg('wheel_drop', 1.5, v=0.1, drop=('wheel',)), seg('back1', 3, v=0.1),
             seg('imu_drop', 1.5, v=0.1, drop=('imu',)), seg('back2', 3, v=0.1), seg('icp_drop', 1.5, v=0.1, drop=('icp',)),
             seg('back3', 3, v=0.1), seg('icp_delay400ms', 3, v=0.1, delay=0.40), seg('back4', 3, v=0.1),
             seg('icp_delay700ms', 3, v=0.1, delay=0.70), seg('back5', 4, v=0.1), seg('rest', 2)],
    'nobase': [seg('warmup', 6, drop=('wheel', 'imu')), seg('go', 5, v=0.1, drop=('wheel', 'imu')), seg('nowheel_only', 5, v=0.1, drop=('wheel',))],
    'ekfdeath': [seg('warmup', 4), seg('go', 4, v=0.1), seg('after_kill', 5, v=0.1)],
}


class Feed:
    def __init__(self):
        rclpy.init()
        self.n = rclpy.create_node('ekf_test_feeder')
        rel = lambda d: QoSProfile(depth=d, reliability=ReliabilityPolicy.RELIABLE)
        tl = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = {
            'scan': self.n.create_publisher(LaserScan, '/d3/edge/scan', qos_profile_sensor_data),
            'odom': self.n.create_publisher(Odometry, '/d3/edge/odom_nav2', rel(20)),
            'tf': self.n.create_publisher(TFMessage, '/d3/edge/tf', rel(100)),
            'static': self.n.create_publisher(TFMessage, '/d3/edge/tf_static', tl),
            'wheel': self.n.create_publisher(Odometry, '/d5/edge/wheel_odom', rel(20)),
            'imu': self.n.create_publisher(Imu, '/d3/edge/imu', qos_profile_sensor_data),
            'session': self.n.create_publisher(String, '/d3/edge/session', tl),
        }
        self.rec = {'out': [], 'tf': [], 'state': [], 'fault': [], 'health': [], 'in': {'icp': [], 'wheel': [], 'gyro': []}, 'tf_writers': set()}
        self.n.create_subscription(Odometry, '/odom_nav2', self.on_out, rel(50))
        self.n.create_subscription(TFMessage, '/tf', self.on_tf, rel(100))
        self.n.create_subscription(String, '/d3/central/state', self.on_state, tl)
        self.n.create_subscription(String, '/d3/central/tf_fault', lambda m: self.rec['fault'].append((self.t(), m.data)), tl)
        self.n.create_subscription(String, '/d5/ekf/health', self.on_health, rel(1))
        self.t0 = None
        self.last_session = self.last_writers = 0.0

    def t(self):
        return time.time() - (self.t0 or time.time())

    @staticmethod
    def yaw(q):
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_out(self, m):
        p = m.pose.pose
        s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.rec['out'].append((self.t(), s - (self.t0 or s), p.position.x, p.position.y, self.yaw(p.orientation), m.twist.twist.linear.x, m.twist.twist.angular.z))

    def on_tf(self, m):
        for t in m.transforms:
            if (t.header.frame_id, t.child_frame_id) == ('odom', 'base_footprint'):
                self.rec['tf'].append((self.t(), t.transform.translation.x, t.transform.translation.y, self.yaw(t.transform.rotation)))

    def on_state(self, m):
        d = json.loads(m.data)
        key = (tuple(d['block_reasons']), d['sensor_input_fresh'])
        if not self.rec['state'] or self.rec['state'][-1][1] != key:
            self.rec['state'].append((self.t(), key))
        self.rec['counts'] = d['counts']
        self.rec['ekf_state'] = d.get('ekf')

    def on_health(self, m):
        d = json.loads(m.data)
        key = (d['ok'], tuple(d['reasons']), d['degenerate'], tuple(d.get('uncertain', [])))   # [C06] 표시 사유도 기록
        if not self.rec['health'] or self.rec['health'][-1][1] != key:
            self.rec['health'].append((self.t(), key))
        self.rec['adapter_counts'] = d['counts']

    def session(self, since_ns, force=False):
        if force or time.time() - self.last_session > 0.2:
            self.last_session = time.time()
            self.pub['session'].publish(String(data=json.dumps({'session_id': 'test', 'epoch': 1, 'since_ns': since_ns, 'boot_id': 'testboot', 'connected': True})))
        if time.time() - self.last_writers > 1.0:
            self.last_writers = time.time()
            for e in self.n.get_publishers_info_by_topic('/tf'):
                self.rec['tf_writers'].add(e.node_name)

    @staticmethod
    def stamp(msg_header, t):
        msg_header.stamp.sec = int(t)
        msg_header.stamp.nanosec = int((t - int(t)) * 1e9)

    def spin_until(self, when, since_ns):
        while True:
            self.session(since_ns)
            left = when - time.time()
            rclpy.spin_once(self.n, timeout_sec=max(0.0, min(left, 0.002)))
            if time.time() >= when:
                return

    def odom_msg(self, stamp, x, y, yaw, vx, wz, vy=0.0, child='base_footprint', cov=True):
        o = Odometry()
        self.stamp(o.header, stamp)
        o.header.frame_id, o.child_frame_id = 'odom', child
        o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = float(vx), float(vy), float(wz)
        return o

    def tf_of(self, o):
        t = TransformStamped(header=o.header, child_frame_id=o.child_frame_id)
        t.transform.translation.x, t.transform.translation.y = o.pose.pose.position.x, o.pose.pose.position.y
        t.transform.rotation = o.pose.pose.orientation
        return TFMessage(transforms=[t])

    def wait_ready(self):
        end = time.time() + 15
        while time.time() < end:
            rclpy.spin_once(self.n, timeout_sec=0.1)
            if self.pub['odom'].get_subscription_count() >= 1 and self.pub['session'].get_subscription_count() >= 1:
                break
        for _ in range(20):
            rclpy.spin_once(self.n, timeout_sec=0.05)

    def synth(self, name, kill_file):
        segs = SYNTH[name]
        rng = np.random.default_rng(7)
        self.wait_ready()
        self.t0 = time.time() + 0.5
        since = int((self.t0 - 0.2) * 1e9)
        st = TFMessage()
        for parent, child, x in (('base_footprint', 'base_link', 0.0), ('base_link', 'imu_link', 0.0), ('base_link', 'laser_link', 0.103)):
            t = TransformStamped(child_frame_id=child)
            t.header.frame_id, t.transform.translation.x, t.transform.rotation.w = parent, x, 1.0
            self.stamp(t.header, self.t0)
            st.transforms.append(t)
        self.session(since, True)
        self.pub['static'].publish(st)
        dt, k, tx, ty, tyaw, ix, iy, iyaw = 0.01, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
        pending, bounds, acc = [], [], 0.0
        for s in segs:
            start = acc
            if s['name'] == 'after_kill' and kill_file:
                open(kill_file, 'w').write('kill')
            for _ in range(int(round(s['dur'] / dt))):
                now = self.t0 + k * dt
                self.spin_until(now, since)
                tyaw += s['w'] * dt
                tx += s['v'] * math.cos(tyaw) * dt
                ty += s['v'] * math.sin(tyaw) * dt
                iyaw += s['icp_w'] * dt
                ix += s['icp_v'] * math.cos(iyaw) * dt
                iy += s['icp_v'] * math.sin(iyaw) * dt
                moving = abs(s['wheel_v']) + abs(s['wheel_w']) > 0
                if k % 2 == 0 and 'wheel' not in s['drop']:
                    wv = s['wheel_v'] + (rng.normal(0, 0.008) if moving else 0.0)
                    self.pub['wheel'].publish(self.odom_msg(now, 0, 0, 0, wv, s['wheel_w'], child='base_link'))
                if 'imu' not in s['drop']:
                    m = Imu()
                    self.stamp(m.header, now)
                    m.header.frame_id, m.angular_velocity.z = 'imu_link', float(s['gyro_w'] + rng.normal(0, 0.001))
                    self.pub['imu'].publish(m)
                if k % 10 == 0:
                    sc = LaserScan(angle_min=float(ANG[0]), angle_max=float(ANG[-1]), angle_increment=float(ANG[1] - ANG[0]),
                                   range_min=0.01, range_max=64.0, scan_time=0.1)
                    self.stamp(sc.header, now)
                    sc.header.frame_id = 'laser_link'
                    sc.ranges = [float(v) for v in ranges(s['scan']) + rng.normal(0, 0.004, ANG.size)]
                    self.pub['scan'].publish(sc)
                    if 'icp' not in s['drop']:
                        o = self.odom_msg(now, ix, iy, iyaw, s['icp_v'] + rng.normal(0, 0.01), s['icp_w'] + rng.normal(0, 0.005), vy=rng.normal(0, 0.008))
                        pending.append((now + s['delay'], o))
                while pending and pending[0][0] <= time.time():
                    o = pending.pop(0)[1]
                    self.pub['odom'].publish(o)
                    self.pub['tf'].publish(self.tf_of(o))
                    self.rec['in']['icp'].append((self.t(), o.pose.pose.position.x, o.pose.pose.position.y))
                pending.sort(key=lambda p: p[0])
                k += 1
                acc += dt
            bounds.append({'name': s['name'], 't0': round(start, 2), 't1': round(acc, 2), 'truth': (tx, ty, tyaw), 'icp': (ix, iy, iyaw)})
        self.spin_until(time.time() + 1.0, since)
        return bounds

    def bag(self, path, skip, dur):
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
        r = rosbag2_py.SequentialReader()
        r.open(rosbag2_py.StorageOptions(uri=path, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        types = {t.name: t.type for t in r.get_all_topics_and_types()}
        want = ['/scan', '/odom', '/imu', '/odometry/lidar_odom', '/tf_static']
        r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in want if t in types]))
        msgs, static = [], {}
        first = None
        while r.has_next():
            name, data, rx = r.read_next()
            rx *= 1e-9
            first = rx if first is None else first
            if name == '/tf_static':
                for t in deserialize_message(data, get_message(types[name])).transforms:
                    static[t.child_frame_id] = t
                continue
            if rx - first < skip:
                continue
            if rx - first > skip + dur:
                break
            msgs.append((rx, name, data))
        self.wait_ready()
        self.t0 = time.time() + 1.0
        offset = self.t0 - msgs[0][0]
        since = int((self.t0 - 0.5) * 1e9)
        self.session(since, True)
        self.pub['static'].publish(TFMessage(transforms=list(static.values())))
        for rx, name, data in msgs:
            self.spin_until(rx + offset, since)
            m = deserialize_message(data, get_message(types[name]))
            stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 + offset
            self.stamp(m.header, stamp)
            ts = stamp - self.t0
            if name == '/scan':
                self.pub['scan'].publish(m)
            elif name == '/odom':
                self.pub['wheel'].publish(m)
                self.rec['in']['wheel'].append((ts, m.twist.twist.linear.x, m.twist.twist.angular.z))
            elif name == '/imu':
                self.pub['imu'].publish(m)
                self.rec['in']['gyro'].append((ts, m.angular_velocity.z))
            else:
                self.pub['odom'].publish(m)
                self.pub['tf'].publish(self.tf_of(m))
                p = m.pose.pose
                self.rec['in']['icp'].append((ts, p.position.x, p.position.y, self.yaw(p.orientation), m.twist.twist.linear.x))
        self.spin_until(time.time() + 1.0, since)


def main():
    a = argparse.ArgumentParser()
    a.add_argument('--synth')
    a.add_argument('--bag')
    a.add_argument('--skip', type=float, default=0.0)
    a.add_argument('--dur', type=float, default=1e9)
    a.add_argument('--out', required=True)
    a.add_argument('--kill-file')
    args = a.parse_args()
    f = Feed()
    bounds = f.synth(args.synth, args.kill_file) if args.synth else f.bag(args.bag, args.skip, args.dur)
    f.rec['tf_writers'] = sorted(f.rec['tf_writers'])
    f.rec.update(bounds=bounds, args=vars(args))
    with open(args.out, 'x') as h:
        json.dump(f.rec, h)
    print('FEED_DONE out=%d tf=%d writers=%s fault=%s' % (len(f.rec['out']), len(f.rec['tf']), f.rec['tf_writers'], f.rec['fault']))
    f.n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
