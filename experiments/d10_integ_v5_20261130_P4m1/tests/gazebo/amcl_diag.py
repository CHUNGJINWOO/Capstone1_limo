"""AMCL 진단 기록기(Local ns, SIMULATION 전용, 아무것도 발행하지 않음).

사용: amcl_diag.py <OUT> <시나리오>
무엇을 남기는가($OUT/amcl_diag_<시나리오>.jsonl):
  amcl   : /amcl_pose가 올 때마다 자세와 분산(x, y, yaw)
  sample : 5 Hz. AMCL 추정(map→base), odom→base, GT를 map 좌표로 옮긴 값, 두 자세 각각의 scan-지도 일치율, scan 나이
  params : amcl 노드의 실제 매개변수(한 번)
왜 두 자세에서 일치율을 재는가:
  - GT 자세에서도 낮다  → 지도(또는 지도-세계 정합)·scan 자체의 문제. 위치추정을 조정해도 해결되지 않는다.
  - GT에서는 높고 AMCL 자세에서 낮다 → 추정 오차. 이때 odom yaw가 GT yaw에서 벌어지는지 함께 본다.
GT→map 변환(T)은 지도를 저장한 순간의 (게이트 map 자세, Gazebo GT) 한 쌍으로 구한다. 따라서 저장 순간의 추정 오차가 상수 오차로
남는다(절대 정확도가 아니라 '저장 시점 대비' 오차다).
일치율 정의는 기존 localization_worker.match_ratio와 같다: LiDAR 끝점이 1셀 팽창한 점유 셀에 닿는 비율.
"""
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

OUT, SCEN = Path(sys.argv[1]), sys.argv[2]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """2D 자세 합성 a∘b: b를 a 좌표계 기준으로 놓는다."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), -a[2])


class Diag(Node):
    def __init__(self):
        super().__init__('d5_amcl_diag', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.f = open(OUT / f'amcl_diag_{SCEN}.jsonl', 'a', buffering=1)
        saved = json.loads((OUT / 'saved_map.json').read_text())
        # T: GT(스폰 좌표계) → 저장 지도 좌표계
        self.T = tuple(saved['T']) if 'T' in saved else compose(tuple(saved['pose']), inverse(tuple(saved['gt'][:3])))
        self.write('meta', T=[round(v, 5) for v in self.T], map_yaml=saved.get('yaml'))
        self.grid = self.info = None
        self.scan = None
        self.params_done = False
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, latched)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.list_cli = self.create_client(ListParameters, '/amcl/list_parameters')
        self.get_cli = self.create_client(GetParameters, '/amcl/get_parameters')

    def write(self, kind, **d):
        d.update(kind=kind, wall=round(time.time(), 3), sim=round(self.get_clock().now().nanoseconds / 1e9, 3))
        self.f.write(json.dumps(d) + '\n')

    def on_map(self, m):
        g = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
        occ = g >= 65
        dil = occ.copy()
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                dil |= np.roll(np.roll(occ, dr, 0), dc, 1)
        o = m.info.origin
        self.grid, self.info = dil, (o.position.x, o.position.y, yaw_of(o.orientation), m.info.resolution)
        self.write('map', width=m.info.width, height=m.info.height, occupied=int(occ.sum()), free=int(((g >= 0) & (g < 25)).sum()),
                   unknown=int((g < 0).sum()), resolution=round(m.info.resolution, 4))

    def on_amcl(self, m):
        p, c = m.pose.pose, m.pose.covariance
        self.write('amcl', stamp=m.header.stamp.sec + m.header.stamp.nanosec / 1e9,
                   pose=[round(p.position.x, 4), round(p.position.y, 4), round(yaw_of(p.orientation), 4)],
                   var=[round(c[0], 5), round(c[7], 5), round(c[35], 5)])

    def tf(self, target, source, when=None, timeout=0.0):
        try:
            t = self.buf.lookup_transform(target, source, when or Time(), timeout=Duration(seconds=timeout))
        except Exception:                                  # TF 미수신은 기록에서 None으로 남긴다(0으로 채우지 않는다)
            return None
        tr = t.transform
        return (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))

    def gt(self):
        try:
            with open(OUT / 'gt.csv', 'rb') as f:
                f.seek(0, 2)
                f.seek(max(0, f.tell() - 400))
                line = f.read().decode().strip().split('\n')[-1]
            v = [float(x) for x in line.split(',')]
            return (v[0], (v[1], v[2], v[3])) if len(v) >= 4 else None
        except (OSError, ValueError):
            return None

    def match(self, pose_base, laser_in_base, scan):
        x0, y0, yaw = compose(pose_base, laser_in_base)
        r = np.asarray(scan.ranges, dtype=np.float32)
        a = scan.angle_min + np.arange(r.size) * scan.angle_increment
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max * .98)
        if ok.sum() < 30:
            return None
        x = x0 + r[ok] * np.cos(a[ok] + yaw) - self.info[0]
        y = y0 + r[ok] * np.sin(a[ok] + yaw) - self.info[1]
        c, s = math.cos(self.info[2]), math.sin(self.info[2])
        col = np.floor((c * x + s * y) / self.info[3]).astype(int)
        row = np.floor((-s * x + c * y) / self.info[3]).astype(int)   # OccupancyGrid는 0행이 원점 쪽(PGM과 상하 반대)
        inside = (col >= 0) & (col < self.grid.shape[1]) & (row >= 0) & (row < self.grid.shape[0])
        hits = np.zeros(col.size, dtype=bool)
        hits[inside] = self.grid[row[inside], col[inside]]
        return round(float(hits.mean()), 4)

    def fetch_params(self):
        if self.params_done or not (self.list_cli.service_is_ready() and self.get_cli.service_is_ready()):
            return
        self.params_done = True

        def listed(fut):
            names = list(fut.result().result.names)
            req = GetParameters.Request(names=names)
            self.get_cli.call_async(req).add_done_callback(
                lambda g: self.write('params', values={n: parameter_value_to_python(v) for n, v in zip(names, g.result().values)
                                                      if not isinstance(parameter_value_to_python(v), (bytes, bytearray))}))
        self.list_cli.call_async(ListParameters.Request(depth=10)).add_done_callback(listed)

    def sample(self):
        self.fetch_params()
        s, g = self.scan, self.gt()
        row = {'gt_age_s': None, 'gt_map': None}
        gt_map = None
        if g:
            gt_map = compose(self.T, g[1])
            row = {'gt_age_s': round(time.time() - g[0], 3), 'gt_map': [round(v, 4) for v in gt_map], 'gt': [round(v, 4) for v in g[1]]}
        if s is None or self.grid is None:
            self.write('sample', have_scan=s is not None, have_map=self.grid is not None, **row)
            return
        stamp = Time.from_msg(s.header.stamp)
        map_odom = self.tf('map', 'odom')                         # AMCL 보정(느리게 변함): 최신값
        odom_base = self.tf('odom', 'base_footprint', stamp, 0.05)  # 빠른 운동: scan 시각 값
        laser = self.tf('base_footprint', s.header.frame_id)
        est = compose(map_odom, odom_base) if map_odom and odom_base else None
        row.update(scan_age_s=round(self.get_clock().now().nanoseconds / 1e9 - stamp.nanoseconds / 1e9, 3),
                   map_odom=map_odom and [round(v, 4) for v in map_odom], odom=odom_base and [round(v, 4) for v in odom_base],
                   est=est and [round(v, 4) for v in est],
                   match_est=self.match(est, laser, s) if est and laser else None,
                   match_gt=self.match(gt_map, laser, s) if gt_map and laser else None,
                   range_valid=int(np.isfinite(np.asarray(s.ranges)).sum()), range_total=len(s.ranges))
        self.write('sample', **row)


def main():
    rclpy.init()
    n = Diag()
    next_t = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.05)
            if time.monotonic() >= next_t:      # 표본 주기는 벽시계(시뮬레이션이 느려져도 계속 기록)
                next_t += 0.2
                n.sample()
    except (KeyboardInterrupt, ExternalShutdownException):   # 실행기의 SIGINT 정리
        pass
    finally:
        n.f.close()


if __name__ == '__main__':
    main()
