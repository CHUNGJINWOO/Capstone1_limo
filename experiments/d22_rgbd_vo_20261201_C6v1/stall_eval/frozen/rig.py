"""[v6s2 시험 도구] 실제 stall_detector 노드에 가짜 시계로 입력을 넣고 control_loop를 50 Hz로 부른다(ROS 통신 없음).

입력 한 줄: dict(t, x, y, cmd, cwz, wheel, wwz, gz) — 값이 None인 센서는 그 시각에 보내지 않는다(누락 모사).
"""
import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, LaserScan

ROOT = Path(__file__).resolve().parents[2]
NEW = ROOT / 'candidate/safety/stall_detector_node.py'
BASE = ROOT.parent / 'd15_field_run_20261130_H1m7/candidate/safety/stall_detector_node.py'


def module(path, name):
    sys.path.insert(0, str(Path(path).parent))
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Rig:
    def __init__(self, mod, scan=None, **params):
        over = [Parameter('depth_mode', value='disabled'), Parameter('require_operator_unlatch', value=True)]
        over += [Parameter(k, value=v) for k, v in params.items()]
        original = mod.Node.__init__

        def init(node, name, *a, **k):
            original(node, name, parameter_overrides=over)
        mod.Node.__init__ = init
        try:
            self.node = mod.StallDetectorNode()
        finally:
            mod.Node.__init__ = original
        self.mod, self.t, self.scan_msg = mod, 100.0, scan
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(self.t * 1e9), to_msg=lambda: LaserScan().header.stamp))

    def feed(self, row):
        if row.get('x') is not None:
            m = Odometry()
            m.pose.pose.position.x, m.pose.pose.position.y = float(row['x']), float(row['y'])
            self.node.cb_lidar_odom(m)
            s = self.scan_msg
            if s is None:
                s = LaserScan(range_min=0.1, range_max=12.0, angle_min=-1.0, angle_max=1.0, angle_increment=0.1)
                s.ranges = [2.0] * 21
            self.node.cb_scan(s)
        c = Twist()
        c.linear.x, c.angular.z = float(row['cmd']), float(row.get('cwz', 0.0))
        self.node.cb_cmd_raw(c)
        if row.get('wheel') is not None:
            o = Odometry()
            o.twist.twist.linear.x, o.twist.twist.angular.z = float(row['wheel']), float(row.get('wwz', 0.0))
            self.node.cb_odom(o)
        if row.get('gz') is not None and hasattr(self.node, 'cb_imu') and hasattr(self.node, 'sub_imu'):
            i = Imu()
            i.angular_velocity.z = float(row['gz'])
            self.node.cb_imu(i)

    def run(self, rows, stop_on_latch=True):
        """rows: 시간순. (첫 래치 시각 또는 None, 지나간 상태 집합, 표시 라벨 목록)."""
        k, latched, seen, labels = 0, None, set(), []
        self.t = rows[0]['t']
        while k < len(rows):
            while k < len(rows) and rows[k]['t'] <= self.t + 1e-9:
                self.feed(rows[k])
                k += 1
            self.node.control_loop()
            seen.add(self.node.state)
            a = getattr(self.node, 'assessment', None)
            if a and (not labels or labels[-1][1] != a['label']):
                labels.append((round(self.t, 2), a['label'], tuple(a['reasons'])))
            if self.node.state == self.mod.STATE_STALL_LATCHED and latched is None:
                latched = self.t
                if stop_on_latch:
                    break
            self.t += 0.02
        return latched, seen, labels

    def close(self):
        self.node.destroy_node()
