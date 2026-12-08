#!/usr/bin/env python3
"""회전 충돌 검사 노드(격리 시험용 후보, 실차 미적용).

위치: rotation_escape(/cmd_vel_escape) → **이 노드** → /cmd_vel_checked → light_safety.
- 이 노드가 죽거나 멈추면 /cmd_vel_checked 가 끊기고, 기존 light_safety 의 명령 만료로 0 이 된다(새 watchdog 없음).
- /cmd_vel(최종 출력)은 구독도 발행도 하지 않는다.
- 판정은 rotation_guard_core.decide 한 곳에서만 한다. 여기서는 입력을 모으고 base 좌표로 바꾼다.
학습 메모: TF 는 '언제 기준의 변환인가'가 중요해서, 최신 odom→base 변환의 시각 나이를 따로 검사한다.
"""
import json
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from nav2_msgs.msg import Costmap
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

import rotation_guard_core as core

LETHAL = 254          # nav2 costmap_raw: 254 치명, 255 모름
CMD_TIMEOUT = 0.25    # 입력 명령 만료(rotation_escape 와 같음)


def quat_to_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class RotationGuard(Node):
    def __init__(self):
        super().__init__('rotation_guard')
        self.p = core.Params(laser_x=self.declare_parameter('laser_x_offset', 0.103).value)
        self.base = self.declare_parameter('base_frame', 'base_footprint').value
        self.odom = self.declare_parameter('odom_frame', 'odom').value
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.cmd = None
        self.scan = self.depth = self.costmap = None
        self.last_reason = None
        self.pub = self.create_publisher(Twist, '/cmd_vel_checked', 10)
        self.status = self.create_publisher(String, '/rotation_guard/status', 10)
        self.create_subscription(Twist, '/cmd_vel_escape', self.on_cmd, 10)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/depth_obstacles/points', lambda m: setattr(self, 'depth', m), qos_profile_sensor_data)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Costmap, '/local_costmap/costmap_raw', lambda m: setattr(self, 'costmap', m), latched)
        self.create_timer(0.05, self.tick)

    def now(self):
        return self.get_clock().now()

    def age(self, stamp):
        t = Time.from_msg(stamp)
        if t.nanoseconds == 0:
            return None
        return (self.now().nanoseconds - t.nanoseconds) * 1e-9

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.linear.y, m.angular.z, self.now().nanoseconds)

    def transform(self, target, source, stamp=None):
        t = self.buf.lookup_transform(target, source, Time() if stamp is None else Time.from_msg(stamp))
        v = t.transform.translation
        return quat_to_matrix(t.transform.rotation), np.array([v.x, v.y, v.z]), t

    def gather(self):
        i = core.Inputs()
        try:
            _, _, t = self.transform(self.odom, self.base)
            i.tf_age = self.age(t.header.stamp)
            R, v, _ = self.transform(self.base, 'laser_link')
            # LiDAR 장착 위치·방향이 계산에 쓰는 값과 다르면 모든 관측 판정이 틀어지므로 거부
            i.laser_tf_ok = (abs(v[0] - self.p.laser_x) < 0.005 and abs(v[1]) < 0.005
                             and np.allclose(R, np.eye(3), atol=0.02))
        except TransformException:
            return i
        s = self.scan
        if s is not None and s.header.frame_id == 'laser_link':
            i.scan = (np.asarray(s.ranges, dtype=float), s.angle_min, s.angle_increment, s.range_max)
            i.scan_age = self.age(s.header.stamp)
        d = self.depth
        if d is not None:
            try:
                R, v, _ = self.transform(self.base, d.header.frame_id)
                xyz = point_cloud2.read_points_numpy(d, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
                pts = xyz @ R.T + v if len(xyz) else np.empty((0, 3))
                keep = (pts[:, 2] > 0.02) & (pts[:, 2] < 0.40) if len(pts) else np.zeros(0, bool)
                i.depth_pts = pts[keep][:, :2]
                i.depth_age = self.age(d.header.stamp)
            except (TransformException, ValueError, AssertionError):
                pass
        c = self.costmap
        if c is not None:
            try:
                R, v, _ = self.transform(self.base, c.header.frame_id)
                md = c.metadata
                grid = np.asarray(c.data, dtype=np.uint8).reshape(md.size_y, md.size_x)
                iy, ix = np.nonzero(grid == LETHAL)
                o = md.origin.position
                xyz = np.column_stack([o.x + (ix + 0.5) * md.resolution, o.y + (iy + 0.5) * md.resolution, np.zeros(len(ix))])
                i.costmap_pts = (xyz @ R.T + v)[:, :2] if len(xyz) else np.empty((0, 2))
                i.costmap_age = self.age(c.header.stamp)
            except (TransformException, ValueError):
                pass
        return i

    def tick(self):
        if self.cmd is None:
            return                       # 명령이 한 번도 없으면 아무것도 내지 않는다(하류 만료 = 정지)
        vx, vy, wz, t = self.cmd
        if (self.now().nanoseconds - t) * 1e-9 > CMD_TIMEOUT:
            return                       # 상류가 끊기면 우리도 침묵(마지막 명령을 되풀이하지 않는다)
        if abs(vy) > self.p.v_eps:
            v, w, why, detail = 0.0, 0.0, 'block:lateral', {}
        else:
            v, w, why, detail = core.decide(vx, wz, self.gather(), self.p)
        out = Twist()
        out.linear.x, out.angular.z = float(v), float(w)
        self.pub.publish(out)
        self.status.publish(String(data=json.dumps(dict(reason=why, in_v=round(vx, 3), in_w=round(wz, 3), **detail))))
        if why != self.last_reason:
            self.get_logger().info(f'{why} v={vx:.3f} w={wz:.3f} {detail}')
            self.last_reason = why


def main():
    rclpy.init()
    node = RotationGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
