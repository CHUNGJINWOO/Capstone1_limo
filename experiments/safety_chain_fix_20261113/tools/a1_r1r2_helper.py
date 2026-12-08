#!/usr/bin/env python3
"""a1_r1r2_helper.py - helper processes for tools/a1_r1r2_live_test.py (mock inputs only; no robot, no motor).

relay  : forwards <src> -> <dst> (PointCloud2, sensor QoS). The time reference is the first /cmd_vel_pre_cm message (the harness publishes it from the
         end of warm-up, wt = 0). From wt >= cut_s it silently STOPS forwarding while the process (and the memory node behind it) stays alive:
         the R2 partial failure "memory node healthy, memory_points not delivered".
inject : publishes fixed base_footprint points on /collision_monitor/memory_points at 20 Hz (stamp = now) and, with --footprint, the approach rectangle
         (+-0.19 x +-0.14, float32 Point32 like obstacle_memory_node) on /collision_monitor/approach_footprint at 5 Hz. Used for exact edge cases.
Every action is logged with monotonic and wall time to <log>.jsonl."""
import argparse, json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PolygonStamped, Point32
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


class Relay(Node):
    def __init__(s, a):
        super().__init__('a1_r2_relay'); s.a = a; s.log = open(a.log, 'w'); s.t_ref = None; s.cut = False; s.fwd = 0; s.drop = 0
        s.pub = s.create_publisher(PointCloud2, a.dst, qos_profile_sensor_data)
        s.create_subscription(PointCloud2, a.src, s.on_pts, qos_profile_sensor_data); s.create_subscription(Twist, '/cmd_vel_pre_cm', s.on_pre, 10)
        s.create_timer(1.0, lambda: s.w('stats', forwarded=s.fwd, dropped=s.drop, cut=s.cut))

    def w(s, k, **kw): s.log.write(json.dumps(dict(k=k, mono=time.monotonic(), wall=time.time(), wt=None if s.t_ref is None else round(time.monotonic() - s.t_ref, 3), **kw)) + '\n'); s.log.flush()

    def on_pre(s, m):
        if s.t_ref is None: s.t_ref = time.monotonic(); s.w('t_ref_first_pre_cm')

    def on_pts(s, m):
        if s.t_ref is not None and not s.cut and time.monotonic() - s.t_ref >= s.a.cut_s: s.cut = True; s.w('cut', after_forwarded=s.fwd)
        if s.cut: s.drop += 1; return
        s.pub.publish(m); s.fwd += 1


class Inject(Node):
    def __init__(s, a):
        super().__init__('a1_edge_injector'); s.a = a; s.log = open(a.log, 'w')
        s.pts = [tuple(float(v) for v in p.split(',')) for p in a.points.split(';') if p]
        s.pub = s.create_publisher(PointCloud2, '/collision_monitor/memory_points', qos_profile_sensor_data); s.create_timer(0.05, s.tick)
        if a.footprint:
            s.fp = s.create_publisher(PolygonStamped, '/collision_monitor/approach_footprint', 10); s.create_timer(0.2, s.pub_fp)
        s.n = 0; s.w('start', points=s.pts, footprint=a.footprint)

    def w(s, k, **kw): s.log.write(json.dumps(dict(k=k, mono=time.monotonic(), wall=time.time(), **kw)) + '\n'); s.log.flush()

    def tick(s):
        h = Header(); h.frame_id = 'base_footprint'; h.stamp = s.get_clock().now().to_msg()
        s.pub.publish(point_cloud2.create_cloud_xyz32(h, [(x, y, 0.05) for x, y in s.pts] or [(100.0, 100.0, 5.0)])); s.n += 1

    def pub_fp(s):
        m = PolygonStamped(); m.header.frame_id = 'base_footprint'; m.header.stamp = s.get_clock().now().to_msg()
        m.polygon.points = [Point32(x=x, y=y, z=0.0) for x, y in ((0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14))]; s.fp.publish(m)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('mode', choices=['relay', 'inject']); ap.add_argument('--log', required=True)
    ap.add_argument('--src', default='/collision_monitor/memory_points_src'); ap.add_argument('--dst', default='/collision_monitor/memory_points'); ap.add_argument('--cut-s', type=float, default=1e9)
    ap.add_argument('--points', default=''); ap.add_argument('--footprint', action='store_true')
    a = ap.parse_args(); rclpy.init(); n = Relay(a) if a.mode == 'relay' else Inject(a)
    try: rclpy.spin(n)
    except (KeyboardInterrupt, Exception): pass


if __name__ == '__main__':
    main()
