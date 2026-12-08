#!/usr/bin/env python3
"""[Claude-05 12-02] Gazebo 참값(/ground_truth/world_odom)을 2D 모의와 같은 world.csv 형식으로 기록하고 모의 차체 외형
(x ±0.145, y ±0.115: 바퀴 바깥)과 상자·벽의 겹침(간격 ≤ 5 mm)을 COLLISION 행으로 남긴다. 사용: truth_recorder.py <mock 폴더> <run 폴더>"""
import math
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter

sys.path.insert(0, sys.argv[1])
import mock_world as M  # noqa: E402
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
from extra import extra_segments  # noqa: E402

HALF, TOUCH = (0.145, 0.115), 0.005


def outline(segments):
    pts = []
    for a, b in segments:
        n = int(math.dist(a, b) / 0.005) + 2
        pts.append(np.linspace(a, b, n))
    return np.concatenate(pts)


def main():
    rclpy.init()
    node = rclpy.create_node('d5_truth', parameter_overrides=[Parameter('use_sim_time', value=False)])
    low, walls = outline(M.LOW), outline(list(M.SEGMENTS) + extra_segments())
    log = open(sys.argv[2] + '/world.csv', 'x', buffering=1)
    last = [0.0]

    def on(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(th), math.sin(th)
        now = time.time()
        for kind, pts in (('LOW_COLLISION', low), ('COLLISION', walls)):
            d = pts - [p.x, p.y]
            bx, by = d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c
            if np.hypot(np.maximum(np.abs(bx) - HALF[0], 0), np.maximum(np.abs(by) - HALF[1], 0)).min() <= TOUCH:
                log.write('%.3f,%s,%.3f,%.3f\n' % (now, kind, p.x, p.y))
        if now - last[0] >= 0.1:
            last[0] = now
            log.write('%.3f,POSE,%.3f,%.3f,%.3f\n' % (now, p.x, p.y, th))

    node.create_subscription(Odometry, '/ground_truth/world_odom', on, 20)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
