"""[LiDAR 장애물 표시] Central의 /scan 끝점이 local costmap의 장애물 칸으로 나타나는지 센다. 로봇을 움직이지 않는다(arm 하지 않음).

D5_EXPECT_LIDAR=1(기본): 표시돼야 통과(보정 TF). 0: 표시되지 않아야 통과(음성 대조: laser가 base_footprint 아래인 보정 전 TF).
global costmap은 SLAM 지도(static 층)가 있어 LiDAR 표시의 근거로 쓰지 않는다. 입력이 없으면 FAIL.
학습 주석: ObstacleLayer는 전역(여기서는 odom) 좌표의 z가 최소 높이(기본 0)보다 낮은 점을 버린다.
"""
import math
import os
import time

from nav_msgs.msg import OccupancyGrid
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def run(d, out):
    expect = os.environ.get('D5_EXPECT_LIDAR', '1') == '1'
    got = {'scan': None, 'grid': []}
    buf = Buffer()
    TransformListener(buf, d)
    # 관측만 하므로 승인 가능 상태(d.ready: Watchdog 허가까지 필요, Fleet이 있어야 함)를 기다리지 않는다.
    # 첫 실행(tf80_scancm_fix_20261201rrr)은 Fleet 없이 d.ready()를 기다려 EDGE_WATCHDOG_NOT_AUTHORIZED로 실패했다(시험 코드 원인).
    up = d.until(lambda: bool(d.gate) and d.gate.get('map') and d.gate['localization'].get('ok'), 90)
    d.check('graph_observable_map_and_localization', up, (d.gate or {}).get('block_reasons'))
    if not up:
        return
    d.spin(8.0)
    d.create_subscription(LaserScan, '/scan', lambda m: got.__setitem__('scan', m), qos_profile_sensor_data)
    d.create_subscription(OccupancyGrid, '/local_costmap/costmap', got['grid'].append, 5)
    total = hits = used = 0
    laser_z = None
    seen = 0
    end = time.time() + 25.0
    while time.time() < end:
        d.spin(0.2)
        s = got['scan']
        if s is None or len(got['grid']) == seen:
            continue
        seen = len(got['grid'])
        g = got['grid'][-1]
        try:
            t = buf.lookup_transform(g.header.frame_id, s.header.frame_id, Time()).transform
            laser_z = buf.lookup_transform('base_footprint', s.header.frame_id, Time()).transform.translation.z
        except Exception:                                   # noqa: BLE001 — TF가 아직 없으면 그 표본은 세지 않는다
            continue
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        info = g.info
        used += 1
        for i, r in enumerate(s.ranges):
            if not (math.isfinite(r) and 0.3 < r < 1.6):
                continue
            a = s.angle_min + i * s.angle_increment + yaw
            x, y = t.translation.x + r * math.cos(a), t.translation.y + r * math.sin(a)
            cx = int((x - info.origin.position.x) / info.resolution)
            cy = int((y - info.origin.position.y) / info.resolution)
            if 1 <= cx < info.width - 1 and 1 <= cy < info.height - 1:
                total += 1
                hits += max(g.data[jj * info.width + ii] for ii in (cx - 1, cx, cx + 1) for jj in (cy - 1, cy, cy + 1)) >= 99
    share = hits / total if total else None
    detail = {'grid_samples': used, 'scan_points': total, 'marked_share': None if share is None else round(share, 3),
              'laser_z_in_base_footprint': None if laser_z is None else round(laser_z, 3)}
    enough = used >= 10 and total >= 300
    if expect:
        d.check('lidar_marked_in_local_costmap', enough and share >= 0.85, detail)
    else:
        d.check('negative_control_lidar_not_marked', enough and share <= 0.15, detail)
    hold = float(os.environ.get('D5_HOLD_S', '0') or 0)        # 바깥 도구(필터·관측·기록)를 붙여 볼 시간. 판정에는 쓰지 않는다.
    if hold > 0:
        d.spin(min(hold, 240.0))
    d.check('no_motion', not d.nonzero(), len(d.nonzero()))
