"""[모의 전용] 시험 장면: 평면 배치 하나에서 Gazebo 월드(sdf)와 저장 지도(pgm/yaml)를 같이 만든다.

학습 메모: 월드와 지도를 따로 손으로 그리면 둘이 어긋나 '위치 오차'처럼 보인다. 그래서 같은 선분·블록 목록에서 둘 다 만든다.
지도 좌표 = Gazebo 월드 좌표(위치 추정 대신 참값 map->odom 을 쓰기 때문).
"""
import math

import numpy as np

OUTER = [((0.0, 0.0), (7.0, 0.0)), ((7.0, 0.0), (7.0, 5.0)), ((7.0, 5.0), (0.0, 5.0)), ((0.0, 5.0), (0.0, 0.0))]
DOOR_W = 0.60          # 좁은 통로 폭. footprint 반경 0.18 → 로봇 중심이 설 수 있는 띠 0.24 m, 정지 영역 반폭 0.18 → 좌우 여유 0.12 m
DOOR_Y, DOOR_X0, DOOR_X1 = 1.5, 3.0, 4.2


def blocks(world):
    """속이 찬 장애물 [(x0, y0, x1, y1)]."""
    if world == 'corridor':
        return [(DOOR_X0, 0.0, DOOR_X1, DOOR_Y - DOOR_W / 2), (DOOR_X0, DOOR_Y + DOOR_W / 2, DOOR_X1, 5.0)]
    assert world == 'open'
    return [(5.2, 3.4, 5.6, 4.2)]


def rect(x0, y0, x1, y1):
    k = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    return [(k[i], k[(i + 1) % 4]) for i in range(4)]


def segments(world):
    out = list(OUTER)
    for b in blocks(world):
        out += rect(*b)
    return out


# 이름: (월드, 시작 x y yaw, 목표 x y yaw, 사건, 목표 제한 s)
SCENES = {
    'straight': ('open', (1.0, 2.0, 0.0), (4.0, 2.0, 0.0), None, 60),
    'align180': ('open', (3.0, 2.0, 0.0), (3.0, 2.0, math.pi), None, 45),          # 제자리 180도(목표 방향 정렬만)
    'back180': ('open', (4.0, 2.0, 0.0), (2.0, 2.0, math.pi), None, 60),           # 뒤쪽 목표: 먼저 크게 돌아야 한다
    'narrow': ('corridor', (1.2, 2.5, 0.0), (5.6, 1.5, 0.0), None, 90),            # 비스듬히 접근해 0.6 m 통로 1.2 m 통과
    'stall': ('open', (1.0, 2.0, 0.0), (4.5, 2.0, 0.0), {'kind': 'ahead', 'at_x': 1.8, 'face': 0.42, 'size': (0.10, 0.30, 0.6)}, 100),
    'remove_tall': ('corridor', (1.0, 1.5, 0.0), (5.6, 1.5, 0.0),
                    {'kind': 'fixed', 'at_x': 1.6, 'center': (3.05, DOOR_Y), 'size': (0.10, 0.50, 0.6), 'remove_after': 25.0}, 110),
    'remove_low': ('corridor', (1.0, 1.5, 0.0), (5.6, 1.5, 0.0),                    # 높이 8 cm: LiDAR 는 못 보고 Depth 만 본다
                   {'kind': 'fixed', 'at_x': 1.6, 'center': (3.05, DOOR_Y), 'size': (0.10, 0.50, 0.08), 'remove_after': 25.0}, 110),
}


def box_sdf(name, cx, cy, sx, sy, h, yaw=0.0):
    geom = '<geometry><box><size>%.4f %.4f %.4f</size></box></geometry>' % (sx, sy, h)
    return ('<model name="%s"><static>true</static><pose>%.4f %.4f %.4f 0 0 %.6f</pose><link name="l"><collision name="c">%s</collision>'
            '<visual name="v">%s<material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse></material></visual></link></model>'
            % (name, cx, cy, h / 2, yaw, geom, geom))


def write_world(world, path):
    names = [('libignition-gazebo-imu-system.so', 'Imu', ''), ('libignition-gazebo-physics-system.so', 'Physics', ''),
             ('libignition-gazebo-user-commands-system.so', 'UserCommands', ''),
             ('libignition-gazebo-scene-broadcaster-system.so', 'SceneBroadcaster', ''),
             ('libignition-gazebo-sensors-system.so', 'Sensors', '<render_engine>ogre2</render_engine>')]
    plugins = ''.join('<plugin filename="%s" name="ignition::gazebo::systems::%s">%s</plugin>' % p for p in names)
    ground = ('<model name="ground"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal>'
              '<size>20 20</size></plane></geometry></collision><visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size>'
              '</plane></geometry><material><ambient>0.4 0.4 0.4 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual></link></model>')
    light = '<light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><direction>-0.5 0.1 -0.9</direction></light>'
    body = [box_sdf('wall%d' % n, (a[0] + b[0]) / 2, (a[1] + b[1]) / 2, math.dist(a, b) + 0.02, 0.02, 0.6, math.atan2(b[1] - a[1], b[0] - a[0]))
            for n, (a, b) in enumerate(OUTER)]
    body += [box_sdf('block%d' % n, (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.6) for n, (x0, y0, x1, y1) in enumerate(blocks(world))]
    path.write_text('<?xml version="1.0"?><sdf version="1.8"><world name="sim_world"><physics name="10ms" type="ode">'
                    '<max_step_size>0.01</max_step_size><real_time_factor>1.0</real_time_factor></physics>%s%s%s%s</world></sdf>\n'
                    % (plugins, light, ground, ''.join(body)))


def write_map(world, folder):
    res, ox, oy, w, h = 0.05, -0.5, -0.5, 160, 120
    x = ox + (np.arange(w) + 0.5) * res
    y = oy + (np.arange(h) + 0.5) * res
    gx, gy = np.meshgrid(x, y)
    img = np.full((h, w), 205, np.uint8)                       # 바깥 = 미지
    img[(gx > 0) & (gx < 7) & (gy > 0) & (gy < 5)] = 254       # 안 = 빈칸
    for (ax, ay), (bx, by) in OUTER:
        vx, vy = bx - ax, by - ay
        k = np.clip(((gx - ax) * vx + (gy - ay) * vy) / (vx * vx + vy * vy), 0, 1)
        img[np.hypot(gx - ax - k * vx, gy - ay - k * vy) <= 0.03] = 0
    for x0, y0, x1, y1 in blocks(world):
        img[(gx > x0 - 0.005) & (gx < x1 + 0.005) & (gy > y0 - 0.005) & (gy < y1 + 0.005)] = 0
    (folder / 'map.pgm').write_bytes(b'P5\n%d %d\n255\n' % (w, h) + img[::-1].tobytes())
    (folder / 'map.yaml').write_text('image: map.pgm\nresolution: %.2f\norigin: [%.2f, %.2f, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n'
                                     'free_thresh: 0.196\n' % (res, ox, oy))
