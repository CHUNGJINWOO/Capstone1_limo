#!/usr/bin/env python3
"""[Claude-05 12-02] **모의 전용**: 2D 모의(tests/mock_world.py)와 같은 평면 배치의 Gazebo 월드를 만든다. 낮은 상자 높이만 인자.
사용: python3 -s -B gazebo/make_world.py <mock_world 폴더> <낮은 상자 높이 m> <출력.world>"""
import math
import sys
from pathlib import Path

sys.path.insert(0, sys.argv[1])
import mock_world as M  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
from extra import extra_segments  # noqa: E402

PLUGINS = [('libignition-gazebo-imu-system.so', 'Imu', ''), ('libignition-gazebo-physics-system.so', 'Physics', ''),
           ('libignition-gazebo-user-commands-system.so', 'UserCommands', ''),
           ('libignition-gazebo-scene-broadcaster-system.so', 'SceneBroadcaster', ''),
           ('libignition-gazebo-sensors-system.so', 'Sensors', '<render_engine>ogre2</render_engine>')]


def block(name, cx, cy, sx, sy, h, yaw=0.0, color='0.6 0.6 0.6 1'):
    geom = '<geometry><box><size>%.4f %.4f %.4f</size></box></geometry>' % (sx, sy, h)
    return ('<model name="%s"><static>true</static><pose>%.4f %.4f %.4f 0 0 %.6f</pose><link name="l"><collision name="c">%s</collision>'
            '<visual name="v">%s<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual></link></model>'
            % (name, cx, cy, h / 2, yaw, geom, geom, color, color))


def main(height, out):
    body = []
    for n, ((ax, ay), (bx, by)) in enumerate(list(M.SEGMENTS) + extra_segments()):  # 벽·장애물 윤곽은 두께 2 cm 판
        body.append(block('wall%d' % n, (ax + bx) / 2, (ay + by) / 2, math.hypot(bx - ax, by - ay) + 0.02, 0.02, 0.6,
                          math.atan2(by - ay, bx - ax)))
    for n in range(len(M.LOW) // 4):
        xs = [p[0] for s in M.LOW[4 * n:4 * n + 4] for p in s]
        ys = [p[1] for s in M.LOW[4 * n:4 * n + 4] for p in s]
        body.append(block('low%d' % n, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, max(xs) - min(xs), max(ys) - min(ys),
                          height, color='0.8 0.2 0.1 1'))
    plugins = ''.join('<plugin filename="%s" name="ignition::gazebo::systems::%s">%s</plugin>' % p for p in PLUGINS)
    ground = ('<model name="ground"><static>true</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal>'
              '<size>20 20</size></plane></geometry></collision><visual name="v"><geometry><plane><normal>0 0 1</normal><size>20 20</size>'
              '</plane></geometry><material><ambient>0.4 0.4 0.4 1</ambient><diffuse>0.4 0.4 0.4 1</diffuse></material></visual></link></model>')
    light = '<light name="sun" type="directional"><pose>0 0 10 0 0 0</pose><direction>-0.5 0.1 -0.9</direction></light>'
    Path(out).write_text('<?xml version="1.0"?><sdf version="1.8"><world name="sim_world"><physics name="10ms" type="ode">'
                         '<max_step_size>0.01</max_step_size><real_time_factor>1.0</real_time_factor></physics>%s%s%s%s</world></sdf>\n'
                         % (plugins, light, ground, ''.join(body)))


if __name__ == '__main__':
    main(float(sys.argv[2]), sys.argv[3])
