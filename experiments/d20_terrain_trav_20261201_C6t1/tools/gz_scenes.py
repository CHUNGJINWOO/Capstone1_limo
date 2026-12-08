"""Gazebo 정지 장면: 상자 목록 하나로 SDF와 정답 높이장을 함께 만든다. 로봇 모델 없이 깊이 카메라+IMU만 둔 고정 거치대(주행 없음).

상자: (중심 x, y, 윗면 높이 z_top, 길이 lx, 폭 ly, pitch, roll). 윗면은 중심점에서 높이 z_top이고 pitch(+면 앞이 낮아짐)·roll로 기운다.
"""
import math
import sys

import numpy as np

H, PITCH, CAM_X = 0.185, 0.04, 0.084
HFOV = 2 * math.atan(320 / 476.46)
THICK = 0.05


def B(x0, x1, z=0.0, y0=-1.5, y1=1.5):
    return ((x0 + x1) / 2, (y0 + y1) / 2, z, x1 - x0, y1 - y0, 0.0, 0.0)


def ramp(x0, length, angle_deg, z0=0.0):
    """x0에서 높이 z0로 시작해 앞(+x)으로 angle_deg 올라가는(음수면 내려가는) 경사판."""
    a = math.radians(angle_deg)
    run = length * math.cos(a)
    return (x0 + run / 2, 0.0, z0 + length * math.sin(a) / 2, length, 3.0, -a, 0.0)


def scenes():
    S = {}
    S['flat'] = dict(boxes=[B(-1, 4)], safe=[B(-1, 4)], kind='NONE', slope=(0, 0))
    S['ramp_up_10'] = dict(boxes=[B(-1, 0.7), ramp(0.7, 2.5, 10)], kind='NONE', slope=(10, 0), slope_from=0.7)
    S['ramp_down_10'] = dict(boxes=[B(-1, 0.7), ramp(0.7, 2.5, -10)], kind='NONE', slope=(-10, 0), slope_from=0.7)
    S['on_ramp_up_10'] = dict(boxes=[ramp(-1.0 * math.cos(math.radians(10)), 4.0, 10, -1.0 * math.sin(math.radians(10)))], kind='NONE',
                              slope=(10, 0), rig_pitch=-math.radians(10))
    S['on_cross_8'] = dict(boxes=[(1.0, 0.0, 0.0, 4.0, 3.0, 0.0, math.radians(8))], kind='NONE', slope=(0, 8), rig_roll=math.radians(8))
    for r, name in ((0.05, 'stairs_up_05_30'), (0.10, 'stairs_up_10_30')):
        S[name] = dict(boxes=[B(-1, 0.8)] + [B(0.8 + 0.3 * k, 0.8 + 0.3 * (k + 1) if k < 3 else 4, r * (k + 1)) for k in range(4)],
                       safe=[B(-1, 4)], kind='STAIRS_UP')
    for r, name in ((0.05, 'stairs_down_05_30'), (0.10, 'stairs_down_10_30')):
        S[name] = dict(boxes=[B(-1, 0.7)] + [B(0.7 + 0.3 * k, 0.7 + 0.3 * (k + 1) if k < 3 else 4, -r * (k + 1)) for k in range(4)],
                       safe=[B(-1, 4)], kind='STAIRS_DOWN')
    S['drop_30'] = dict(boxes=[B(-1, 0.8), B(0.8, 4, -0.30)], safe=[B(-1, 4)], kind='DROP')
    S['drop_06'] = dict(boxes=[B(-1, 0.8), B(0.8, 4, -0.06)], safe=[B(-1, 4)], kind='DROP')
    S['hole'] = dict(boxes=[B(-1, 0.8), B(1.05, 4), B(0.8, 1.05, 0, -1.5, -0.15), B(0.8, 1.05, 0, 0.15, 1.5),
                            B(0.8, 1.05, -0.20, -0.15, 0.15)], safe=[B(-1, 4)], kind='DROP')
    S['box_05'] = dict(boxes=[B(-1, 4), B(0.8, 0.9, 0.05, -0.10, 0.10)], safe=[B(-1, 4)], kind='RAISED')
    S['box_03'] = dict(boxes=[B(-1, 4), B(0.8, 0.9, 0.03, -0.10, 0.10)], safe=[B(-1, 4)], kind='RAISED')
    for sc in S.values():
        sc.setdefault('safe', sc['boxes'])
    return S


def height_fn(boxes, base=-1.0):
    def f(x, y):
        x, y = np.asarray(x, float), np.asarray(y, float)
        z = np.full(np.broadcast(x, y).shape, base)
        for cx, cy, top, lx, ly, pitch, roll in boxes:
            ex, ey = lx / 2 * math.cos(pitch), ly / 2 * math.cos(roll)
            inside = (np.abs(x - cx) <= ex + 1e-9) & (np.abs(y - cy) <= ey + 1e-9)
            zz = top - math.tan(pitch) * (x - cx) + math.tan(roll) * (y - cy)
            z = np.where(inside, np.maximum(z, zz), z)
        return z
    return f


def sdf(sc):
    models = []
    for k, (cx, cy, top, lx, ly, pitch, roll) in enumerate(sc['boxes']):
        # 윗면 중심이 (cx, cy, top)이 되도록 상자 중심을 법선 반대 방향으로 두께의 반만큼 내린다
        n = (math.sin(pitch) * math.cos(roll), -math.sin(roll), math.cos(pitch) * math.cos(roll))
        c = (cx - n[0] * THICK / 2, cy - n[1] * THICK / 2, top - n[2] * THICK / 2)
        shade = 0.45 + 0.1 * (k % 3)
        geo = '<geometry><box><size>%.5f %.5f %.3f</size></box></geometry>' % (lx, ly, THICK)
        models.append('<model name="b%d"><static>true</static><pose>%.5f %.5f %.5f %.6f %.6f 0</pose><link name="l">'
                      '<collision name="c">%s</collision><visual name="v">%s<material><ambient>%g %g %g 1</ambient>'
                      '<diffuse>%g %g %g 1</diffuse></material></visual></link></model>'
                      % (k, c[0], c[1], c[2], roll, pitch, geo, geo, shade, shade, shade, shade, shade, shade))
    rr, rp = sc.get('rig_roll', 0.0), sc.get('rig_pitch', 0.0)
    rig = '''<model name="rig"><pose>0 0 0 %.6f %.6f 0</pose>
  <link name="base">
    <inertial><mass>0.5</mass><inertia><ixx>0.01</ixx><iyy>0.01</iyy><izz>0.01</izz></inertia></inertial>
    <sensor name="depth" type="depth_camera"><pose>%.3f 0 %.3f 0 %.4f 0</pose><topic>terrain/depth</topic><update_rate>10</update_rate>
      <always_on>1</always_on>
      <camera><horizontal_fov>%.6f</horizontal_fov><image><width>640</width><height>400</height><format>R_FLOAT32</format></image>
        <clip><near>0.15</near><far>4.0</far></clip>
        <noise><type>gaussian</type><mean>0</mean><stddev>0.002</stddev></noise></camera></sensor>
    <sensor name="imu" type="imu"><topic>terrain/imu</topic><update_rate>100</update_rate><always_on>1</always_on></sensor>
  </link>
  <joint name="fix" type="fixed"><parent>world</parent><child>base</child></joint>
</model>''' % (rr, rp, CAM_X, H, PITCH, HFOV)
    return '''<?xml version="1.0"?>
<sdf version="1.8"><world name="terrain">
<physics name="p" type="ignored"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
<plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
<plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
<gravity>0 0 -9.8</gravity>
<light type="directional" name="sun"><direction>-0.3 0.2 -0.9</direction><diffuse>0.8 0.8 0.8 1</diffuse></light>
%s
%s
</world></sdf>
''' % ('\n'.join(models), rig)


if __name__ == '__main__':
    out = sys.argv[1]
    for name, sc in scenes().items():
        with open('%s/%s.sdf' % (out, name), 'x') as f:
            f.write(sdf(sc))
        print(name)
