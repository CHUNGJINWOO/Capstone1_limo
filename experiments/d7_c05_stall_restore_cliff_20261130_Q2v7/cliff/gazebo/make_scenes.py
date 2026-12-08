#!/usr/bin/env python3
"""계단·낙차 정지 장면 Gazebo 월드 생성(시뮬 전용). 로봇은 움직이지 않는다. 기대 판정은 실행 전에 scenes.json에 고정한다.

장면 좌표: 로봇 base_footprint가 (0, 0)에 +x를 보고 선다. 로봇이 선 바닥 윗면 z = TOP(0.30 m 플랫폼), 그 아래 지면 z = 0.
낙차·계단 모서리 x = EDGE. 시뮬 모델의 base_footprint는 바닥보다 0.044 m 위에 있다(관측 노드 floor_z = -0.044).
사용: make_scenes.py <출력 폴더>   (있으면 실패)
"""
import json
import sys
from pathlib import Path

TOP, EDGE = 0.30, 0.65
HEAD = '''<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="cliff_world">
    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="libignition-gazebo-physics-system.so" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="libignition-gazebo-user-commands-system.so" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="libignition-gazebo-scene-broadcaster-system.so" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="libignition-gazebo-sensors-system.so" name="ignition::gazebo::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <light name="sun" type="directional"><cast_shadows>false</cast_shadows><pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.92 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>-0.2 0.2 -0.95</direction></light>
'''


def box(name, x0, x1, y0, y1, z0, z1, color='0.6 0.6 0.6'):
    cx, cy, cz = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2
    size = '%g %g %g' % (x1 - x0, y1 - y0, z1 - z0)
    geom = '<geometry><box><size>%s</size></box></geometry>' % size
    return ('    <model name="%s"><static>true</static><pose>%g %g %g 0 0 0</pose><link name="l">'
            '<collision name="c">%s</collision><visual name="v">%s<material><ambient>%s 1</ambient><diffuse>%s 1</diffuse></material></visual>'
            '</link></model>\n' % (name, cx, cy, cz, geom, geom, color, color))


def stairs(rise, run, n):
    parts = [box('platform', -1.5, EDGE, -1.5, 1.5, 0.0, TOP)]
    for i in range(n):
        top = TOP - rise * (i + 1)
        if top <= 0.001:
            break
        parts.append(box('step%d' % i, EDGE + run * i, EDGE + run * (i + 1), -1.5, 1.5, 0.0, top, '0.5 0.5 0.55'))
    return parts


SCENES = {
    'flat': ([box('platform', -1.5, 4.0, -1.5, 1.5, 0.0, TOP)], 'GROUND_OBSERVED', ['FLOOR']),
    'drop': ([box('platform', -1.5, EDGE, -1.5, 1.5, 0.0, TOP)], 'CLIFF_CANDIDATE', ['DROP_OR_STAIRS_DOWN', 'REFLECTIVE_OR_DROP']),
    'step_up': ([box('platform', -1.5, 4.0, -1.5, 1.5, 0.0, TOP), box('step', EDGE, EDGE + 0.25, -1.0, 1.0, TOP, TOP + 0.10, '0.4 0.45 0.5')],
                'UNKNOWN', ['RAISED_OBSTACLE_OR_STEP_UP', 'STAIRS_UP']),
    'stairs_down_steep': (stairs(0.15, 0.28, 2), 'UNKNOWN', ['GROUND_LOST_AHEAD']),
    'stairs_down_shallow': (stairs(0.07, 0.40, 4), 'CLIFF_CANDIDATE', ['DROP_OR_STAIRS_DOWN', 'STAIRS_DOWN', 'REFLECTIVE_OR_DROP']),
}


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=False)
    ground = box('ground', -6.0, 8.0, -4.0, 4.0, -0.1, 0.0, '0.35 0.35 0.35')
    table = {}
    for name, (parts, state, classes) in SCENES.items():
        (out / (name + '.sdf')).write_text(HEAD + ground + ''.join(parts) + '  </world>\n</sdf>\n')
        table[name] = {'expected_state': state, 'accepted_classes': classes}
    (out / 'scenes.json').write_text(json.dumps({'top_z': TOP, 'edge_x': EDGE, 'spawn_z': TOP + 0.05, 'scenes': table,
                                                 'pass_rule': '워밍업 3 s 뒤 관측의 95% 이상이 expected_state이고 class가 목록 안. '
                                                              '평지가 아닌 장면에서 GROUND_OBSERVED가 하나라도 있으면 그 수를 별도 보고(안전 위반 후보).'},
                                                ensure_ascii=False, indent=1))
    print(out)


if __name__ == '__main__':
    main()
