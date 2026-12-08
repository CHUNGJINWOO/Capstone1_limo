#!/usr/bin/env python3
"""[Claude-05 12-02 07시] collision_monitor 후보(모의 비교 전용; 실차 적용은 전후 수치 보고 사용자 재승인).
사용: python3 -I config/make_monitor_variants.py <원본 nav2.yaml> <출력 폴더>
원본의 PolygonStop(앞 0.4 × ±0.18, 정지)을 기준 'stop'으로 두고 approach 후보를 만든다. 발행 입력(scan·pointcloud)은 그대로.
approach 다각형 = 로봇 외형(실차 0.322×0.22 + 여유 0.03). 새 코드 없음, Humble nav2_collision_monitor 기존 기능."""
import copy
import sys

import yaml


class D(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


FOOT = [0.19, 0.14, 0.19, -0.14, -0.19, -0.14, -0.19, 0.14]  # x, y 쌍(앞 0.19, 옆 0.14: 외형 + 0.03)


def approach(m, t):
    m['polygons'] = ['FootprintApproach']
    m.pop('PolygonStop', None)
    m['FootprintApproach'] = {'type': 'polygon', 'points': list(FOOT), 'action_type': 'approach', 'time_before_collision': t,
                              'simulation_time_step': 0.1, 'max_points': 3, 'visualize': False, 'enabled': True}


def tight_stop(m, reach):
    m['polygons'].append('TightStop')
    m['TightStop'] = {'type': 'polygon', 'points': [reach, 0.14, reach, -0.14, 0.0, -0.14, 0.0, 0.14], 'action_type': 'stop',
                      'max_points': 3, 'visualize': False, 'enabled': True}


def main(src, out):
    base = yaml.safe_load(open(src))
    for name, build in (('mon_stop', lambda m: None), ('mon_appr1', lambda m: approach(m, 1.0)), ('mon_appr2', lambda m: approach(m, 2.0)),
                        ('mon_appr2_tight', lambda m: (approach(m, 2.0), tight_stop(m, 0.25)))):
        c = copy.deepcopy(base)
        build(c['collision_monitor']['ros__parameters'])
        yaml.dump(c, open('%s/nav2_%s.yaml' % (out, name), 'w'), Dumper=D, sort_keys=False)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
