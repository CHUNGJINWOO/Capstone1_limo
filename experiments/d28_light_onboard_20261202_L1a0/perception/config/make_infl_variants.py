#!/usr/bin/env python3
"""[Claude-05 07시] 기존 Nav2 설정만으로 '정지 구역에 들어가지 않게' 경로를 장애물에서 멀게 하는 후보(안전 여유를 **넓히는** 방향).
사용: python3 -I config/make_infl_variants.py <원본 nav2.yaml> <출력 폴더>
infl55: inflation_radius 0.28→0.55, cost_scaling_factor 7.5→3.0(두 costmap). infl55_rpp: + RPP 비용 기반 감속과 충돌 검사 켬.
robot_radius·정지 구역·속도 한계는 그대로."""
import copy
import sys

import yaml


class D(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def main(src, out):
    base = yaml.safe_load(open(src))
    for name, rpp in (('infl55', False), ('infl55_rpp', True)):
        c = copy.deepcopy(base)
        for key in ('local_costmap', 'global_costmap'):
            m = c[key][key]['ros__parameters']
            m['inflation_layer']['inflation_radius'] = 0.55
            m['inflation_layer']['cost_scaling_factor'] = 3.0
            assert m['robot_radius'] == 0.18
        if rpp:
            f = c['controller_server']['ros__parameters']['FollowPath']
            f.update(use_collision_detection=True, use_cost_regulated_linear_velocity_scaling=True, cost_scaling_dist=0.6,
                     cost_scaling_gain=1.0, inflation_cost_scaling_factor=3.0)
        yaml.dump(c, open('%s/nav2_%s.yaml' % (out, name), 'w'), Dumper=D, sort_keys=False)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
