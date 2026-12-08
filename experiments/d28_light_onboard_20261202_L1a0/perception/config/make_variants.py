#!/usr/bin/env python3
"""[Claude-05 12-02] 통합 nav2 설정(사본)에서 변형을 만든다: robot_radius(늘리는 값만)와 Depth 층 분리(낮음=Voxel, 높음=2D).
사용: python3 -I config/make_variants.py <원본 nav2.yaml> <출력 폴더> 이름=반경[:split] ..."""
import copy
import sys

import yaml


class Dumper(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def split(m):
    base = m.pop('depth_layer')
    mark, clear = base['depth_mark'], base['depth_clear']
    m['depth_low_layer'] = dict(plugin='nav2_costmap_2d::VoxelLayer', enabled=True, origin_z=0.0, z_resolution=0.025,
                                z_voxels=16, mark_threshold=0, unknown_threshold=16, publish_voxel_map=False,
                                observation_sources='low_mark low_clear',
                                low_mark=dict(mark, max_obstacle_height=0.12), low_clear=dict(clear))
    m['depth_high_layer'] = dict(plugin='nav2_costmap_2d::ObstacleLayer', enabled=True,
                                 observation_sources='high_mark high_clear',
                                 high_mark=dict(mark, min_obstacle_height=0.12), high_clear=dict(clear))
    at = m['plugins'].index('depth_layer')
    m['plugins'][at:at + 1] = ['depth_low_layer', 'depth_high_layer']


def main(source, out, specs):
    base = yaml.safe_load(open(source))
    for spec in specs:
        name, value = spec.split('=')
        radius, _, kind = value.partition(':')
        c = copy.deepcopy(base)
        for key in ('local_costmap', 'global_costmap'):
            m = c[key][key]['ros__parameters']
            if float(radius) < m['robot_radius']:
                raise SystemExit('반경을 줄이는 변형은 만들지 않는다: %s' % spec)
            m['robot_radius'] = float(radius)
            if float(radius) > m['inflation_layer']['inflation_radius']:
                raise SystemExit('inflation_radius보다 큰 반경: %s' % spec)
            if kind == 'split':
                split(m)
        yaml.dump(c, open('%s/nav2_%s.yaml' % (out, name), 'w'), Dumper=Dumper, sort_keys=False)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3:])
