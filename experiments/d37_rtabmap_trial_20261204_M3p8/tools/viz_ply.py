#!/usr/bin/env python3
"""PLY 점군(과 점유격자)을 그림 한 장으로. 사용: viz_ply.py <cloud.ply> <새 png> [grid.pgm]   (local_data/pkg_1204/evo_venv 의 python)"""
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def load(path):
    raw = open(path, 'rb').read()
    end = raw.index(b'end_header\n') + 11
    head = raw[:end].decode().split('\n')
    n = int(next(l.split()[2] for l in head if l.startswith('element vertex')))
    kinds = {'float': '<f4', 'uchar': 'u1', 'double': '<f8', 'int': '<i4'}
    props = []
    for l in head[head.index(next(x for x in head if x.startswith('element vertex'))) + 1:]:
        if not l.startswith('property'):
            break
        _, k, name = l.split()
        props.append((name, kinds[k]))
    if 'format binary_little_endian 1.0' not in head:
        raise SystemExit('binary PLY 만 읽는다')
    return np.frombuffer(raw, np.dtype(props), n, end)


a = load(sys.argv[1])
if not len(a):
    raise SystemExit('FAIL 점 0개')
rgb = np.c_[a['red'], a['green'], a['blue']] / 255
grid = len(sys.argv) > 3
fig = plt.figure(figsize=(18 if grid else 13, 6))
cols = 3 if grid else 2
ax = fig.add_subplot(1, cols, 1, projection='3d')
ax.scatter(a['x'], a['y'], a['z'], c=rgb, s=1)
ax.view_init(18, 190)
ax.set_title('3D cloud (%d points)' % len(a))
ax.set_box_aspect((np.ptp(a['x']) + .1, np.ptp(a['y']) + .1, np.ptp(a['z']) + .1))
ax = fig.add_subplot(1, cols, 2)
ax.scatter(a['x'], a['y'], c=rgb, s=1)
ax.set_aspect('equal')
ax.set_title('top view (map frame, m)')
if grid:
    ax = fig.add_subplot(1, cols, 3)
    ax.imshow(plt.imread(sys.argv[3]), cmap='gray')
    ax.set_title('occupancy grid (5 cm/px)')
fig.tight_layout()
fig.savefig(sys.argv[2], dpi=110)
print('PNG', sys.argv[2], len(a))
