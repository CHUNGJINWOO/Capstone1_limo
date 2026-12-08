#!/usr/bin/env python3
"""[Claude-05] grids_*.npz에 게이트의 접근 지점 규칙(goal_gate_core, 수정 없음)을 적용해 어느 조건이 막는지 센다(읽기만).
사용: python3 -s -B analyze_grids.py runs/<id> [...]"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent / 'candidate/gate'))
import goal_gate_core as g  # noqa: E402

P = g.Policy()


def grid(z, name):
    res, ox, oy = z[name + '_info']
    return g.Grid(resolution=float(res), origin_x=float(ox), origin_y=float(oy), data=z[name])


for run in map(Path, sys.argv[1:]):
    first = [json.loads(l) for l in open(run / 'frontiers.jsonl')]
    for f in sorted(run.glob('grids_*.npz')):
        z = np.load(f)
        if 'global' not in z or 'map' not in z:
            print(run.name, f.stem, 'NO_GRIDS', list(z.files))
            continue
        m, c = z['map'], z['global']
        gm, gc = grid(z, 'map'), grid(z, 'global')
        near = lambda a, info: a[(lambda r, ox, oy: slice(max(int((-1.0 - oy) / r), 0), int((1.0 - oy) / r)))(*info),
                                 (lambda r, ox, oy: slice(max(int((-1.0 - ox) / r), 0), int((1.0 - ox) / r)))(*info)]
        nc = near(c, z['global_info'])
        out = {'run': run.name, 'grids': f.stem, 'map_shape': m.shape, 'global_shape': c.shape,
               'global': {'unknown': int((c < 0).sum()), 'free0': int((c == 0).sum()), 'ge99': int((c >= 99).sum()), 'lethal': int((c == 100).sum())},
               'near1m': {'unknown': int((nc < 0).sum()), 'ge99': int((nc >= 99).sum()), 'lethal': int((nc == 100).sum())}}
        pose = tuple(z['pose'])
        ok, reasons = [], {}
        for r in range(gm.data.shape[0]):
            for col in range(gm.data.shape[1]):
                if not 0 <= int(gm.data[r, col]) < P.occupied_threshold:
                    continue
                x, y = gm.center(r, col)
                why = g.check_point(x, y, gm, gc, P)
                if why is None:
                    ok.append((x, y))
                else:
                    reasons[why] = reasons.get(why, 0) + 1
        out['approach_ok_cells'] = len(ok)
        out['free_cell_reject_reasons'] = reasons
        t = z['pose']
        fr = first[0]['frontiers']
        out['first_frontiers_ge6'] = len(fr)
        out['frontiers_with_approach'] = [x['xy'] for x in fr if g.frontier_approach(x['xy'][0], x['xy'][1], gm, gc, pose, P)]
        print(json.dumps(out, ensure_ascii=False))
