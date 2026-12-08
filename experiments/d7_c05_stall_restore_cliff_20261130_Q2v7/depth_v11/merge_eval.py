#!/usr/bin/env python3
"""[Claude-05] 상자 실행의 통합 지도 병합과 상자 반영 칸 수(원본은 읽기만). 사용: python3 -s -B merge_eval.py runs/<id> [...]"""
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent / 'candidate/central'))
import depth_map_core as core  # noqa: E402

for run in map(Path, sys.argv[1:]):
    out = run / 'depth_merge'
    if not (out / 'merged').exists():
        p = subprocess.run([sys.executable, '-s', '-B', str(Path(__file__).resolve().parent / 'candidate/central/depth_map_tool.py'), 'merge',
                            '--obs', str(run / 'depth_obs/depth_obs.json'), '--map', str(run / 'maps/d5_final_map.yaml'), '--out', str(out), '--site', 'sim'],
                           capture_output=True, text=True)
        if p.returncode:
            print(run.name, 'MERGE_FAILED', p.stderr.strip()[-200:])
            continue
    meta = yaml.safe_load((run / 'maps/d5_final_map.yaml').read_text())
    prov = json.loads((out / 'merged/d5_final_map_dm/provenance.json').read_text())
    a = core.read_pgm((run / 'maps/d5_final_map.pgm').read_bytes())
    b = core.read_pgm((out / 'merged/d5_final_map_dm/map.pgm').read_bytes())
    ox, oy, res = meta['origin'][0], meta['origin'][1], meta['resolution']
    xs = ox + (np.arange(a.shape[1]) + .5) * res
    ys = oy + (a.shape[0] - 1 - np.arange(a.shape[0]) + .5) * res
    boxes = json.loads((run / 'obstacle.json').read_text())['boxes'] if (run / 'obstacle.json').is_file() else []
    cov = []
    for bx in boxes:
        sel = (np.abs(ys - bx['xy'][1]) <= .2)[:, None] & (np.abs(xs - bx['xy'][0]) <= .2)[None, :]
        cov.append((bx['n'], 'added=%d lidar_occ=%d' % (int((sel & (a != b)).sum()), int((sel & (a == 0)).sum()))))
    print(run.name, 'added', prov['added_cells'], 'changes_other_than_occupied', int(((a != b) & (b != 0)).sum()),
          'max_slam_step_m', prov['observations']['stats']['map_to_odom_max_step_m'], 'boxes', cov, 'rejected',
          {k: prov['counts'][k] for k in ('few_hits', 'short_span', 'seen_through_later', 'next_to_occupied')})
