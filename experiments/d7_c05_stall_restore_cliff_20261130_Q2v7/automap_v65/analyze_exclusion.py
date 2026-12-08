#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 자동 맵핑 실행 기록에서 탐색기의 frontier 제외와 지도 완성도 영향을 요약한다(ROS 없음, 읽기만).

[지표]
  known_area_m2     최종 지도의 알려진 면적 [m²]
  outcomes          frontier 목표의 게이트 판정 개수
  end               맵핑이 끝난 이유(EXHAUSTED = 남은 후보가 모두 제외, TIME = 시간 종료, NO_ACTIVITY = 활동 없음)
  final frontier    끝났을 때 남은 frontier 중 제외(빨강)·후보(파랑)의 칸 수
  reachable_excluded 제외된 위치 근처(0.5 m 안)에 로봇 반경(0.18 m)만큼 비어 있는 자유 칸이 있는 것의 수.
                     **경험적 추정**이다(게이트 판정을 다시 돌린 것이 아니다).
  explorer          탐색기 로그의 FRONTIER_* 줄(시제품만 위치·이유를 남긴다)
사용: python3 -I analyze_exclusion.py <실행 폴더>...
"""
import json
import math
import re
import sys
from collections import Counter
from pathlib import Path

import numpy as np


def reachable(c, res, ox, oy, x, y, reach=0.5, radius=0.18):
    h, w = c.shape
    r = int(math.ceil(radius / res))
    yy, xx = np.mgrid[-r:r + 1, -r:r + 1]
    disk = (xx ** 2 + yy ** 2) * res * res <= radius ** 2
    n = int(reach / res)
    ci, cj = int((x - ox) / res), int((y - oy) / res)
    for j in range(max(r, cj - n), min(h - r, cj + n + 1)):
        for i in range(max(r, ci - n), min(w - r, ci + n + 1)):
            if math.hypot((i - ci) * res, (j - cj) * res) > reach:
                continue
            win = c[j - r:j + r + 1, i - r:i + r + 1][disk]
            if ((win >= 0) & (win <= 25)).all():
                return True
    return False


def one(run: Path):
    s = json.loads((run / 'automap_summary.json').read_text())
    z = np.load(run / 'map_final.npz')
    c, res, (ox, oy) = z['data'], float(z['res']), z['origin']
    log = ''
    for name in ('central_automap.log', 'central.log'):
        if (run / name).is_file():
            log = (run / name).read_text(errors='replace')
    lines = [re.sub(r'^.*\[explore_node\]: ', '', l) for l in log.splitlines() if '[explore_node]' in l and 'FRONTIER_' in l]
    ex = s.get('frontier_exclusion') or {}
    positions = ex.get('ever_excluded_positions') or []
    final = ex.get('final_frontiers') or []
    exhausted = any('FRONTIER_CANDIDATES_EXHAUSTED' in l for l in lines)
    return {'run': run.name, 'known_area_m2': s['known_area_m2'], 'free_m2': round(s['free_cells'] * res * res, 1),
            'mapping_s': s['mapping_seconds'], 'travel_m': s['gt_distance_m'], 'succeeded': s['frontier_succeeded'],
            'outcomes': s['frontier_outcomes'], 'end': 'EXHAUSTED' if exhausted else s['end_reason'],
            'operator_resets': len(s.get('local_resets') or []),
            'ever_excluded': len(positions),
            'final_excluded': {'frontiers': sum(f['excluded'] for f in final), 'cells': ex.get('final_excluded_cells')},
            'final_candidates': {'frontiers': sum(not f['excluded'] for f in final), 'cells': ex.get('final_candidate_cells')},
            'reachable_excluded': sum(reachable(c, res, ox, oy, f['xy'][0], f['xy'][1]) for f in final if f['excluded']),
            'explorer': dict(Counter(l.split()[0].rstrip(':') for l in lines))}


if __name__ == '__main__':
    for p in sys.argv[1:]:
        try:
            print(json.dumps(one(Path(p)), ensure_ascii=False))
        except (OSError, KeyError, ValueError) as exc:
            print(json.dumps({'run': Path(p).name, 'error': '%s: %s' % (type(exc).__name__, exc)}))
