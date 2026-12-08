"""[d48] Phase 8: 준비된 학습·검증 폴더의 정답(8점) 행동 분포를 센다(읽기 전용, CPU).

행 분류(위에서부터 먼저 맞는 것):
  stop      8점이 모두 0.05 m 이내이고 |yaw|<7°  (공식 recipe 의 '정지' 정답 = 전부 0)
  inplace_L/R  8점째 이동 0.10 m 미만이고 |끝 yaw|≥10°
  short     8점째 이동 0.30 m 미만(그 밖)
  straight / left / right  끝점 방위 |b|≤15° 이고 |끝 yaw|≤20° → straight, 아니면 b(없으면 yaw) 부호
부가: first_turn(첫 점이 제자리 회전: 이동<0.05 m, |yaw|≥7°), ends_halted(7·8점이 같음), s_curve(중간 최대 횡이동 방향 ≠ 끝 방향).
사용: /usr/bin/python3 -s -B label_stats.py
"""
import json
import math
from collections import Counter
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2] / 'local_data/d45_alpamayo_T3k1'
SETS = {'tartan_train': 'prepared/train', 'tartan_val': 'prepared/val', 'tartan_test': 'prepared/test',
        'gazebo_train': 'prepared/gz_train', 'gazebo_val': 'prepared/gz_val',
        'limo_uvc_train': 'limo1205_v2/prepared/train_uvc', 'limo_rgbd_train': 'limo1205_v2/prepared/train_rgbd',
        'limo_manual_train': 'limo1205_v2/prepared/train_manual', 'limo_uvc_val': 'limo1205_v2/prepared/val_uvc',
        'limo_manual_val': 'limo1205_v2/prepared/val_manual'}


def classify(w):
    d = np.hypot(w[:, 0], w[:, 1])
    yaw = np.degrees(w[:, 2])
    if d.max() <= 0.05 and np.abs(yaw).max() < 7:
        return 'stop'
    if d[-1] < 0.10 and abs(yaw[-1]) >= 10:
        return 'inplace_L' if yaw[-1] > 0 else 'inplace_R'
    if d[-1] < 0.30:
        return 'short'
    b = math.degrees(math.atan2(w[-1, 1], w[-1, 0]))
    if abs(b) <= 15 and abs(yaw[-1]) <= 20:
        return 'straight'
    return 'left' if (b if abs(b) > 15 else yaw[-1]) > 0 else 'right'


def main():
    out = {}
    for name, rel in SETS.items():
        folder = ROOT / rel
        eps = [json.loads(x) for x in (folder / 'episodes.jsonl').read_text().splitlines()]
        w = np.load(folder / 'waypoints.npy')
        kinds, extra = Counter(), Counter()
        steps = []
        for r in w:
            kinds[classify(r)] += 1
            extra['first_turn_in_place'] += math.hypot(*r[0, :2]) < 0.05 and abs(math.degrees(r[0, 2])) >= 7
            extra['ends_halted'] += math.dist(r[-1, :2], r[-2, :2]) < 0.005 and abs(r[-1, 2] - r[-2, 2]) < 0.01
            lat = r[:, 1]
            peak = lat[np.argmax(np.abs(lat))]
            extra['s_curve'] += abs(peak) > 0.15 and (abs(lat[-1]) < 0.05 or np.sign(lat[-1]) != np.sign(peak))
            pts = np.vstack([[0, 0], r[:, :2]])
            steps += list(np.hypot(*np.diff(pts, axis=0).T))
        moving = [s for s in steps if s >= 0.02]
        rows = len(w)
        out[name] = {'episodes': len(eps), 'rows': rows, 'goals': Counter(e['goal'] for e in eps),
                     'rows_per_episode': Counter(e['rows'] for e in eps), 'label_class': kinds, **extra,
                     'step_moving_median_m': round(float(np.median(moving)), 3),
                     'step_turn_only_share': round(1 - len(moving) / len(steps), 3),
                     'end_dist_median_m': round(float(np.median(np.hypot(w[:, -1, 0], w[:, -1, 1]))), 3)}
        print(name, rows, dict(kinds), {k: int(v) for k, v in extra.items()}, out[name]['step_moving_median_m'], out[name]['end_dist_median_m'])
    (Path(__file__).parent / 'runs/label_stats.json').write_text(json.dumps(out, indent=1, default=int))


main()
