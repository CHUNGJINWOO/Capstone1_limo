#!/usr/bin/env python3
"""[Claude-05 12-01] 참값 높이·기울기(gt3d.csv)로 로봇이 올라타거나 넘어졌는지 확인한다(읽기만, sim).

[입력] gt3d.csv: 벽시각 t, x, y, z [m], 쿼터니언 qx, qy, qz, qw — edge_observer가 /ground_truth/world_odom에서 기록.
[판정] 기준 높이 = 첫 1 s(자리 잡기 뒤)의 z 중앙값. FAIL = |roll| 또는 |pitch| > 10° 또는 z가 기준에서 0.03 m 넘게 벗어남(계획 ②의 제안
기준). 파일 없음·깨진 줄·표본 부족·gt.csv보다 먼저 끝남·0.5 s 넘는 공백은 DATA_INVALID(통과 아님).
[한계] 낮은 받침(높이 수 cm 아래)에 살짝 걸린 것은 문턱보다 작을 수 있다.
사용: python3 -s -B tilt_check.py <run 폴더> [...]   종료값: 모두 CLEAR면 0, 아니면 1."""
import math
import sys
from pathlib import Path

import numpy as np

TILT_DEG, DZ_M, SETTLE_S, MAX_GAP_S, MIN_SAMPLES = 10.0, 0.03, 1.0, 0.5, 50


def _read(path, columns):
    lines = path.read_text(errors='replace').split('\n')[:-1]           # 마지막 미완성 줄은 버린다
    rows = [[float(v) for v in l.split(',')] for l in lines]
    if any(len(r) != columns for r in rows):
        raise ValueError('SHORT_OR_LONG_LINE')
    a = np.array(rows, float)
    if len(a) and not np.isfinite(a).all():
        raise ValueError('NOT_FINITE')
    return a


def check(run):
    run = Path(run)
    try:
        a = _read(run / 'gt3d.csv', 8)
    except (OSError, ValueError) as exc:
        return {'status': 'DATA_INVALID', 'reason': str(exc)[:80]}
    if len(a) < MIN_SAMPLES:
        return {'status': 'DATA_INVALID', 'reason': 'FEW_SAMPLES:%d' % len(a)}
    t, z, qx, qy, qz, qw = a[:, 0], a[:, 3], a[:, 4], a[:, 5], a[:, 6], a[:, 7]
    if np.abs(qx * qx + qy * qy + qz * qz + qw * qw - 1).max() > 0.01:
        return {'status': 'DATA_INVALID', 'reason': 'BAD_QUATERNION'}
    # 시작 직후의 기록 공백(약 1 s, 정지 중)은 settle 구간 뒤부터 본다.
    body = t >= t[0] + SETTLE_S + MAX_GAP_S
    dt = np.diff(t[body])
    if body.sum() < MIN_SAMPLES or (np.diff(t) < 0).any() or (len(dt) and dt.max() > MAX_GAP_S):
        return {'status': 'DATA_INVALID', 'reason': 'GAP_OR_TIME'}
    try:
        planar = _read(run / 'gt.csv', 6)
    except (OSError, ValueError):
        return {'status': 'DATA_INVALID', 'reason': 'NO_GT_TO_COMPARE'}
    if not len(planar) or planar[-1, 0] - t[-1] > MAX_GAP_S:
        return {'status': 'DATA_INVALID', 'reason': 'ENDS_BEFORE_GT'}
    roll = np.degrees(np.arctan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx * qx + qy * qy)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (qw * qy - qz * qx), -1, 1)))
    first = (t >= t[0] + SETTLE_S) & (t <= t[0] + 2 * SETTLE_S + MAX_GAP_S)
    base = float(np.median(z[first] if first.any() else z[:MIN_SAMPLES]))
    out = {'max_abs_roll_deg': round(float(np.abs(roll[body]).max()), 2), 'max_abs_pitch_deg': round(float(np.abs(pitch[body]).max()), 2),
           'base_z_m': round(base, 4), 'max_dz_m': round(float(np.abs(z[body] - base).max()), 4), 'samples': int(body.sum())}
    bad = out['max_abs_roll_deg'] > TILT_DEG or out['max_abs_pitch_deg'] > TILT_DEG or out['max_dz_m'] > DZ_M
    return dict(out, status='FAIL' if bad else 'CLEAR')


def main(argv):
    if not argv:
        sys.exit(__doc__)
    results = [(Path(r).name, check(r)) for r in argv]
    for name, res in results:
        print(name, res['status'], {k: v for k, v in res.items() if k != 'status'})
    return 0 if all(r['status'] == 'CLEAR' for _, r in results) else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
