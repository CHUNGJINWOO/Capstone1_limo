#!/usr/bin/env python3
"""[Claude-05 12-01] run이 **그 run의 월드**에서 돌았고 모의 LiDAR가 그 형상과 맞는지 저장 스캔으로 확인한다(읽기만, ROS 없음).

[방법] cli_save/scan_before.yaml(저장 직전 /scan_slam)과 그때 참값 자세에서, LiDAR 높이(0.161 m) 단면에 광선을 쏜 예상 거리와
실측을 비교한다. 월드는 env.txt 기록으로 고른다(world_geom.run_world_path). 같은 월드를 보이는(visual) 형상과 충돌 형상 두 가지로
읽는다. 유효 광선 중 실측이 0.05 m 안인 비율을 낸다.
[판정] PASS = visual 일치 ≥ 75 % (계획 ①의 제안 기준; 지난 원본 월드의 형상 공통 광선 일치 81.3 %). 자료 없음은 DATA_INVALID.
[한계] 저장 시점 한 번의 스캔이다. 상자는 지난 방식대로 두 월드에 더한다.
사용(시험 폴더에서): python3 -s -B lidar_match.py <run 폴더> [...]   종료값: 모두 PASS면 0, 아니면 1."""
import copy
import math
import sys
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'tests/gazebo'))
import contact_judge as J  # noqa: E402
import map_eval as M  # noqa: E402
import run_data  # noqa: E402
import world_geom as W  # noqa: E402
from geom2d import box_segments  # noqa: E402

LIDAR_X, LIDAR_Z = 0.103, 0.161
PASS_FRACTION, NEAR_M = 0.75, 0.05
STILL_S = 5.0


def visual_world(path, repo):
    """load_world를 visual 요소로 읽는다(배치 코드는 같고 형상 태그만 다름)."""
    original = W._model_triangles

    def visuals(model, base, dirs, meshes):
        clone = copy.deepcopy(model)
        for link in clone.findall('link'):
            for col in link.findall('collision'):
                link.remove(col)
            for vis in link.findall('visual'):
                vis.tag = 'collision'
        return original(clone, base, dirs, meshes)

    W._model_triangles = visuals
    try:
        return W.load_world(path, repo)
    finally:
        W._model_triangles = original


def cast(segments, ox, oy, angles):
    """각 방향 광선이 처음 만나는 선분까지의 거리(없으면 inf)."""
    d = np.stack([np.cos(angles), np.sin(angles)], 1)
    a = segments[:, :2] - [ox, oy]
    e = segments[:, 2:] - segments[:, :2]
    cross = lambda u, v: u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]
    den = cross(d[:, None, :], e[None, :, :])
    ok = np.abs(den) > 1e-12
    safe = np.where(ok, den, 1)
    t = cross(a[None, :, :], e[None, :, :]) / safe
    s = cross(a[None, :, :], d[:, None, :]) / safe
    t = np.where(ok & (t > 0) & (s >= -1e-9) & (s <= 1 + 1e-9), t, np.inf)
    return t.min(1)


def load_scan(path):
    docs = [d for d in yaml.safe_load_all(Path(path).read_text()) if isinstance(d, dict) and 'ranges' in d]
    if not docs:
        raise ValueError('NO_RANGES')
    m = docs[0]
    ranges = np.array([float(str(v).replace('.inf', 'inf').replace('.nan', 'nan')) for v in m['ranges']], float)
    return ranges, float(m['angle_min']), float(m['angle_increment'])


def match(run, repo, cache):
    """{status: PASS|FAIL|DATA_INVALID, ...}"""
    run = Path(run)
    gt, why = J.read_gt(run / 'gt.csv')
    origin = W.run_origin(run)
    before = run / 'cli_save/before.json'
    if gt is None or origin is None or not before.is_file() or not (run / 'cli_save/scan_before.yaml').is_file():
        return {'status': 'DATA_INVALID', 'reason': why or ('NO_ORIGIN' if origin is None else 'NO_SAVED_SCAN')}
    try:
        path = W.run_world_path(run, repo)
        ranges, amin, ainc = load_scan(run / 'cli_save/scan_before.yaml')
    except (ValueError, KeyError, TypeError, OSError) as exc:
        return {'status': 'DATA_INVALID', 'reason': str(exc)[:200]}
    arr = np.array([r[:4] for r in gt])
    when = before.stat().st_mtime
    recent = arr[(arr[:, 0] >= when - STILL_S) & (arr[:, 0] <= when)]
    if not len(recent) or np.hypot(recent[:, 1] - recent[-1, 1], recent[:, 2] - recent[-1, 2]).max() > 0.02 \
            or np.abs(np.angle(np.exp(1j * (recent[:, 3] - recent[-1, 3])))).max() > 0.02:
        return {'status': 'DATA_INVALID', 'reason': 'MOVING_OR_NO_GT_AT_SAVE'}
    if path not in cache:
        cache[path] = {'visual': visual_world(path, repo), 'collision': W.load_world(path, repo)}
    x, y, yaw = M.gt_at(arr, when)
    angles = amin + ainc * np.arange(len(ranges)) + yaw
    ox, oy = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    # LiDAR 높이보다 낮은 상자(낮은 장애물 시험, 높이 0.08 m)는 스캔에 보이지 않으므로 예상 거리에 넣지 않는다. 높이를 모르면 넣는다.
    extra = [box_segments(b[0], b[1], half) for _, b, half, _, raw in run_data.boxes(run)[0]
             if not isinstance(raw.get('height_m'), (int, float)) or raw['height_m'] >= LIDAR_Z]
    valid = np.isfinite(ranges) & (ranges > 0.12) & (ranges < 9.9)
    if valid.sum() < 50:
        return {'status': 'DATA_INVALID', 'reason': 'FEW_BEAMS:%d' % valid.sum()}
    out = {'world': str(path), 'beams': int(valid.sum())}
    for kind in ('visual', 'collision'):
        segs = W.band_segments(cache[path][kind], origin, LIDAR_Z - 0.001, LIDAR_Z + 0.001)[0]
        want = cast(np.concatenate([segs] + extra), ox, oy, angles)
        out[kind] = round(float((np.abs(ranges[valid] - want[valid]) <= NEAR_M).mean()), 3)
    out['status'] = 'PASS' if out['visual'] >= PASS_FRACTION else 'FAIL'
    return out


def main(argv):
    if not argv:
        sys.exit(__doc__)
    repo = next(p for p in HERE.parents if (p / 'capstone_ws').is_dir())
    cache, bad = {}, 0
    for r in argv:
        res = match(r, repo, cache)
        bad += res['status'] != 'PASS'
        print(Path(r).name, res['status'], {k: v for k, v in res.items() if k != 'status'}, flush=True)
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
