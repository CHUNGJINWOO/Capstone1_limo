#!/usr/bin/env python3
"""[Claude-05 12-01] 모의 LiDAR가 가구의 **보이는(visual)** 형상을 보는지 **충돌(collision)** 형상을 보는지 저장 스캔으로 확인한다.
읽기만, ROS 없음.

[방법] 각 run의 cli_save/scan_before.yaml(저장 직전 /scan_slam)과 그때의 참값 자세에서, LiDAR 높이(0.161 m) 단면에 광선을 쏜
예상 거리를 visual 월드와 collision 월드 각각으로 계산한다. 두 예상이 0.15 m 넘게 다른 광선(구별 가능한 광선)만 세어, 실측 거리가
어느 쪽의 0.05 m 안에 있는지 본다. 대조: 두 예상이 같은 광선(0.02 m 이내)에서 실측이 맞는 비율(좌표·자세 전제 확인).
[좌표] LiDAR = base에서 앞으로 0.103 m, 스캔 각도 0 = 로봇 앞. 참값 시각 = before.json 파일 시각(그 5 s 앞까지 정지 2 cm 이내만).
사용(Q2v7 폴더에서): nice -n 10 python3 -s -B furniture_contact_1201/lidar_visual_check.py <새 출력.md>"""
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'harness_fix3_1201'))
sys.path.insert(0, str(HERE.parent / 'harness_fix3_1201/tests/gazebo'))
sys.path.insert(0, str(HERE.parent / 'reval_v85/candidate/central'))   # 저장 도구의 스캔 읽기를 그대로 쓴다
import contact_judge as J  # noqa: E402
import map_eval as M  # noqa: E402
import run_data  # noqa: E402
import world_geom as W  # noqa: E402
from geom2d import box_segments  # noqa: E402
from map_resume_verify_scan import load_scan  # noqa: E402

LIDAR_X, LIDAR_Z = 0.103, 0.161


def visual_world(world_path, repo):
    """load_world를 visual 요소로 바꿔 읽는다(같은 배치 코드, 형상 태그만 다름)."""
    original = W._model_triangles

    def visuals(model, base, dirs, meshes):
        import copy
        clone = copy.deepcopy(model)
        for link in clone.findall('link'):
            for col in link.findall('collision'):
                link.remove(col)
            for vis in link.findall('visual'):
                vis.tag = 'collision'
        return original(clone, base, dirs, meshes)

    W._model_triangles = visuals
    try:
        return W.load_world(world_path, repo)
    finally:
        W._model_triangles = original


def cast(segments, ox, oy, angles):
    """각 방향 광선이 처음 만나는 선분까지의 거리(없으면 inf)."""
    d = np.stack([np.cos(angles), np.sin(angles)], 1)                  # (R,2)
    a = segments[:, :2] - [ox, oy]
    e = segments[:, 2:] - segments[:, :2]
    cross = lambda u, v: u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]
    den = cross(d[:, None, :], e[None, :, :])
    ok = np.abs(den) > 1e-12
    t = np.where(ok, cross(a[None, :, :], e[None, :, :]) / np.where(ok, den, 1), np.inf)
    s = np.where(ok, cross(a[None, :, :], d[:, None, :]) / np.where(ok, den, 1), np.inf)
    t = np.where(ok & (t > 0) & (s >= -1e-9) & (s <= 1 + 1e-9), t, np.inf)
    return t.min(1)


def main():
    target = Path(sys.argv[1])
    if target.exists():
        sys.exit('덮어쓰지 않는다: %s' % target)
    repo = next(p for p in HERE.parents if (p / 'capstone_ws').is_dir())
    path = repo / 'experiments/office_limo_sim_20261113/office_limo.world'
    worlds = {'visual': visual_world(path, repo), 'collision': W.load_world(path, repo)}
    slices = {}
    total = dict(runs=0, split=0, visual=0, collision=0, neither=0, same=0, same_hit=0)
    skipped, per = [], []
    for run in sorted(p for p in Path('.').glob('*/runs/*') if (p / 'cli_save/scan_before.yaml').is_file()):
        gt, _ = J.read_gt(run / 'gt.csv')
        origin = W.run_origin(run)
        before = run / 'cli_save/before.json'
        if gt is None or origin is None or not before.is_file():
            skipped.append(str(run))
            continue
        arr = np.array([r[:4] for r in gt])
        when = before.stat().st_mtime
        recent = arr[(arr[:, 0] >= when - 5) & (arr[:, 0] <= when)]
        if not len(recent) or np.hypot(recent[:, 1] - recent[-1, 1], recent[:, 2] - recent[-1, 2]).max() > 0.02 \
                or np.abs(np.angle(np.exp(1j * (recent[:, 3] - recent[-1, 3])))).max() > 0.02:
            skipped.append(str(run))
            continue
        x, y, yaw = M.gt_at(arr, when)
        ranges, amin, ainc, _ = load_scan(run / 'cli_save/scan_before.yaml')
        angles = amin + ainc * np.arange(len(ranges)) + yaw
        ox, oy = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
        extra = [box_segments(b[0], b[1], half) for _, b, half, _, raw in run_data.boxes(run)[0]]
        want = {}
        for kind, world in worlds.items():
            if (kind, origin) not in slices:
                slices[(kind, origin)] = W.band_segments(world, origin, LIDAR_Z - 0.001, LIDAR_Z + 0.001)[0]
            want[kind] = cast(np.concatenate([slices[(kind, origin)]] + extra), ox, oy, angles)
        valid = np.isfinite(ranges) & (ranges > 0.12) & (ranges < 9.9)
        v, c = want['visual'], want['collision']
        both = valid & np.isfinite(v) & np.isfinite(c)
        split = valid & (np.abs(np.where(np.isfinite(v), v, 20) - np.where(np.isfinite(c), c, 20)) > 0.15)
        same = both & (np.abs(v - c) <= 0.02)
        hv = split & (np.abs(ranges - v) <= 0.05)
        hc = split & (np.abs(ranges - c) <= 0.05)
        row = dict(split=int(split.sum()), visual=int(hv.sum()), collision=int(hc.sum()), neither=int((split & ~hv & ~hc).sum()),
                   same=int(same.sum()), same_hit=int((same & (np.abs(ranges - v) <= 0.05)).sum()))
        total['runs'] += 1
        for k, n in row.items():
            total[k] += n
        per.append((str(run), row))
    pct = lambda a, b: '%.1f %%' % (100 * a / b) if b else '-'
    lines = ['# 모의 LiDAR가 보는 형상 확인 (저장 스캔, Claude-05, 12-01, sim, 읽기만)', '',
             '- run %d개(제외 %d개: 참값·자세 파일 없음 또는 저장 직전 이동)' % (total['runs'], len(skipped)),
             '- 대조(두 형상의 예상이 같은 광선 %d개): 실측이 0.05 m 안 %s' % (total['same'], pct(total['same_hit'], total['same'])),
             '- **구별 가능한 광선 %d개: visual과 맞음 %d(%s), collision과 맞음 %d(%s), 둘 다 아님 %d(%s)**' % (
                 total['split'], total['visual'], pct(total['visual'], total['split']), total['collision'],
                 pct(total['collision'], total['split']), total['neither'], pct(total['neither'], total['split'])),
             '- visual 월드에서 읽지 못한 것: %s' % (worlds['visual']['excluded']), '',
             '| run | 구별 광선 | visual | collision | 둘 다 아님 |', '|---|---|---|---|---|']
    lines += ['| %s | %d | %d | %d | %d |' % (r, w['split'], w['visual'], w['collision'], w['neither']) for r, w in per]
    target.write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines[:7]))


if __name__ == '__main__':
    main()
