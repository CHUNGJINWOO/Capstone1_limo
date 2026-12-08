#!/usr/bin/env python3
"""센서 외부 파라미터(base→카메라) 오차의 영향: 합성 방+상자 장면, 정답 있음. 사용: extrinsic.py <새 이름>
학습 메모
  * 실제 카메라가 가정과 δ 만큼 다르면, base 좌표로 바꾼 점군 전체가 카메라 원점을 중심으로 δ 만큼 틀어진다.
  * map=ok     : 지도는 바른 외부 파라미터로 만들었고 지금 장면만 틀림.
  * map=same   : 지도도 같은 틀린 값으로 만듦(맵핑과 위치 추정에 같은 보정값을 쓴 경우).
  * 오차는 로봇 자세(x, y, yaw)가 참값과 얼마나 다른지로 본다. 3자유도는 roll/pitch/높이를 흡수할 수 없다.
"""
import json
import math
import subprocess
import sys

import numpy as np

sys.dont_write_bytecode = True
import reg3d as R  # noqa: E402

CAM = np.array([0.084, 0.0, 0.19])
CASES = [('none', {}), ('pitch_0.5deg', dict(pitch=.5)), ('pitch_1deg', dict(pitch=1)), ('pitch_2deg', dict(pitch=2)), ('roll_2deg', dict(roll=2)),
         ('height_3cm', dict(z=.03)), ('yaw_1deg', dict(yaw=1)), ('yaw_2deg', dict(yaw=2)), ('x_3cm', dict(x=.03)), ('y_3cm', dict(y=.03))]
METHODS = ('own_p2plane3', 'own_p2plane6', 'pcl_p2plane')


def error_tf(p):
    rot = R.T2d(0, 0, math.radians(p.get('yaw', 0)), 0, math.radians(p.get('roll', 0)), math.radians(p.get('pitch', 0)))
    a, b = np.eye(4), np.eye(4)
    a[:3, 3] = CAM + [p.get('x', 0), p.get('y', 0), p.get('z', 0)]
    b[:3, 3] = -CAM
    return a @ rot @ b


def bend(cloud, E):
    out = cloud.copy()
    out[:, :3] = R.apply(E, cloud[:, :3])
    return out


def main():
    name = sys.argv[1]
    priv, out = R.PRIVBASE / f'icp3d_{name}', R.H / 'runs' / f'{name}.json'
    if priv.exists() or out.exists():
        raise SystemExit('이미 있음')
    priv.mkdir(parents=True)
    boxes = R.scene('room_boxes')
    rng = np.random.default_rng(3)
    raw = []
    for x in (-0.6, -0.2, 0.2, 0.6):
        for yaw in (-0.35, 0.35):
            T = R.T2d(x, rng.uniform(-0.2, 0.2), yaw)
            raw.append((T, R.render(boxes, T, rng)))
    scenes = []
    for k in range(12):
        r = np.random.default_rng(100 + k)
        gt = R.T2d(r.uniform(-0.3, 0.3), r.uniform(-0.2, 0.2), r.uniform(-0.25, 0.25))
        src = R.render(boxes, gt, r)
        th = r.uniform(-math.pi, math.pi)
        init = R.T2d(gt[0, 3] + .1 * math.cos(th), gt[1, 3] + .1 * math.sin(th), math.atan2(gt[1, 0], gt[0, 0]) + math.radians(5) * r.choice([-1, 1]))
        scenes.append((gt, src, init))
    rows, lines, truth = [], [], {}
    for mapmode in ('ok', 'same'):
        for case, p in CASES:
            E = error_tf(p)
            views = []
            for T, c in raw:
                w = bend(c, E) if mapmode == 'same' else c.copy()
                w[:, :3] = R.apply(T, w[:, :3])
                views.append(w)
            tgt = R.voxel(np.vstack(views), 0.05)
            for k, (gt, src, init) in enumerate(scenes):
                s = bend(src, E)
                key = f'{mapmode}.{case}.{k}'
                fs, ft = priv / f'{key}.src.bin', priv / f'{mapmode}.{case}.tgt.bin'
                s.astype(np.float32).tofile(fs)
                if k == 0:
                    tgt.astype(np.float32).tofile(ft)
                lines.append(' '.join([key, str(fs), str(ft)] + ['%.8f' % v for v in init.ravel()]))
                truth[key] = gt
                for m in METHODS[:2]:
                    ok, ms, T, lam = R.own(m, s, tgt, init)
                    rows.append((mapmode, case, m, T, gt))
    (priv / 'list.txt').write_text('\n'.join(lines) + '\n')
    p = subprocess.run([str(R.EXE), str(priv / 'list.txt')], capture_output=True, text=True, timeout=900, env={'ONLY': 'pcl_p2plane'})
    for line in p.stdout.splitlines():
        a = line.split()
        if len(a) == 20 and a[1] == 'pcl_p2plane':
            mapmode, rest = a[0].split('.', 1)
            rows.append((mapmode, rest.rsplit('.', 1)[0], a[1], np.array(a[4:], float).reshape(4, 4), truth[a[0]]))
    summary = []
    for mapmode in ('ok', 'same'):
        for case, _ in CASES:
            for m in METHODS:
                v = [(T, gt) for mm, c, mt, T, gt in rows if (mm, c, mt) == (mapmode, case, m)]
                if not v:
                    continue
                xy = [math.hypot(T[0, 3] - g[0, 3], T[1, 3] - g[1, 3]) for T, g in v]
                yaw = [abs(math.degrees(math.remainder(math.atan2(T[1, 0], T[0, 0]) - math.atan2(g[1, 0], g[0, 0]), 2 * math.pi))) for T, g in v]
                summary.append(dict(map=mapmode, case=case, method=m, n=len(v), xy_m_p50=round(float(np.median(xy)), 4), yaw_deg_p50=round(float(np.median(yaw)), 2),
                                    pose_ok=round(float(np.mean([a < .05 and b < 2 for a, b in zip(xy, yaw)])), 3)))
    with open(out, 'x') as f:
        json.dump(dict(pcl_rc=p.returncode, success='xy<0.05 m and yaw<2 deg', summary=summary), f, indent=0)
    for s in summary:
        print(s['map'], s['case'], s['method'], s['n'], 'xy', s['xy_m_p50'], 'yaw', s['yaw_deg_p50'], 'ok', s['pose_ok'])


if __name__ == '__main__':
    main()
