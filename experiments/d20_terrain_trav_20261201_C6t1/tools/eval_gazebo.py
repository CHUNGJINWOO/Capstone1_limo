#!/usr/bin/env python3
"""Gazebo 캡처(runs/<run_id>/cap/*.npz) 평가. 사용: python3 -B tools/eval_gazebo.py <run_id>

중력은 캡처한 IMU를 GravityEstimator에 넣어 구한다(IMU가 값을 주지 않으면 그 장면은 IMU 없음으로 평가하고 표시).
보정 추정(calibrate)도 같은 프레임에 적용한다(8장이라 min_frames를 8로 낮춘 참고값).
정답은 SDF를 만든 같은 상자 목록. 장착값은 SDF의 참값(높이 0.185, pitch 0.04)을 그대로 쓴다 → 보정 오차 영향은 합성 시험 몫.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import analyze as A                           # noqa: E402
import calibrate as C                         # noqa: E402
import geometry as G                          # noqa: E402
import gz_scenes as Z                         # noqa: E402
from run_synth import draw, ground_truth, metrics          # noqa: E402
import synth                                  # noqa: E402


def main():
    run = ROOT / 'runs' / sys.argv[1]
    intr = dict(width=640, height=400, fx=320 / math.tan(Z.HFOV / 2), fy=320 / math.tan(Z.HFOV / 2), cx=320.0, cy=200.0)
    cam = G.Camera(rotation=G.optical_to_base(Z.PITCH), translation=np.array([Z.CAM_X, 0.0, Z.H]), **intr)
    out = run / (sys.argv[2] if len(sys.argv) > 2 else 'eval')        # 실패한 평가 폴더는 두고 새 이름을 쓴다
    out.mkdir(exist_ok=False)
    p = A.Params()
    res = {}
    for name, sc in Z.scenes().items():
        f = run / 'cap' / (name + '.npz')
        if not f.exists():
            res[name] = {'captured': False}
            continue
        z = np.load(f)
        depth, imu = z['depth'], z['imu']
        est = G.GravityEstimator(max_gap_s=0.2)
        up = None
        for row in imu:
            u = est.update(row[0], row[1:4], row[4:7])
            up = u if u is not None else up
        fz = Z.height_fn(sc['boxes'])
        fs = Z.height_fn(sc['safe'])
        r_wb, p0 = synth.frame_on_terrain(fs if sc['kind'] != 'NONE' else fz) if not sc.get('rig_roll') and not sc.get('rig_pitch') else (
            G.rot_y(sc.get('rig_pitch', 0.0)) @ G.rot_x(sc.get('rig_roll', 0.0)), np.zeros(3))
        up_true = r_wb.T @ np.array([0.0, 0.0, 1.0])
        scx = dict(sc, f=fz, safe=fs, slope=sc.get('slope'))
        d = depth[-1].astype(float)
        d = np.where(np.isfinite(d), d, np.nan)
        r = A.analyze(d, cam, p, up=up)
        hz = ground_truth(scx, (r_wb, p0), p)
        m = metrics(r, hz, scx, p)
        m.update(captured=True, expected_shape=sc['kind'], summary=r['summary'], frames=len(depth),
                 depth_valid_fraction=round(float(np.isfinite(depth).mean()), 3),
                 imu_up=None if up is None else [round(float(v), 4) for v in up],
                 imu_up_error_deg=None if up is None else round(math.degrees(math.acos(max(-1, min(1, float(up @ up_true))))), 3))
        states, shapes, fsafe = [], [], []
        for k in range(len(depth)):
            dk = np.where(np.isfinite(depth[k]), depth[k], np.nan).astype(float)
            rk = A.analyze(dk, cam, p, up=up)
            states.append(rk['summary']['state'])
            shapes.append(rk['summary'].get('shape'))
            fsafe.append(metrics(rk, hz, scx, p)['false_safe_cells'])
        m.update(states=sorted(set(states)), shapes=sorted(set(map(str, shapes))), false_safe_cells_max_over_frames=int(max(fsafe)))
        cp = C.CalParams(min_frames=8)
        frames = [C.estimate_frame(np.where(np.isfinite(x), x, np.nan).astype(float), {k: intr[k] for k in ('fx', 'fy', 'cx', 'cy')}, cp)
                  for x in depth]
        cal = C.combine(frames, cp, nominal={'height': 0.19, 'pitch': Z.PITCH, 'roll': 0.0, 'verified': True}, gravity_up=up)
        m['calibration'] = {'status': cal['status'], 'estimate': cal.get('estimate'), 'flags': cal['flags'],
                            'frame_reasons': cal['frame_reasons']}
        res[name] = m
        draw(r, hz, p, name, out / (name + '.png'))
    (out / 'results.json').write_text(json.dumps(res, indent=1, default=str))
    lines = ['scene fs_cells fs_max detect safe_free false_alarm | state shape first_hazard gt | slope long,cross | imu_err | cal']
    for name, m in res.items():
        if not m.get('captured'):
            lines.append(name + ' NOT_CAPTURED')
            continue
        s = m['summary']
        lines.append('%s %s %s %s %s %s | %s %s %s %s | %s,%s | %s | %s %s' % (
            name, m['false_safe_cells'], m['false_safe_cells_max_over_frames'], m['detect'], m['safe_free'], m['false_alarm'], s['state'],
            s.get('shape'), s.get('first_hazard_x_m'), m['gt_first_hazard_x'], m.get('slope_long_median_deg'), m.get('slope_cross_median_deg'),
            m['imu_up_error_deg'], m['calibration']['status'],
            None if not m['calibration']['estimate'] else (m['calibration']['estimate']['height_m'], m['calibration']['estimate']['pitch_down_deg'])))
    (out / 'results.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
