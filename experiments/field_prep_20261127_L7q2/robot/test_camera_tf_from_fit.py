#!/usr/bin/env python3
"""camera_tf_from_fit.py 의 거부·출력 시험(합성 JSON)."""
import json, subprocess, sys, tempfile
from pathlib import Path
T = Path(__file__).with_name('camera_tf_from_fit.py'); d = Path(tempfile.mkdtemp()); R = []
base = {'points_roi': 5000, 'inliers': 4500, 'inlier_ratio': 0.9, 'rms_m': 0.003, 'camera_height_m': 0.19, 'pitch_deg': 5.97, 'roll_deg': -0.42, 'depth_scale_applied': 1.0, 'warning': None}


def run(name, fits, flag=True, want=0, contains=None):
    files = []
    for i, f in enumerate(fits):
        p = d / f'case{len(R)}_{i}.json'; p.write_text(json.dumps(f)); files.append(str(p))
    r = subprocess.run([sys.executable, str(T), *files, *(['--plane-is-wheel-ground'] if flag else [])], capture_output=True, text=True)
    ok = r.returncode == want and (contains is None or contains in r.stdout); R.append(ok)
    print(('PASS ' if ok else 'FAIL ') + name + ('' if ok else f' rc={r.returncode} {r.stdout[-300:]}'))


run('11/13 값 → 후보 출력', [base], contains='camera_z:=0.190 camera_pitch:=0.1042 camera_roll:=-0.0073')
run('접지면 미확인 거부', [base], flag=False, want=2)
run('inlier 낮음 거부', [dict(base, inlier_ratio=0.4)], want=2)
run('RMS 큼 거부', [dict(base, rms_m=0.02)], want=2)
run('높이 범위 밖 거부(케이스 아래 바닥)', [dict(base, camera_height_m=0.55)], want=2)
run('피치 범위 밖 거부', [dict(base, pitch_deg=25.0)], want=2)
run('벽 평면 경고 거부', [dict(base, warning='중력 y 성분이 작음')], want=2)
run('적합 실패 거부', [{'error': '유효 점 부족'}], want=2)
run('두 측정 불일치 거부', [base, dict(base, pitch_deg=4.8)], want=2)
run('두 측정 일치 → 평균', [base, dict(base, pitch_deg=5.67)], contains='camera_pitch:=0.1016')
print(f'{sum(R)}/{len(R)} PASS'); sys.exit(0 if all(R) else 1)
