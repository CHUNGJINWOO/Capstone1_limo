#!/usr/bin/env python3
"""합성 장면에서 바닥 평면 보정 추정(calibrate.py)의 정확도와 '잘못 학습하지 않기' 평가.

사용: python3 -B tools/run_calib_synth.py <run_id>   (runs/<run_id>/ 가 있으면 거부)
평지 사례: 추정 오차를 기록. 비평지·척도 오차 사례: status가 CANDIDATE이면 '잘못 학습 위험'(bad_accept)으로 센다.
IMU 있음/없음 둘 다 평가한다. 잡음 모형은 synth.py의 단순 모형이다(실제 센서 아님).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import calibrate as C                      # noqa: E402
import geometry as G                       # noqa: E402
import synth                               # noqa: E402

N_FRAMES = 24
INTR = {k: G.INTRINSICS_1127[k] for k in ('fx', 'fy', 'cx', 'cy')}


def run_case(sc, true_cam, nominal, use_imu, scale=1.0, noise=0.003, dropout=0.02, invalid_region=None):
    base, up, _ = synth.render(sc, true_cam, noise=0.0, dropout=0.0, invalid_region=invalid_region)
    frames = []
    rng = np.random.default_rng(7)
    for k in range(N_FRAMES):                                  # 같은 장면의 잡음·결측만 다른 프레임
        d = base * (1 + noise * rng.standard_normal(base.shape)) * scale
        d = np.round(d * 1000) / 1000
        d[rng.random(base.shape) < dropout] = np.nan
        frames.append(C.estimate_frame(d, INTR, C.CalParams(), np.random.default_rng(100 + k)))
    return C.combine(frames, C.CalParams(), nominal=nominal, gravity_up=up if use_imu else None)


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(parents=False, exist_ok=False)
    deg = math.radians
    nominal = {'height': 0.19, 'pitch': deg(2.3), 'roll': 0.0, 'verified': False}
    verified = dict(nominal, verified=True)
    flat = synth.flat
    rows = []

    def add(name, kind, sc, h=0.19, pitch=2.3, roll=0.0, nom=nominal, **kw):
        cam = G.default_camera(h, deg(pitch), roll=deg(roll))
        for imu in (True, False):
            r = run_case(sc, cam, nom, imu, **kw)
            e = r.get('estimate') or {}
            row = {'case': name, 'kind': kind, 'imu': imu, 'status': r['status'], 'accepted': r['accepted'],
                   'flags': r['flags'], 'frame_reasons': r['frame_reasons'], 'estimate': e,
                   'true': {'height': h, 'pitch_deg': pitch, 'roll_deg': roll}}
            if e:
                row['err'] = {'height_mm': round(1000 * (e['height_m'] - h), 2), 'pitch_deg': round(e['pitch_down_deg'] - pitch, 3),
                              'roll_deg': round(e['roll_deg'] - roll, 3)}
            rows.append(row)

    for h in (0.17, 0.18, 0.19, 0.20, 0.21):
        add('flat_h%.2f' % h, 'flat', flat, h=h)
    for pitch in (0.0, 4.0, 6.0, 10.0):
        add('flat_pitch%g' % pitch, 'flat', flat, pitch=pitch)
    for roll in (-3.0, -1.0, 1.0, 3.0):
        add('flat_roll%+g' % roll, 'flat', flat, roll=roll)
    for noise in (0.006, 0.01, 0.02):
        add('flat_noise%g' % noise, 'flat', flat, noise=noise)
    for drop in (0.3, 0.6, 0.85, 0.97):
        add('flat_dropout%g' % drop, 'flat', flat, dropout=drop)
    add('flat_missing_patch', 'flat', flat, invalid_region=lambda x, y: (x > 0.6) & (x < 1.0) & (y > 0))
    for s in (0.91, 0.97, 1.03):
        add('depth_scale%.2f' % s, 'scale', flat, scale=s)
    S = synth.scenes()
    for name in ('ramp_up_5', 'ramp_up_10', 'ramp_down_5', 'cross_ahead_5', 'stairs_up_05_30', 'stairs_up_10_30', 'stairs_down_05_30',
                 'drop_06', 'drop_30', 'hole', 'box_05', 'box_10'):
        add(name, 'terrain', S[name]['f'])
        add(name + '_verified', 'terrain_verified', S[name]['f'], nom=verified)
    T = synth.T
    for a in (2, 5, 10):
        add('slope_from_0.2m_%d' % a, 'terrain', lambda x, y, a=a: T(a) * np.maximum(0, x - 0.2))
        add('slope_from_0.2m_%d_verified' % a, 'terrain_verified', lambda x, y, a=a: T(a) * np.maximum(0, x - 0.2), nom=verified)
        add('on_uniform_ramp_%d' % a, 'on_slope', lambda x, y, a=a: T(a) * x)
    add('drop_platform_ground_seen', 'terrain', lambda x, y: np.where(x > 0.38, -0.08, 0.0))
    add('near_box_wide', 'terrain', lambda x, y: np.where((x > 0.45) & (x < 1.5), 0.04, 0.0))
    (out / 'results.json').write_text(json.dumps(rows, indent=1, default=str))
    lines = ['%-34s %-5s %-10s acc | err h[mm] pitch roll[deg] | std h[mm] pitch | flags' % ('case', 'imu', 'status')]
    for r in rows:
        e, s = r.get('err', {}), r['estimate']
        lines.append('%-34s %-5s %-10s %2d | %s %s %s | %s %s | %s' % (
            r['case'], r['imu'], r['status'], r['accepted'], e.get('height_mm'), e.get('pitch_deg'), e.get('roll_deg'),
            None if not s else round(1000 * s['std_height_m'], 3), s.get('std_pitch_deg') if s else None,
            ';'.join(f.split('(')[0] for f in r['flags'])))
    good = [r for r in rows if r['kind'] == 'flat' and r.get('err')]
    lines.append('flat cases with estimate: %d, |err| max height %.2f mm, pitch %.3f deg, roll %.3f deg' % (
        len(good), max(abs(r['err']['height_mm']) for r in good), max(abs(r['err']['pitch_deg']) for r in good),
        max(abs(r['err']['roll_deg']) for r in good)))
    for kind in ('terrain', 'terrain_verified', 'on_slope', 'scale'):
        sub = [r for r in rows if r['kind'] == kind]
        for imu in (True, False):
            part = [r for r in sub if r['imu'] == imu]
            wrong = [r['case'] for r in part if r['status'] == 'CANDIDATE' and (
                kind in ('on_slope', 'scale') or abs(r['err']['height_mm']) > 5 or abs(r['err']['pitch_deg']) > 0.5
                or abs(r['err']['roll_deg']) > 0.5)]
            lines.append('%-17s imu=%-5s cases %2d, CANDIDATE %2d, wrong-or-unverifiable CANDIDATE %d %s' % (
                kind, imu, len(part), sum(r['status'] == 'CANDIDATE' for r in part), len(wrong), wrong))
    (out / 'results.txt').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
