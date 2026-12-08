#!/usr/bin/env python3
"""fit_ground_plane.py 결과(JSON)를 카메라 TF launch 인자 *후보*로 바꾼다. 값을 적용하지 않는다(출력만).

역할: 렌즈 높이·피치·롤 추정치를 통합 launch 의 `camera_z camera_pitch camera_roll` 로 옮기기 전에 타당성 검사를 한다.
필요성: 2026-11-27 합성 평가에서 Depth 장애물 필터(바닥 0.025 m 이상만 통과)는 피치가 +1° 틀리면 바닥을 1.3 m 부터
  장애물로 표시하고, 반대로 실제보다 큰 피치를 넣으면 낮은 장애물을 놓쳤다. 추정치를 검사 없이 넣지 않는다.
전제: 이번 후보는 base_footprint_z 를 바꾸지 않으므로(LiDAR 는 costmap 하한 C2 로 해결) camera_z = 렌즈의 *바퀴 접지면 위* 높이다.
  base_footprint_z:=0.145 를 함께 쓰면 높이가 이중으로 더해진다 — 함께 쓰지 않는다.
부호: pitch(+)=아래로 숙임, roll(+)=오른쪽이 내려감(ROS REP-103, fit_ground_plane.py 와 동일). 단위 m, rad.
사용: camera_tf_from_fit.py <fit.json> [<fit2.json> ...] --plane-is-wheel-ground
  두 번 이상 찍은 결과를 주면 일치(높이 1 cm, 각도 0.5° 이내)도 확인한다."""
import argparse, json, math, sys

LIMITS = {'inlier_ratio_min': 0.6, 'rms_max_m': 0.008, 'height_range_m': (0.14, 0.25), 'pitch_abs_max_deg': 15.0, 'roll_abs_max_deg': 5.0,
          'agree_height_m': 0.01, 'agree_angle_deg': 0.5}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('fits', nargs='+')
    ap.add_argument('--plane-is-wheel-ground', action='store_true', help='적합한 평면이 바퀴가 닿은 면임을 사람이 확인했다')
    a = ap.parse_args(); bad = []; rows = []
    if not a.plane_is_wheel_ground:
        bad.append('--plane-is-wheel-ground 확인 필요(케이스 아래 바닥 등 다른 면이면 높이가 틀린다)')
    for f in a.fits:
        d = json.load(open(f))
        if 'error' in d:
            bad.append(f'{f}: 적합 실패 {d["error"]}'); continue
        h, p, r = d['camera_height_m'], d['pitch_deg'], d['roll_deg']; rows.append((h, p, r, d))
        if d.get('warning'):
            bad.append(f'{f}: {d["warning"]}')
        if d['inlier_ratio'] < LIMITS['inlier_ratio_min']:
            bad.append(f'{f}: inlier 비율 {d["inlier_ratio"]} 낮음')
        if d['rms_m'] > LIMITS['rms_max_m']:
            bad.append(f'{f}: 평면 잔차 RMS {d["rms_m"]} m 큼')
        lo, hi = LIMITS['height_range_m']
        if not lo <= h <= hi:
            bad.append(f'{f}: 높이 {h} m 가 {lo}~{hi} m 밖(평면·스케일 확인)')
        if abs(p) > LIMITS['pitch_abs_max_deg'] or abs(r) > LIMITS['roll_abs_max_deg']:
            bad.append(f'{f}: 피치 {p}° / 롤 {r}° 범위 밖')
        if d.get('depth_scale_applied', 1.0) != 1.0:
            print(f'참고: {f} 는 depth_scale {d["depth_scale_applied"]} 적용 값이다. 필터는 스케일 보정을 하지 않는다.')
    if len(rows) >= 2:
        for i, name in ((0, '높이'), (1, '피치'), (2, '롤')):
            span = max(x[i] for x in rows) - min(x[i] for x in rows)
            lim = LIMITS['agree_height_m'] if i == 0 else LIMITS['agree_angle_deg']
            if span > lim:
                bad.append(f'측정 간 {name} 차이 {span:.3f} > {lim}')
    if bad:
        print('후보를 만들지 않음:'); [print(' -', b) for b in bad]; sys.exit(2)
    h = sum(x[0] for x in rows) / len(rows); p = math.radians(sum(x[1] for x in rows) / len(rows)); r = math.radians(sum(x[2] for x in rows) / len(rows))
    print('launch 인자 후보(미적용):')
    print(f'camera_z:={h:.3f} camera_pitch:={p:.4f} camera_roll:={r:.4f}')
    print(f'(측정 {len(rows)}회, 높이 {h:.3f} m, 피치 {math.degrees(p):+.2f}°, 롤 {math.degrees(r):+.2f}°)')
    print('적용 전: 사용자 승인. 적용 후 잠금 상태에서 빈 바닥 장애물 점 ≈ 0 과 10 cm 상자 검출을 확인해야 한다.')


if __name__ == '__main__':
    main()
