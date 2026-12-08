#!/usr/bin/env python3
"""[d50] 실측 입력표(measurement_sheet.csv)에서 LIMO 통과 형상과 단차 단면을 계산한다. 실측이 없으면 '미측정'이다.

원리와 수학
  * 브레이크오버 각: 뒤·앞 바퀴 접점 사이 거리 L, 뒤 접점에서 a 만큼 앞의 밑면 높이 h. 지붕 모양 꼭대기가 바로 그 점
    아래에 있을 때 뒤쪽 면의 각 atan(h/a) 와 앞쪽 면의 각 atan(h/(L-a)) 의 합이 지면 꺾임 각이다. 밑면의 모든 점에서
    계산한 최솟값이 한계다. 타이어 둥근 모양을 점 접촉으로 본 근사이므로 바퀴 바로 옆 점(a < 바퀴 반지름)은 제외한다.
  * 단면 경사: 인접 측정점의 atan(dz/ds) 최댓값(짧은 간격은 측정 오차가 커지므로 base 길이 이상 떨어진 점끼리도 본다).
  * 휠베이스 안 높이 변화: 거리 L 이하인 두 점의 높이 차 최댓값.
안전 제약: 여기의 각도·여유는 기하 계산일 뿐 마찰·토크·속도를 포함하지 않는다. 통과 허가가 아니다.
빈 칸을 기본값(설명서 값)으로 채우지 않는다.

사용: /usr/bin/python3 -s -B tools/measure_calc.py <measurement_sheet.csv>
"""
import csv
import math
import re
import statistics
import sys


def load(path):
    """id → 3회 값의 중앙값. 비었으면 없음."""
    out = {}
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            values = [float(row[k]) for k in ('value1', 'value2', 'value3') if (row.get(k) or '').strip()]
            if values:
                if not all(math.isfinite(v) for v in values):
                    raise ValueError(f"{row['id']}: 유한하지 않은 값")
                out[row['id']] = statistics.median(values)
    return out


def mean_of(m, *keys):
    v = [m[k] for k in keys if k in m]
    return sum(v) / len(v) if v else None


def breakover_deg(profile, wheelbase, wheel_radius):
    """profile: [(x, h)] 뒤 접점 기준 mm. 반환 (각[deg], 한계점 x) 또는 None."""
    best = None
    for x, h in profile:
        if not wheel_radius <= x <= wheelbase - wheel_radius:
            continue
        angle = math.degrees(math.atan2(h, x) + math.atan2(h, wheelbase - x))
        if best is None or angle < best[0]:
            best = (angle, x)
    return best


def profile_stats(points, window):
    """points: [(s, z)] mm. 반환 (최대 경사[deg, 간격 40 mm 이상], window 안 최대 높이 변화[mm])."""
    points = sorted(points)
    slope = step = None
    for i, (s0, z0) in enumerate(points):
        for s1, z1 in points[i + 1:]:
            ds = s1 - s0
            if ds <= window:
                step = max(step or 0.0, abs(z1 - z0))
            if 40 <= ds <= 100:
                slope = max(slope or 0.0, math.degrees(math.atan(abs(z1 - z0) / ds)))
    return slope, step


def report(m):
    lines = []
    wb = mean_of(m, 'R1_left', 'R1_right')
    radius = m.get('R5_axle')
    lines.append(f"축간거리: {'미측정' if wb is None else f'{wb:.1f} mm'}")
    for name, key in (('중심', 'C'), ('y=+50', 'L'), ('y=-50', 'R')):
        prof = [(float(re.sub(rf'R7_{key}_', '', k)), v) for k, v in m.items() if k.startswith(f'R7_{key}_')]
        if wb is None or radius is None or len(prof) < 3:
            lines.append(f'브레이크오버({name}): 미측정')
            continue
        got = breakover_deg(prof, wb, radius)
        lines.append(f'브레이크오버({name}): ' + ('범위 안 점 없음' if got is None else f'{got[0]:.1f}° (x={got[1]:.0f} mm, 점 접촉 근사)'))
    for key, label in (('C', '중앙'), ('L', '왼쪽'), ('R', '오른쪽')):
        pts = [(float(k.rsplit('_', 1)[1]), v) for k, v in m.items() if k.startswith(f'H3_{key}_')]
        if len(pts) < 3:
            lines.append(f'단차 단면({label}): 미측정')
            continue
        slope, step = profile_stats(pts, wb or 200.0)
        zs = [z for _, z in pts]
        note = '' if wb else ' (축간거리 미측정: 창 200 mm 가정)'
        lines.append(f'단차 단면({label}): 총 높이 {max(zs) - min(zs):.1f} mm, 최대 경사 '
                     f"{'—' if slope is None else f'{slope:.1f}°'}, 휠베이스 안 변화 {step:.1f} mm{note}")
    common = {float(k.rsplit('_', 1)[1]) for k in m if k.startswith('H3_L_')} & {float(k.rsplit('_', 1)[1]) for k in m if k.startswith('H3_R_')}
    if common:
        diff = max(abs(m[f'H3_L_{int(s)}'] - m[f'H3_R_{int(s)}']) for s in common)
        lines.append(f'좌·우 바퀴 자국 높이 차 최대: {diff:.1f} mm')
    return lines


if __name__ == '__main__':
    print('\n'.join(report(load(sys.argv[1]))))
