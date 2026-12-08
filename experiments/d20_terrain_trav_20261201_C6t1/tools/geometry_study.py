#!/usr/bin/env python3
"""관측 범위·사각지대·검출 한계의 해석식 표(계산만). 사용: python3 -B tools/geometry_study.py > docs/geometry_tables.md
식(평평한 바닥, 카메라 높이 h, 아래 기울기 p, 광축까지의 아래 화각 b = atan((H - cy)/fy), 카메라 x 위치 x0):
  가까운 사각 끝      x_near = x0 + h / tan(p + b)
  거리 D(카메라 수평거리)에서 1화소 행이 덮는 바닥 길이  dD = D² / (h · fy)  (D ≫ h)
  깊이 H_d의 낙차 모서리 D에서 가려지는 바닥 길이      L = D · H_d / h   (모서리 너머 그림자)
  길이 L의 구멍에서 보이는 최대 깊이                  z_vis = h · L / (D + L) → 문턱 t로 검출하려면 L ≥ t·D/(h − t)
  내려가는 계단 첫 디딤판이 조금이라도 보일 조건       단 높이/디딤판 < h / D
  pitch 오차 δ 의 바닥 높이 오차                       ≈ D · δ
  Depth 거리 척도 s 의 바닥 높이 오차                  ≈ h · (1 − s) (거리와 무관한 상수)"""
import math

K = {'1127(depth)': dict(fy=476.46, cy=196.40), '1130(color 정합)': dict(fy=454.83, cy=242.05)}
X0, ROWS = 0.084, 400
print('## 가까운 사각 끝 x_near [m] (base 기준)\n')
print('| 구성 | h [m] | ' + ' | '.join('p=%g°' % p for p in (0, 1.1, 2.8, 6)) + ' |')
print('|---|---|---|---|---|---|')
for name, k in K.items():
    b = math.atan((ROWS - k['cy']) / k['fy'])
    for h in (0.175, 0.18, 0.19, 0.20):
        print('| %s (아래 화각 %.1f°) | %.3f | ' % (name, math.degrees(b), h) +
              ' | '.join('%.3f' % (X0 + h / math.tan(math.radians(p) + b)) for p in (0, 1.1, 2.8, 6)) + ' |')
print('\n## 거리별 한계 (h = 0.19 m, fy = 476, 판정 문턱 t = 0.025 m)\n')
print('| 카메라에서 D [m] | 1행 길이 [cm] | 검출 가능한 최소 구멍 길이 [cm] | 6 cm 낙차의 그림자 [cm] | 30 cm 낙차의 그림자 [cm] | 보이는 계단의 최대 단높이/디딤판 | pitch 1° 오차의 높이 [cm] |')
print('|---|---|---|---|---|---|---|')
h, t = 0.19, 0.025
for D in (0.4, 0.5, 0.7, 1.0, 1.5, 2.0):
    print('| %.1f | %.1f | %.1f | %.0f | %.0f | %.2f | %.1f |' % (
        D, 100 * D * D / (h * 476), 100 * t * D / (h - t), 100 * D * 0.06 / h, 100 * D * 0.30 / h, h / D, 100 * D * math.radians(1)))
print('\n## 정지거리와의 관계(예시 계산, 제동 실측 없음)\n')
print('| 속도 [m/s] | 반응 0.5 s + 감속 0.5 m/s² 정지거리 [m] | 사각 끝(0.45 m, 카메라 앞 0.37 m)에서 남는 여유 [m] |')
print('|---|---|---|')
for v in (0.05, 0.10, 0.15, 0.30):
    d = 0.5 * v + v * v / (2 * 0.5)
    print('| %.2f | %.3f | %.3f |' % (v, d, 0.45 - 0.19 - d))
print('\n(여유 = 사각 끝 x 0.45 m − 차체 앞끝 약 0.19 m − 정지거리. 차체 앞끝과 감속값은 가정이며 실측이 아니다.)')
