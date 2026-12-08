#!/usr/bin/env python3
"""[d52] 정지 가시성 시험의 장면 목록과 '측정 전' 기하 예측표를 만든다(결과를 보기 전에 고정).

학습 메모
  * 예측은 d51 의 기하: 화면 아랫변 광선보다 위로 솟은 부분만 보인다. 상자 앞면(x_front)과 뒷면(x_front+깊이) 둘 다 계산한다.
    앞면 'no', 뒷면 'yes' 면 윗면 일부만 보일 수 있다. 유효 깊이·재질·점 수 기준은 모형에 없다.
  * 장착값(높이 0.192, x 0.083, 정렬 순숙임 1.81°, 정렬 끔 2.52°)은 실측 전 TF 값이다. 실측 뒤에는 새 파일로 다시 만든다.
  * 사용: python3 -B predict_visibility.py <새 CSV>
"""
import csv
import math
import sys

CAM_X, CAM_H, LIDAR_H = 0.0834, 0.1923, 0.126
SETTINGS = {'aligned': (454.83, 242.05, 1.81), 'raw': (476.46, 196.40, 2.52)}
BOX_DEPTH = 0.05


def min_visible(setting, x):
    fy, cy, pitch = SETTINGS[setting]
    down = math.atan((399 - cy) / fy) + math.radians(pitch)
    return max(0.0, CAM_H - math.tan(down) * (x - CAM_X))


def expect(setting, h, x):
    front, back = h > min_visible(setting, x), h > min_visible(setting, x + BOX_DEPTH)
    return 'yes' if front else ('top_only' if back else 'no')


def scenes():
    """우선순위 1 = 정렬 켬 중앙선 격자, 2 = 좌우, 3 = 정렬 끔 반복."""
    for h in (30, 50, 80, 100, 130):
        for x in (0.30, 0.40, 0.45, 0.55, 0.65):
            yield 1, 'aligned', h, x, 0.0
    for h in (80, 130):
        for x in (0.30, 0.40):
            for y in (0.15, -0.10):
                yield 2, 'aligned', h, x, y
    for h in (30, 50, 80):
        for x in (0.40, 0.45, 0.55):
            yield 3, 'raw', h, x, 0.0


def main(out):
    with open(out, 'x', newline='') as f:
        w = csv.writer(f)
        w.writerow(['scene_id', 'priority', 'setting', 'box_h_mm', 'x_front_m', 'y_center_m', 'pred_depth_view', 'pred_lidar',
                    'min_visible_mm_at_front', 'in_stop_zone', 'measured_box_h_mm', 'measured_x_front_m', 'result', 'memo'])
        for pr, s, h, x, y in scenes():
            sid = 'V_%s_h%03d_x%02d_y%s' % (s[0], h, round(x * 100), '0' if not y else ('L15' if y > 0 else 'R10'))
            w.writerow([sid, pr, s, h, x, y, expect(s, h / 1000, x), 'yes' if h / 1000 > LIDAR_H else 'no',
                        round(min_visible(s, x) * 1000), 'yes' if x <= 0.40 and abs(y) <= 0.18 else 'no', '', '', '', ''])


if __name__ == '__main__':
    main(sys.argv[1])
