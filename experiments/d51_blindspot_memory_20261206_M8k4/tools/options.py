#!/usr/bin/env python3
"""[d51] 근거리 시야를 넓히는 선택지의 기하 비교(계산만, 장착·구매·설정 변경 없음).

학습 메모: 화면 아랫변 광선 하나로 '그 거리에서 보이는 최저 높이'가 정해진다. 아래 방향 각 = atan((아랫줄 − cy)/fy) + 장착 숙임.
위쪽 시야 각도 함께 적는다(숙일수록 먼 곳·높은 곳이 줄어든다). 480행 컬러 값은 camera_info 가 480행 영상의
위 400행을 가리킨다는 추정에 기댄다(확인 안 함).
"""
import json
import math
import sys

CAM_X, CAM_H = 0.0834, 0.1923
BASE = {'aligned_depth(12-05 배포)': (454.83, 242.05, 400, 1.81), 'unaligned_depth': (476.5, 196.4, 400, 2.52),
        'color_480rows(추정)': (454.83, 242.05, 480, 1.81)}


def row(fy, cy, rows, pitch, tilt):
    down = math.degrees(math.atan((rows - 1 - cy) / fy)) + pitch + tilt
    up = math.degrees(math.atan(cy / fy)) - pitch - tilt
    s = math.tan(math.radians(down))
    return {'bottom_down_deg': round(down, 1), 'top_up_deg': round(up, 1), 'nearest_floor_x_m': round(CAM_X + CAM_H / s, 2),
            'min_height_mm_at_x0.40': round(max(0.0, CAM_H - s * (0.40 - CAM_X)) * 1000), 'min_height_mm_at_x0.30': round(max(0.0, CAM_H - s * (0.30 - CAM_X)) * 1000)}



if __name__ == '__main__':
    out = {f'{name} +{tilt}deg': row(*v, tilt) for name, v in BASE.items() for tilt in (0, 5, 10)}
    text = json.dumps(out, indent=1, ensure_ascii=False)
    if len(sys.argv) > 1:
        with open(sys.argv[1], 'x') as f:
            f.write(text)
    print(text)
