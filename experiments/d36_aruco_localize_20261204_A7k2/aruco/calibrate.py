#!/usr/bin/env python3
"""[노트북] ChArUco 보정판(PDF 9쪽)을 찍은 영상·사진으로 컬러 카메라 내부값을 구한다.

사용: calibrate.py <새 camera.json> <영상|사진 …> [--square-mm 35.0] [--step 5]
  --square-mm : 인쇄물에서 자로 잰 큰 정사각형 한 변(100% 인쇄면 35.0)

학습 메모
  * 판을 화면의 가운데·네 귀퉁이·기울인 자세로 여러 번 보여줘야 왜곡까지 구해진다. 한 자세만 찍으면 값이 그럴듯해도 틀린다.
  * 그래서 화면 덮은 비율과 기울기 다양성을 함께 검사하고, 부족하면 저장하지 않는다.
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from frames import read_frames                     # noqa: E402
from make_markers import BOARD                     # noqa: E402
from markers import Camera                         # noqa: E402

MIN_VIEWS, MIN_COVER, MAX_RMS = 15, 0.45, 1.0


def make_board(square_mm):
    dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_5X5_50)
    scale = square_mm / BOARD['square_mm']
    return cv2.aruco.CharucoBoard_create(BOARD['cols'], BOARD['rows'], square_mm / 1000, BOARD['marker_mm'] * scale / 1000, dictionary), dictionary


def calibrate(grays, square_mm=BOARD['square_mm']):
    board, dictionary = make_board(square_mm)
    all_c, all_i, centers, size = [], [], [], None
    for gray in grays:
        if size is None:
            size = gray.shape[::-1]
        if gray.shape[::-1] != size:
            raise ValueError('크기가 다른 그림이 섞였다')
        corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
        if ids is None or len(ids) < 4:
            continue
        n, cc, ci = cv2.aruco.interpolateCornersCharuco(corners, ids, gray, board)
        if n is None or n < 10:
            continue
        c = cc.reshape(-1, 2)
        # 거의 같은 자세의 연속 장면은 한 번만 쓴다
        key = np.concatenate([c.mean(0), c.std(0)])
        if any(np.linalg.norm(key - k) < 25 for k in centers):
            continue
        centers.append(key); all_c.append(cc); all_i.append(ci)
    if len(all_c) < MIN_VIEWS:
        raise ValueError(f'서로 다른 보정판 장면이 {len(all_c)}개뿐이다(최소 {MIN_VIEWS}). 위치·기울기를 바꿔 더 찍는다')
    pts = np.vstack([c.reshape(-1, 2) for c in all_c])
    hull = cv2.convexHull(pts.astype(np.float32))
    cover = float(cv2.contourArea(hull) / (size[0] * size[1]))
    if cover < MIN_COVER:
        raise ValueError(f'보정판이 화면의 {cover:.0%} 안에서만 움직였다(최소 {MIN_COVER:.0%}). 가장자리까지 보여준다')
    rms, K, dist, _, _ = cv2.aruco.calibrateCameraCharuco(all_c, all_i, board, size, None, None)
    if not rms <= MAX_RMS:
        raise ValueError(f'재투영 오차 {rms:.2f} 화소가 크다(최대 {MAX_RMS}). 흐린 장면 없이 다시 찍는다')
    return Camera(K, dist, size[0], size[1], f'ChArUco {len(all_c)} views, rms {rms:.3f}px, cover {cover:.0%}'), \
        {'rms_px': round(float(rms), 3), 'views': len(all_c), 'cover': round(cover, 2), 'square_mm': square_mm}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    ap.add_argument('inputs', nargs='+')
    ap.add_argument('--square-mm', type=float, default=BOARD['square_mm'])
    ap.add_argument('--step', type=int, default=5)
    a = ap.parse_args(argv)
    try:
        camera, info = calibrate(read_frames(a.inputs, a.step), a.square_mm)
    except ValueError as exc:
        print('보정 실패:', exc, file=sys.stderr)
        return 1
    camera.save(a.out, **info)
    print(f"저장 {a.out}: fx {camera.K[0, 0]:.1f} fy {camera.K[1, 1]:.1f} cx {camera.K[0, 2]:.1f} cy {camera.K[1, 2]:.1f} · {camera.note}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
