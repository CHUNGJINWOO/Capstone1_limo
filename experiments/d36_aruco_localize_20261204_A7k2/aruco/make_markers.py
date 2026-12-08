#!/usr/bin/env python3
"""[노트북] 인쇄용 아루코 표지 PDF(A4, 300 dpi)를 만든다: 벽에 붙일 표지 + 카메라 보정판 1장.

사용: make_markers.py <출력.pdf> [--family aruco_4x4_50|apriltag_36h11] [--floor mc_f3] [--first-id 30] [--count 8]

학습 메모
  * ArUco(DICT_4X4_50): 칸 수가 적어 멀리서도 읽힌다. 표지 번호 = 층×10 + 순번(MC관 3층 → 30~37).
  * AprilTag 36h11: 비교 후보. 사람이 섞지 않도록 번호를 100 더해 쓴다(MC관 3층 → 130~137). OpenCV 4.5.4 가 그린 모양을
    OpenCV 로 읽는다(다른 도구의 공식 AprilTag 그림은 꼭짓점 순서가 다를 수 있어 섞어 인쇄하지 않는다).
  * 검은 정사각형 한 변 160 mm. 자세 계산은 이 실제 크기에 비례하므로 '실제 크기(100%)'로 인쇄하고 아래 100 mm 눈금을 자로 확인한다.
  * 보정판(ChArUco)은 다른 사전(5X5)을 써서 벽 표지와 헷갈리지 않는다.
"""
import argparse
import glob
import subprocess
import tempfile

import os
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from reportlab.lib.utils import ImageReader
from reportlab.pdfgen import canvas

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from markers import FAMILIES                          # noqa: E402

DPI = 300
A4 = (2480, 3508)
MARKER_MM = 160.0
BOARD = {'cols': 5, 'rows': 7, 'square_mm': 35.0, 'marker_mm': 26.0}
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
FLOOR_NAMES = {'mc_f3': 'MC관 3층'}


def px(mm):
    return int(round(mm / 25.4 * DPI))


def font(size):
    return ImageFont.truetype(FONT, size, index=1)


def scale_bar(d, y):
    x0 = (A4[0] - px(100)) // 2
    d.line([x0, y, x0 + px(100), y], fill=0, width=6)
    for x in (x0, x0 + px(100)):
        d.line([x, y - 25, x, y + 25], fill=0, width=6)
    d.text((A4[0] // 2, y + 70), '이 선이 정확히 100 mm 여야 한다 (실제 크기 100% 인쇄)', font=font(44), fill=0, anchor='mm')


def marker_page(floor, marker_id, family):
    page = Image.new('L', A4, 255)
    d = ImageDraw.Draw(page)
    spec = FAMILIES[family]
    dictionary = cv2.aruco.Dictionary_get(spec['dict'])
    side = px(MARKER_MM) // spec['cells'] * spec['cells']      # 칸 수(테두리 포함)의 정수배: 경계가 흐려지지 않는다
    img = cv2.aruco.drawMarker(dictionary, marker_id, side)
    x, y = (A4[0] - side) // 2, 520
    page.paste(Image.fromarray(img), (x, y))
    d.text((A4[0] // 2, 200), '▲ 위쪽', font=font(90), fill=0, anchor='mm')
    d.text((A4[0] // 2, y + side + 230), f'{FLOOR_NAMES.get(floor, floor)}  ·  #{marker_id}', font=font(150), fill=0, anchor='mm')
    d.text((A4[0] // 2, y + side + 420), f"로봇 위치 표지({spec['label']}) · 떼지 마세요 · 중심 높이 바닥에서 30 cm", font=font(60), fill=0, anchor='mm')
    scale_bar(d, A4[1] - 330)
    return page


def board():
    dictionary = cv2.aruco.Dictionary_get(cv2.aruco.DICT_5X5_50)
    return cv2.aruco.CharucoBoard_create(BOARD['cols'], BOARD['rows'], BOARD['square_mm'] / 1000, BOARD['marker_mm'] / 1000, dictionary), dictionary


def board_page():
    b, _ = board()
    w, h = px(BOARD['cols'] * BOARD['square_mm']), px(BOARD['rows'] * BOARD['square_mm'])
    img = b.draw((w, h))
    page = Image.new('L', A4, 255)
    page.paste(Image.fromarray(img), ((A4[0] - w) // 2, 180))
    d = ImageDraw.Draw(page)
    d.text((A4[0] // 2, 100), '카메라 보정판 (벽에 붙이지 않음) · 평평한 판에 붙여 카메라 앞에서 여러 각도로', font=font(48), fill=0, anchor='mm')
    scale_bar(d, A4[1] - 190)
    return page


def save_pdf(pages, path):
    # Pillow 9.0 은 1비트 그림을 PDF 로 쓸 때 JPEG 로 잘못 묶어 화면이 깨진다(12-04 확인) → reportlab 무손실로 쓴다.
    w, h = A4[0] / DPI * 72, A4[1] / DPI * 72                  # 300 dpi 화소 ↔ PDF 점(1/72 inch): 실제 크기 유지
    c = canvas.Canvas(path, pagesize=(w, h))
    for page in pages:
        c.drawImage(ImageReader(page), 0, 0, w, h)
        c.showPage()
    c.save()


def verify_pdf(path, first_id, count, family):
    """만든 PDF 파일을 실제로 다시 그려(pdftoppm, 100 dpi) 번호와 인쇄 크기를 확인한다. 메모리 그림만 보면 파일 오류를 놓친다."""
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['pdftoppm', '-r', '100', '-gray', '-png', path, tmp + '/p'], check=True)
        files = sorted(glob.glob(tmp + '/p-*.png'))
        assert len(files) == count + 1, f'쪽 수 {len(files)}'
        d4 = cv2.aruco.Dictionary_get(FAMILIES[family]['dict'])
        sides = []
        for n, f in enumerate(files[:-1]):
            corners, ids, _ = cv2.aruco.detectMarkers(cv2.imread(f, cv2.IMREAD_GRAYSCALE), d4)
            assert ids is not None and ids.flatten().tolist() == [first_id + n], f'{n + 1}쪽 해독 실패'
            c = corners[0].reshape(4, 2)
            # 꼭짓점 0=좌상, 1=우상이어야 자세 계산의 '위쪽'이 인쇄된 위쪽과 같다
            assert c[0][0] < c[1][0] and c[0][1] < c[3][1], f'{n + 1}쪽 꼭짓점 순서 {c.tolist()}'
            sides += [np.linalg.norm(c[i] - c[(i + 1) % 4]) * 25.4 / 100 for i in range(4)]
        assert max(abs(s - MARKER_MM) for s in sides) < 1.0, f'표지 한 변 {min(sides):.1f}~{max(sides):.1f} mm'
        b, d5 = board()
        ids = cv2.aruco.detectMarkers(cv2.imread(files[-1], cv2.IMREAD_GRAYSCALE), d5)[1]
        assert ids is not None and len(ids) == len(b.ids), '보정판 해독 실패'
    return min(sides), max(sides)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    ap.add_argument('--floor', default='mc_f3')
    ap.add_argument('--family', choices=sorted(FAMILIES), default='aruco_4x4_50')
    ap.add_argument('--first-id', type=int)
    ap.add_argument('--count', type=int, default=8)
    a = ap.parse_args()
    if a.first_id is None:
        a.first_id = 30 if a.family == 'aruco_4x4_50' else 130
    limit = 50 if a.family == 'aruco_4x4_50' else 587
    if not (0 <= a.first_id and a.first_id + a.count <= limit and a.count > 0):
        raise SystemExit(f'표지 번호는 0~{limit - 1} 범위')
    if os.path.exists(a.out):
        raise SystemExit('이미 있는 파일은 덮어쓰지 않는다: ' + a.out)
    pages = [marker_page(a.floor, i, a.family) for i in range(a.first_id, a.first_id + a.count)] + [board_page()]
    save_pdf(pages, a.out)
    lo, hi = verify_pdf(a.out, a.first_id, a.count, a.family)
    print(f'{a.out}: {FAMILIES[a.family]["label"]} 표지 {a.count}쪽(#{a.first_id}~#{a.first_id + a.count - 1}) + 보정판 1쪽, '
          f'PDF 를 다시 그려 해독 확인, 표지 한 변 {lo:.1f}~{hi:.1f} mm')


if __name__ == '__main__':
    main()
