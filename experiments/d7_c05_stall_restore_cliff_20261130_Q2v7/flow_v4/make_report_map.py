#!/usr/bin/env python3
"""보고서용 지도 그림(2026-11-30 Claude-05, 읽기만): 저장 지도 PGM 위에 Gazebo 참값 궤적을 겹쳐 그린다.

[좌표] 지도 칸 (열, 행)의 map 좌표 = origin + (열+0.5, 높이-행-0.5) × 해상도 [m]. 참값(gt.csv)은 출발점 기준 좌표이며,
  맵핑을 출발점에서 시작했으므로 지도 좌표와 같다고 **가정**해 겹친다(정합 계산 아님, 저장 시점 두 자세의 차는 그림 설명에 적는다).
  지도 정확도의 근거가 아니다.
사용: make_report_map.py <runs/<id>> <지도 이름(확장자 없음)> <출력 png(새 파일)>
"""
import json
import math
import sys
from pathlib import Path

import yaml
from PIL import Image, ImageDraw, ImageFont

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
SCALE = 4                     # 지도 1칸 = 4화소
MARGIN_CELLS = 6


def main(argv):
    run, name, out = Path(argv[1]), argv[2], Path(argv[3])
    meta = yaml.safe_load((run / 'maps' / (name + '.yaml')).read_text())
    res, (ox, oy) = float(meta['resolution']), meta['origin'][:2]
    im = Image.open(run / 'maps' / (name + '.pgm')).convert('L')
    w, h = im.size
    px = im.load()
    known = [(c, r) for r in range(h) for c in range(w) if px[c, r] != 205]
    c0, c1 = max(min(c for c, _ in known) - MARGIN_CELLS, 0), min(max(c for c, _ in known) + MARGIN_CELLS + 1, w)
    r0, r1 = max(min(r for _, r in known) - MARGIN_CELLS, 0), min(max(r for _, r in known) + MARGIN_CELLS + 1, h)
    body = im.crop((c0, r0, c1, r1)).resize(((c1 - c0) * SCALE, (r1 - r0) * SCALE), Image.NEAREST).convert('RGB')
    top, bottom = 40, 110
    canvas = Image.new('RGB', (max(body.width, 760), body.height + top + bottom), 'white')
    canvas.paste(body, (0, top))
    d = ImageDraw.Draw(canvas)
    font = ImageFont.truetype(FONT, 18, index=1)          # index 1 = 한국어
    small = ImageFont.truetype(FONT, 15, index=1)

    def to_px(x, y):
        col, row = (x - ox) / res, h - (y - oy) / res
        return (col - c0) * SCALE, (row - r0) * SCALE + top

    traj = [tuple(map(float, line.split(',')))[1:3] for line in (run / 'gt.csv').read_text().split()]
    d.line([to_px(*p) for p in traj], fill=(210, 40, 40), width=3)
    for point, color in ((traj[0], (20, 150, 60)), (traj[-1], (30, 90, 220))):
        x, y = to_px(*point)
        d.ellipse([x - 7, y - 7, x + 7, y + 7], fill=color, outline='black')
    d.text((8, 8), 'Gazebo 자동 맵핑 결과 (모의, 1회) — %s' % run.name, fill='black', font=font)
    counts = {v: sum(1 for r in range(h) for c in range(w) if px[c, r] == v) for v in (0, 254)}
    saved = json.loads((run / 'saved_map.json').read_text())
    diff = math.hypot(saved['pose'][0] - saved['gt'][0], saved['pose'][1] - saved['gt'][1])
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(traj, traj[1:]))
    y = body.height + top + 8
    d.line([(10, y + 10), (10 + 20 * SCALE, y + 10)], fill='black', width=4)
    d.text((20 + 20 * SCALE, y), '1 m (칸 0.05 m)', fill='black', font=small)
    lines = ['검정 = 장애물 %d칸, 흰색 = 빈 공간 %d칸(약 %.0f m²), 회색 = 미탐색' % (counts[0], counts[254], counts[254] * res * res),
             '빨강 = 참값 이동 경로 %.2f m(전체 실행), 초록 = 출발, 파랑 = 저장 시점 위치' % length,
             '지도와 경로는 출발점 일치 가정으로 겹침(저장 시점 SLAM–참값 위치 차 %.2f m). 지도 상태 UNVERIFIED, 실차 결과 아님' % diff]
    for i, text in enumerate(lines):
        d.text((10, y + 24 + 22 * i), text, fill='black', font=small)
    if out.exists():
        raise SystemExit('이미 있음: %s' % out)
    canvas.save(out)
    print(out, canvas.size, 'length_m', round(length, 2), 'pose_diff_m', round(diff, 3))


if __name__ == '__main__':
    main(sys.argv)
