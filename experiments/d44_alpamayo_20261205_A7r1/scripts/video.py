"""[d44] 연속 영상: 녹화 영상 위(옆)에 '그 시각까지의 프레임으로 만든 가장 최근 예측'을 평면도로 보여준다.

원칙: 화면 시각 t에는 t_step <= t 인 예측만 표시한다(미래 정보를 보여주지 않는다). 다음 단계 전까지는 이전 예측을
그대로 두고, 예측이 만들어진 뒤 지난 시간을 함께 적는다. 평면도는 '예측 당시의 로봇 기준'이며 로봇이 움직여도
다시 옮겨 그리지 않는다. 오프라인 처리 영상이며 추론 시간만큼의 지연은 반영되지 않았다.

사용: python3 -s video.py <results.jsonl> <bag_extract.json> <구간ID> <출력.mp4>
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import analyze as A
import frames as F

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
COL = [(42, 120, 214), (235, 104, 52), (27, 175, 122)]


def main(results_path, bag_path, eid, out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    res = A.load(results_path)
    bag = A.Bag(bag_path)
    steps = {}
    for r in res:
        if r['kind'] == 'predict' and r.get('ok') and r['meta']['scene'] == eid:
            steps.setdefault(r['job'], []).append(r)
    preds = sorted(steps.values(), key=lambda rs: rs[0]['meta']['t_step_abs'])
    rows = F.index(); t_video0 = rows[0][0]
    start, end = preds[0][0]['meta']['t_step_abs'], preds[-1][0]['meta']['t_step_abs'] + 3.0
    f1, f2, f3 = (ImageFont.truetype(FONT, s) for s in (26, 18, 15))
    W, H = 1600, 720
    # 이 노트북에는 ffmpeg 실행 파일이 없어 시스템 OpenCV의 H.264(avc1) 기록기를 쓴다.
    vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'avc1'), 15, (W, H))
    if not vw.isOpened():
        sys.exit('H.264 기록기를 열 수 없음')
    k = -1; n = 0
    for row in rows:
        t = row[0]
        if t < start or t > end:
            continue
        while k + 1 < len(preds) and preds[k + 1][0]['meta']['t_step_abs'] <= t:
            k += 1
        img = Image.new('RGB', (W, H), (250, 250, 248)); d = ImageDraw.Draw(img)
        try:
            img.paste(F.rgb(row).resize((960, 540)), (0, 90))
        except Exception:
            d.text((300, 350), '손상된 JPEG 프레임', font=f1, fill=(160, 0, 0))
        cx, cy, ppm = 1280, 520, 150.0          # 평면도 원점[px]과 1 m당 픽셀
        d.rectangle([980, 90, 1590, 630], outline=(200, 200, 195))
        for m in range(-2, 3):
            d.line([cx - m * ppm, 90, cx - m * ppm, 630], fill=(228, 227, 220))
        for m in range(0, 3):
            d.line([980, cy - m * ppm, 1590, cy - m * ppm], fill=(228, 227, 220))
        px = lambda fwd, left: (cx - left * ppm, cy - fwd * ppm)
        rs = sorted(preds[k], key=lambda r: r['seed'])
        scan, _ = bag.scan_points(rs[0]['meta']['t_obs']['wall_epoch'])
        for p in scan or []:
            x, y = px(*p)
            if 982 < x < 1588 and 92 < y < 628:
                d.ellipse([x - 1.5, y - 1.5, x + 1.5, y + 1.5], fill=(150, 150, 145))
        r022 = 0.22 * ppm
        d.ellipse([cx - r022, cy - r022, cx + r022, cy + r022], outline=(90, 90, 90))
        d.polygon([(cx, cy - 12), (cx - 8, cy + 8), (cx + 8, cy + 8)], fill=(0, 0, 0))
        for r in reversed(rs):
            c = COL[r['seed'] % 3]
            pts = [px(0, 0)] + [px(w[0], w[1]) for w in r['waypoints']]
            d.line(pts, fill=c, width=4 if r['seed'] == rs[0]['seed'] else 2)
            for q in pts[1:]:
                d.ellipse([q[0] - 4, q[1] - 4, q[0] + 4, q[1] + 4], fill=c)
        meta = rs[0]['meta']
        d.text((16, 10), '오프라인 처리 결과 · Alpamayo 2 Edge for Robotics (indoor) · 12-04 LIMO 녹화', font=f1, fill=(0, 0, 0))
        d.text((16, 50), '명령: "' + rs[0]['goal'] + '"', font=f2, fill=(0, 0, 0))
        d.text((16, 640), f"녹화 시각 {t - t_video0:6.1f} s    예측: 이동 단계 {meta['step']:02d} (입력 {rs[0]['n_frames']}장), 만든 지 {t - meta['t_step_abs']:4.1f} s    "
                          f"추론 {rs[0]['total_s']:.2f} s(영상에는 지연 미반영)", font=f2, fill=(0, 0, 0))
        d.text((16, 672), '평면도: 예측 시점의 로봇 기준 · 위=전방 · 격자 1 m · 점선 아닌 원 0.22 m · 회색=LiDAR · 색=seed 0/1/2', font=f3, fill=(60, 60, 60))
        d.text((16, 695), '카메라 위 투영 없음(보정 미확보) · waypoint에 실행 시간 없음 · 충돌 검사·주행 검증 아님 · 이 로봇은 이 경로로 주행하지 않았음', font=f3, fill=(170, 40, 40))
        vw.write(cv2.cvtColor(np.asarray(img), cv2.COLOR_RGB2BGR)); n += 1
    vw.release()
    print(out, n, 'frames')


if __name__ == '__main__':
    main(*sys.argv[1:5])
