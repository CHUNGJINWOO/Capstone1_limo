"""모의 방의 선분을 0.05 m 지도(PGM P5 + YAML)와 합성 스캔으로 바꾼다."""
import math
import numpy as np
RES = 0.05


def make_map(MW, segments=None, bounds=None):
    segs, (bw, bh) = segments or MW.SEGMENTS, bounds or MW.BOUNDS
    ox, oy, w, h = -0.5, -0.5, int((bw + 1.0) / RES), int((bh + 1.0) / RES)
    img = np.full((h, w), 205, dtype=np.uint8)
    img[int((0.0 - oy) / RES):int((bh - oy) / RES) + 1, int((0.0 - ox) / RES):int((bw - ox) / RES) + 1] = 254
    img = img[::-1].copy()                     # PGM은 위 행이 +y
    for (x0, y0), (x1, y1) in segs:
        n = int(max(abs(x1 - x0), abs(y1 - y0)) / 0.01) + 1
        for i in range(n + 1):
            x, y = x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n
            c, r = int(math.floor((x - ox) / RES)), h - 1 - int(math.floor((y - oy) / RES))
            if 0 <= r < h and 0 <= c < w:
                img[r, c] = 0
    yaml = f'image: map.pgm\nmode: trinary\nresolution: {RES}\norigin: [{ox}, {oy}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n'.encode()
    return yaml, b'P5\n%d %d\n255\n' % (w, h) + img.tobytes(), (img, ox, oy)


def localizer(Localizer, MW, params, segments=None, bounds=None):
    _, _, (img, ox, oy) = make_map(MW, segments, bounds)
    px = np.flipud(img); p = (255 - px.astype(float)) / 255.0
    return Localizer(p > .65, p < .196, RES, (ox, oy, 0.0), params=params)


def scan(MW, x, y, th, segments=None, seed=1):
    inc = 2 * math.radians(110) / 243; a0 = -math.radians(110)
    ang = a0 + inc * np.arange(244)
    r = MW.raycast(x + MW.LASER_X * math.cos(th), y + MW.LASER_X * math.sin(th), ang + th, segments) + np.random.default_rng(seed).normal(0, .004, 244)
    return np.where(r < 10.0, r, np.inf), a0, inc
