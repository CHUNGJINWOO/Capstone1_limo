#!/usr/bin/env python3
"""[Claude-05 12-02] 낙하 판정 비교: 합성 장면(정상 바닥·낮은 장애물·하향 계단·단차·옆 낙하·틈·유광)과 실차 바닥 기록.
카메라 모델은 현장 기록의 내부 파라미터와 12-01 TF 후보. 합성 장면은 렌더링이며 실제 반사·계단이 아니다. 실차 기록에는 계단이 없다.
사용(ROS 환경): python3 -s -B tests/cliff_scenarios.py <bag 폴더> [...]"""
import collections
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]
from cliff.core import CliffChecker, CliffSettings  # noqa: E402
from light_depth.core import depth_to_metres  # noqa: E402
from light_depth.filtering import rotation  # noqa: E402
from offline_compare import mount, read  # noqa: E402

rng = np.random.default_rng(20261202)


class Camera:
    def __init__(self, k, w, h, tr):
        u, v = np.meshgrid(np.arange(w), np.arange(h))
        ray = np.stack([(u - k[2]) / k[0], (v - k[5]) / k[4], np.ones((h, w))], -1)
        t = tr.translation
        self.o = np.array([t.x, t.y, t.z])
        self.d = ray @ rotation(tr.rotation).T  # 몸체 좌표의 광선(매개변수 = z-깊이)

    def plane(self, z):
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.where(self.d[..., 2] < -1e-6, (z - self.o[2]) / self.d[..., 2], np.inf)
        return t, self.o[0] + t * self.d[..., 0], self.o[1] + t * self.d[..., 1]

    def box(self, lo, hi):
        with np.errstate(divide='ignore', invalid='ignore'):
            a = (np.array(lo) - self.o) / self.d
            b = (np.array(hi) - self.o) / self.d
        near, far = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
        return np.where((near <= far) & (near > 0), near, np.inf)

    def render(self, upper=lambda x, y: np.ones_like(x, bool), lower=(), boxes=(), noise=0.004):
        """upper(x, y): z=0 바닥이 있는 곳. lower: [(조건(x,y), z)] 아래쪽 면(위에서부터)."""
        t, x, y = self.plane(0.0)
        with np.errstate(invalid='ignore'):
            depth = np.where(np.isfinite(t) & upper(x, y), t, np.inf)
        for cond, z in lower:
            t2, x2, y2 = self.plane(z)
            with np.errstate(invalid='ignore'):
                depth = np.where(~np.isfinite(depth) & np.isfinite(t2) & cond(x2, y2), t2, depth)
        for lo, hi in boxes:
            depth = np.minimum(depth, self.box(lo, hi))
        depth = depth * (1 + noise * rng.standard_normal(depth.shape))
        return np.where(np.isfinite(depth) & (depth > 0.2) & (depth < 4.0), depth, 0).astype(np.float32)


def patches(depth, cam, fraction, mode):
    """바닥 구역에 12×20 픽셀 얼룩을 fraction만큼: invalid(0) 또는 mirror(거울상: 더 멀게 읽힘)."""
    out = depth.copy()
    h, w = out.shape
    mask = np.zeros((h // 12 + 1, w // 20 + 1), bool)
    mask.reshape(-1)[rng.choice(mask.size, int(round(fraction * mask.size)), replace=False)] = True
    big = np.repeat(np.repeat(mask, 12, 0), 20, 1)[:h, :w]
    out[big] = 0 if mode == 'invalid' else out[big] * 1.6
    return out


def verdicts(checker, frames):
    c = collections.Counter(checker.evaluate(f)['state'] for f in frames)
    return dict(c)


def synthetic(cam, checker):
    flat = lambda **kw: [cam.render(**kw) for _ in range(5)]
    out = {'normal_floor': verdicts(checker, flat())}
    for d, h in ((0.62, 0.08), (0.8, 0.08), (0.8, 0.04), (1.0, 0.25)):
        out['obstacle_%dcm_at_%.2f' % (h * 100, d)] = verdicts(checker, flat(boxes=[((d, -0.12, 0.0), (d + 0.2, 0.12, h))]))
    for edge in (0.2, 0.4, 0.62, 0.75, 0.9, 1.0, 1.05):
        steps = [(lambda x, y, a=edge + 0.28 * i: (x >= a) & (x < a + 0.28), -0.17 * (i + 1)) for i in range(8)]
        out['stairs_down_edge_%.2f' % edge] = verdicts(checker, flat(upper=lambda x, y, e=edge: x < e, lower=steps))
    for height in (0.03, 0.05, 0.07, 0.10, 0.50):
        out['ledge_%dcm_edge_0.75' % round(height * 100)] = verdicts(checker, flat(upper=lambda x, y: x < 0.75, lower=[(lambda x, y: x >= 0.75, -height)]))
    out['open_drop_no_return_edge_0.75'] = verdicts(checker, flat(upper=lambda x, y: x < 0.75))
    for side in (0.08, 0.14, 0.18):
        out['side_drop_y>%.2f' % side] = verdicts(checker, flat(upper=lambda x, y, s=side: y < s, lower=[(lambda x, y, s=side: y >= s, -0.2)]))
    for gap in (0.05, 0.10, 0.20):
        out['gap_%dcm_at_0.80' % round(gap * 100)] = verdicts(checker, flat(upper=lambda x, y, g=gap: (x < 0.8) | (x >= 0.8 + g),
                                                                   lower=[(lambda x, y: x >= 0.8, -0.3)]))
    for mode in ('invalid', 'mirror'):
        for f in (0.05, 0.15, 0.30, 0.60):
            out['gloss_%s_%d%%' % (mode, f * 100)] = verdicts(checker, [patches(cam.render(), cam, f, mode) for _ in range(20)])
    out['no_returns_at_all'] = verdicts(checker, [np.zeros(cam.d.shape[:2], np.float32)])
    return out


def main(bags):
    result = {}
    for n, bag in enumerate(bags):
        info, tfs, frames = read(Path(bag))
        tr, _ = mount(tfs)
        s = CliffSettings()
        checker = CliffChecker(info.k, info.width, info.height, tr, s)
        depths = [depth_to_metres(m.data, m.width, m.height, m.step, m.encoding, bool(m.is_bigendian)) for m in frames]
        evals, ms = [], []
        for d in depths:
            t0 = time.thread_time()
            evals.append(checker.evaluate(d))
            ms.append((time.thread_time() - t0) * 1000)
        mean = lambda key: round(float(np.mean([e[key] for e in evals])), 3)
        cam = Camera(info.k, info.width, info.height, tr)
        t, x, y = cam.plane(0.0)
        # 양성 대조(실측 장에 합성 결함 삽입): 앞 0.8 m 너머를 15 cm 아래 바닥으로 / 같은 구역을 무효로
        t_low = cam.plane(-0.15)[0]
        with np.errstate(invalid='ignore'):
            region = np.isfinite(t) & (x >= 0.8)
        drop = [np.where(region, t_low, d).astype(np.float32) for d in depths]
        hole = [np.where(region, 0, d).astype(np.float32) for d in depths]
        name = Path(bag).parent.parent.name
        result[name] = {'frames': len(depths), 'verdicts': dict(collections.Counter(e['state'] for e in evals)),
                        'mean_floor': mean('floor'), 'mean_below': mean('below'), 'mean_above': mean('above'), 'mean_invalid': mean('invalid'),
                        'cpu_ms_median': round(float(np.median(ms)), 2),
                        'control_drop_inserted': verdicts(checker, drop), 'control_hole_inserted': verdicts(checker, hole)}
        if n == 0:
            result['synthetic'] = synthetic(cam, checker)
            sens = {}
            for dp, dz in ((-2, 0), (-1, 0), (1, 0), (2, 0), (0, -0.02), (0, 0.02)):
                bad, _ = mount(tfs)
                a = math.radians(dp) / 2  # base y축 회전 오차
                q = bad.rotation
                x1, y1, z1, w1 = 0.0, math.sin(a), 0.0, math.cos(a)
                x2, y2, z2, w2 = q.x, q.y, q.z, q.w
                q.x, q.y, q.z, q.w = (w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                                      w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2)
                bad.translation.z += dz
                wrong = CliffChecker(info.k, info.width, info.height, bad, s)
                stairs = [cam.render(upper=lambda x, y: x < 0.75, lower=[(lambda x, y: x >= 0.75, -0.10)]) for _ in range(3)]
                sens['pitch%+d_deg_height%+.2f' % (dp, dz)] = {'normal_floor': verdicts(wrong, [cam.render() for _ in range(3)]),
                                                             'ledge10cm': verdicts(wrong, stairs), 'real_floor': verdicts(wrong, depths)}
            result['tf_error_sensitivity'] = sens
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(sys.argv[1:])
