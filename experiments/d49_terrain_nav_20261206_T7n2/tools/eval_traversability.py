#!/usr/bin/env python3
"""[d49 A5] 누적 고도 격자 + 주행 가능성 판정: (1) 실제 통과 평지 (2) 합성 위험 (3) 실차 수동 주행의 실제 단차 접근.

(1)(2)의 장면 선택과 합성은 eval_methods.py 와 같다. 대상 시각 이전 약 6 s 의 장면을 odom 으로 대상 좌표에 모은다(미래 정보 없음).
합성 물체는 대상 좌표에 고정하고, 과거 장면마다 그 장면 좌표로 옮겨 광선 교차를 다시 계산한다(여기서는 직진 구간만 쓰므로
x 방향 평행이동으로 충분하다).
(3) manual9 에서 IMU 가 단차를 감지한 시각(오름 20:59:39·21:11:05, 내림 21:00:04·21:05:31·20:55:43) 직전의 판정.
    단차까지의 거리는 odom 으로 알 뿐 측량이 아니다.

사용: eval_traversability.py <출력 json(새)>
"""
import datetime
import json
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'terrain'))
sys.path.insert(0, str(HERE / 'tools'))
import data as D  # noqa: E402
import inject as J  # noqa: E402
import traversability as T  # noqa: E402
from eval_methods import DIST, SCENES, traversed  # noqa: E402

PAST_S, STEP_S = 6.0, 0.6
NEAR_OFFSET = False


def history(rec, t):
    """t 이전 PAST_S 초에서 STEP_S 간격의 장면 번호."""
    want = np.arange(t - PAST_S, t + 1e-6, STEP_S)
    ids = np.unique(np.clip(np.searchsorted(rec.frames_t, want, side='right') - 1, 0, len(rec.frames_t) - 1))
    return [int(i) for i in ids if rec.frames_t[i] <= t and t - rec.frames_t[i] <= PAST_S + 0.5]


def build(rec, t, injected=None):
    """injected = (kind, D, mode): D 는 대상 좌표의 x."""
    m = T.ElevationMap()
    x0, y0, h0 = rec.pose(t)
    for i in history(rec, t):
        ti = rec.frames_t[i]
        x, y, h = rec.pose(ti)
        dx, dy = np.cos(h0) * (x - x0) + np.sin(h0) * (y - y0), -np.sin(h0) * (x - x0) + np.cos(h0) * (y - y0)
        dh = float(h - h0)
        z = rec.depth[i].astype(np.float32) * 0.001
        if injected:
            kind, dist, mode = injected
            if dist - dx < 0.2:
                continue
            z = J.inject(z, rec.rays, rec.cam_t, kind, dist - float(dx), mode)[0]
        ok = (z > 0.2) & (z < 2.0)
        p = rec.rays[ok] * z[ok, None] + rec.cam_t
        p = p @ D.rotation_between(rec.up(ti), rec.level).T
        r = np.hypot(p[:, 0], p[:, 1])
        keep = r < 1.5
        p, r = p[keep], r[keep]
        # [r1 에서 시험한 선택지] 장마다 가까운 바닥 높이를 0 으로 맞추기. 실차 단차에서 '가까운 바닥'에 경사면이 섞이면
        # 실제 3 cm 상승이 지워져(20:59·21:11 프로파일) 기본값은 끈다. 켜면 r1 결과가 재현된다.
        fit = D.near_plane(p[::4]) if NEAR_OFFSET else None
        if fit is not None and fit[1] > 0.7:
            p = p - np.array([0, 0, 1.0]) * float(np.clip(fit[0][2] + 0.6 * fit[0][0], -0.015, 0.015))
        c, s = np.cos(dh), np.sin(dh)
        q = np.c_[dx + c * p[:, 0] - s * p[:, 1], dy + s * p[:, 0] + c * p[:, 1], p[:, 2]]
        m.add(q, r, float(t - ti))
    return m


def main(out, near_offset='0'):
    global NEAR_OFFSET
    NEAR_OFFSET = near_offset == '1'
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    result = {'clean': {}, 'injected': {}, 'real_step': []}
    count = {}
    for rn in ('west2', 'manual9'):
        rec = D.Recording(rn)
        pool = [i for i in range(0, len(rec.frames_t), 4) if traversed(rec, i)]
        frames = pool[::max(1, len(pool) // 25)][:25]
        c = result['clean'].setdefault(rn, {})
        examples = []
        for i in frames:
            r = T.classify(build(rec, rec.frames_t[i]), 0.50, 0.90)       # 기준점이 0.5~0.9 m 를 지나는 구간
            c[r['class']] = c.get(r['class'], 0) + 1
            if r['class'] != T.TRAVERSABLE and len(examples) < 5:
                examples.append({'frame': i, **r})
        result.setdefault('clean_examples', {})[rn] = examples
        for kind in SCENES:
            for mode in ('optimistic', 'pessimistic'):
                s = count.setdefault(f'{kind}/{mode}', {})
                for i in frames[::2]:
                    r = T.classify(build(rec, rec.frames_t[i], (kind, 0.8, mode)), 0.60, 1.00)
                    s[r['class']] = s.get(r['class'], 0) + 1
        print(rn, c)
    result['injected'] = count
    rec = D.Recording('manual9')
    for label, when, direction in (('20:59:39', '20:59:39', 'climb'), ('21:11:07', '21:11:07', 'climb'), ('21:00:04', '21:00:04', 'descend'),
                                   ('21:05:31', '21:05:31', 'descend'), ('20:55:43', '20:55:43', 'descend')):
        t0 = datetime.datetime.strptime('2026-12-05 ' + when, '%Y-%m-%d %H:%M:%S').timestamp()
        # 기울기가 1.5° 를 처음 넘는 시각(사건 시작)
        ts = np.arange(t0 - 2.0, t0 + 6.0, 0.02)
        pitch = rec.tilt_deg(ts)[0] * (-1.0 if direction == 'climb' else 1.0)      # 오름=앞이 들림, 내림=앞이 숙음
        onset = float(ts[np.argmax(pitch > 1.8)]) if (pitch > 1.8).any() else t0
        for lead in (1.0, 2.0, 3.0, 4.0):
            t = onset - lead
            xs = rec.pose(np.arange(t, onset, 0.02))
            dist = float(np.sum(np.hypot(np.diff(xs[0]), np.diff(xs[1]))))
            dh = float(np.degrees(xs[2][-1] - xs[2][0]))
            m = build(rec, t)
            window = (max(0.15, dist - 0.15), dist + 0.15)
            r = T.classify(m, *window)
            before = T.classify(m, 0.15, max(0.16, dist - 0.2)) if dist > 0.5 else None
            result['real_step'].append({'event': label, 'direction': direction, 'lead_s': lead, 'distance_to_onset_m': round(dist, 2),
                                        'heading_change_deg': round(dh, 1), 'at_step': r, 'before_step': before and before['class']})
            print(label, direction, 'lead', lead, 'dist', round(dist, 2), 'dh', round(dh), r['class'], 'step', r['max_step_mm'],
                  'slope', r['max_slope_deg'], 'protr', r['max_protrusion_mm'], 'gap', r['max_track_gap_m'], '| before', before and before['class'])
    Path(out).write_text(json.dumps(result, ensure_ascii=False, indent=1))
    for k, v in count.items():
        print(k, v)


if __name__ == '__main__':
    main(*sys.argv[1:])
