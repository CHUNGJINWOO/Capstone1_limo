#!/usr/bin/env python3
"""[Claude-05 12-01] contact_judge·stream_check 속성 시험(표준 random, Hypothesis 없음, ROS 없음).

핵심 속성: **거짓 통과 없음** — 속도 상한(0.25 m/s·1.0 rad/s) 안에서 실제로 움직인 연속 궤적을 불규칙하게(최대 0.5 s 간격)
표본으로 남겼을 때, 판정이 PASS(check_ok)이면 연속 궤적의 진짜 최소 간격(두 외형)이 0.01 m보다 커야 한다.
그 밖: 망가진 입력은 절대 PASS 아님, 평행이동 불변, 상자를 궤적에서 멀리 옮기면 간격이 줄지 않음, 잘린 기록은 PASS 아님.

사용: python3 -s -B contact_property.py <harness 폴더> [시드 수]  → 속성별 통과/반례(처음 3개)를 출력, 반례가 있으면 종료 1."""
import json
import math
import random
import sys
from pathlib import Path

import numpy as np

H = Path(sys.argv[1]).resolve()
sys.path.insert(0, str(H / 'tests/gazebo'))
import contact_judge as J  # noqa: E402
from geom2d import OUTLINES, box_segments, distances  # noqa: E402

HALF = 0.15
T0 = 1000.0


def trajectory(rng, duration=6.0):
    """상수 (v, w) 구간을 이은 연속 궤적. 반환: pose(t) 함수. v·w는 판정의 속도 상한 안."""
    segs, t, x, y, a = [], 0.0, 0.0, 0.0, rng.uniform(-math.pi, math.pi)
    while t < duration:
        n = rng.uniform(0.3, 1.5)
        v = rng.uniform(-J.V_BOUND, J.V_BOUND)
        w = rng.uniform(-J.W_BOUND, J.W_BOUND) if rng.random() < 0.7 else 0.0
        segs.append((t, x, y, a, v, w))
        x, y, a = step(x, y, a, v, w, n)
        t += n

    def pose(s):
        for k in range(len(segs) - 1, -1, -1):
            if s >= segs[k][0]:
                t0, x0, y0, a0, v, w = segs[k]
                return step(x0, y0, a0, v, w, s - t0)
        return segs[0][1:4]
    return pose


def step(x, y, a, v, w, dt):
    if abs(w) < 1e-9:
        return x + v * dt * math.cos(a), y + v * dt * math.sin(a), a
    r = v / w
    return x + r * (math.sin(a + w * dt) - math.sin(a)), y - r * (math.cos(a + w * dt) - math.cos(a)), a + w * dt


def samples(rng, pose, duration, mode):
    t, rows = 0.0, []
    while t <= duration:
        x, y, a = pose(t)
        rows.append([T0 + t, x, y, math.atan2(math.sin(a), math.cos(a)), 0.0, 0.0])
        if mode == 'dense':
            t += 0.02
        elif mode == 'gappy':
            t += 0.02 if rng.random() > 0.05 else rng.uniform(0.1, J.MAX_GAP_S - 0.001)
        else:
            t += rng.uniform(0.01, J.MAX_GAP_S - 0.001)
    return rows


def true_min(pose, duration, box, outline):
    segs = box_segments(box[0], box[1], HALF)
    best = math.inf
    for t in np.arange(0.0, duration + 1e-9, 0.004):
        x, y, a = pose(t)
        if abs(x - box[0]) <= HALF and abs(y - box[1]) <= HALF:
            return 0.0
        if math.hypot(x - box[0], y - box[1]) < J.APPROACH_M:
            best = min(best, float(distances(segs, x, y, a, outline).min()))
    return best


def near_box(rng, pose, duration):
    """궤적 가까이에 상자를 놓는다(경계 근처가 많이 나오게)."""
    t = rng.uniform(0, duration)
    x, y, a = pose(t)
    side = a + rng.choice((-1, 1)) * math.pi / 2 + rng.uniform(-0.4, 0.4)
    reach = 0.115 + HALF + rng.uniform(-0.02, 0.06)
    return (x + reach * math.cos(side), y + reach * math.sin(side))


def run(seeds):
    results = {}

    def check(name, ok, info):
        r = results.setdefault(name, {'cases': 0, 'fail': 0, 'examples': []})
        r['cases'] += 1
        if not ok:
            r['fail'] += 1
            if len(r['examples']) < 3:
                r['examples'].append(info)

    stats = {'PASS': 0, 'UNCERTAIN_GAP': 0, 'NEAR': 0, 'CONTACT': 0, 'OTHER': 0}
    for seed in range(seeds):
        rng = random.Random(seed)
        pose = trajectory(rng)
        mode = rng.choice(('dense', 'gappy', 'sparse'))
        rows = samples(rng, pose, 6.0, mode)
        t1 = rows[-1][0]
        box = near_box(rng, pose, 6.0)
        r = J.evaluate((rows, None), box, HALF, T0, t1)
        ok = J.check_ok(r)
        stats['PASS' if ok else r['status'] if r['status'] in stats else 'OTHER'] += 1
        if ok:
            truth = min(true_min(pose, t1 - T0, box, o) for o in OUTLINES.values())
            check('no_false_pass', truth > J.CLEAR_MIN_M - 1e-6, {'seed': seed, 'mode': mode, 'true_min': truth, 'judged': r['separation_m']})
        else:
            check('no_false_pass', True, None)
        # 평행이동 불변(JUMP 한도 등 좌표 의존이 없어야 한다)
        dx, dy = rng.uniform(-30, 30), rng.uniform(-30, 30)
        moved = [[q[0], q[1] + dx, q[2] + dy, q[3], 0.0, 0.0] for q in rows]
        r2 = J.evaluate((moved, None), (box[0] + dx, box[1] + dy), HALF, T0, t1)
        same = r2['status'] == r['status'] and (r['separation_m'] is None) == (r2['separation_m'] is None) \
            and (r['separation_m'] is None or abs(r['separation_m'] - r2['separation_m']) < 1e-7)
        check('translation_invariant', same, {'seed': seed, 'a': [r['status'], r['separation_m']], 'b': [r2['status'], r2['separation_m']]})
        # 망가진 입력은 PASS 아님
        k = rng.randrange(len(rows))
        bad = [list(q) for q in rows]
        what = rng.choice(('nan', 'inf', 'back', 'jump', 'cut_tail', 'cut_head', 'hole', 'no_end', 'few'))
        t_end = t1
        if what in ('nan', 'inf'):
            bad[k][rng.choice((1, 2, 3))] = float(what)
        elif what == 'back':
            bad[k][0] = bad[max(k - 1, 0)][0] - 1.0
        elif what == 'jump':
            bad[k][1] += rng.uniform(0.2, 5) * rng.choice((-1, 1))
        elif what == 'cut_tail':
            bad = [q for q in bad if q[0] < t1 - J.MAX_GAP_S - 0.05]
        elif what == 'cut_head':
            bad = [q for q in bad if q[0] > T0 + J.MAX_GAP_S + 0.05]
        elif what == 'hole':
            a = rng.uniform(T0 + 0.6, t1 - 1.5)
            bad = [q for q in bad if not a < q[0] < a + J.MAX_GAP_S + 0.05]
        elif what == 'no_end':
            t_end = None
        else:
            bad = bad[:J.MIN_SAMPLES - 1]
        # read_gt의 규칙(비유한·역행)은 파일 읽기에서 거부하므로, 여기서도 같은 경로를 거친다.
        import tempfile, os
        text = ''.join(','.join(repr(v) for v in q) + '\n' for q in bad)
        f = Path(os.environ['D5_TEST_TMP']) / ('bad_%d.csv' % (seed % 50))
        f.write_text(text)
        r3 = J.evaluate(J.read_gt(f), box, HALF, T0, t_end)
        check('broken_input_never_pass', not J.check_ok(r3), {'seed': seed, 'what': what, 'result': r3['status']})
        # 상자를 더 멀리: 보고 간격이 줄지 않는다(접근 범위 안에서)
        mid = rows[len(rows) // 2]
        away = (box[0] - mid[1], box[1] - mid[2])
        n = math.hypot(*away) or 1.0
        far = (box[0] + away[0] / n * 0.5, box[1] + away[1] / n * 0.5)
        r4 = J.evaluate((rows, None), far, HALF, T0, t1)
        if r['separation_m'] is not None and r4['separation_m'] is not None:
            truth_near = min(true_min(pose, t1 - T0, box, o) for o in OUTLINES.values())
            truth_far = min(true_min(pose, t1 - T0, far, o) for o in OUTLINES.values())
            if truth_far >= truth_near:                       # 진짜 거리가 늘어난 경우만
                check('farther_box_not_closer', r4['separation_m'] >= r['separation_m'] - 0.02,
                      {'seed': seed, 'near': r['separation_m'], 'far': r4['separation_m']})
    # 임의 사전: 정해진 형식이 아니면 PASS 아님
    rng = random.Random(10 ** 6)
    values = [None, 0, 0.0, -1, 0.01, 0.02, float('nan'), float('inf'), 'CLEAR', '', [], {}]
    for i in range(seeds * 5):
        d = {}
        if rng.random() < 0.8:
            d['status'] = rng.choice(['CLEAR', 'NEAR', 'CONTACT', 'DATA_INVALID', None, 'clear', 0])
        if rng.random() < 0.8:
            d['separation_m'] = rng.choice(values[:8])
        if rng.random() < 0.7:
            d['outlines'] = rng.choice([{}, {'sim': {'status': 'CLEAR'}}, {'sim': {'status': 'CLEAR'}, 'real': {'status': rng.choice(['CLEAR', 'NEAR'])}}])
        try:
            ok = J.check_ok(rng.choice([d, d, d, None]))
        except Exception as exc:                              # 판정 함수가 예외를 내면 통과로 처리되지는 않지만 기록한다
            check('check_ok_no_exception', False, {'input': repr(d), 'exc': repr(exc)})
            continue
        check('check_ok_no_exception', True, None)
        if ok:
            good = d.get('status') == 'CLEAR' and isinstance(d.get('separation_m'), float) and d['separation_m'] > 0.01 \
                and set(d.get('outlines', {})) == {'sim', 'real'} and all(v['status'] == 'CLEAR' for v in d['outlines'].values())
            check('check_ok_only_exact_form', good, {'input': repr(d)})
    return results, stats


if __name__ == '__main__':
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 400
    results, stats = run(n)
    print(json.dumps({'harness': H.name, 'seeds': n, 'judged': stats, 'properties': results}, ensure_ascii=False, indent=1))
    sys.exit(1 if any(r['fail'] for r in results.values()) else 0)
