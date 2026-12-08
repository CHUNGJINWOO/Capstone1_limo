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


def trajectory(rng, duration=6.0, jerky=False):
    """상수 (v, w) 구간을 이은 연속 궤적. 반환: pose(t) 함수. v·w는 판정의 속도 상한 안."""
    segs, t, x, y, a = [], 0.0, 0.0, 0.0, rng.uniform(-math.pi, math.pi)
    while t < duration:
        n = rng.uniform(0.1, 0.35) if jerky else rng.uniform(0.3, 1.5)
        v = rng.uniform(-J.V_BOUND, J.V_BOUND)
        if jerky:                                            # 빠르게 갔다가 돌아온다: 표본 사이에서만 다가가는 경우를 만든다
            v = J.V_BOUND * (1 if len(segs) % 2 == 0 else -1) * rng.uniform(0.7, 1.0)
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
        elif mode == 'jerky':
            t += rng.uniform(0.2, J.MAX_GAP_S - 0.001)
        else:
            t += rng.uniform(0.01, J.MAX_GAP_S - 0.001)
    return rows


def true_min(pose, duration, box, outline, step_s=0.004):
    """연속 궤적의 최소 간격(촘촘한 시각, 판정과 같은 접근 범위 안). 자세를 묶어 한 번에 계산한다."""
    poses = np.array([pose(t) for t in np.arange(0.0, duration + 1e-9, step_s)])
    poses = poses[np.hypot(poses[:, 0] - box[0], poses[:, 1] - box[1]) < J.APPROACH_M]
    if not len(poses):
        return math.inf
    if (np.maximum(np.abs(poses[:, 0] - box[0]), np.abs(poses[:, 1] - box[1])) <= HALF).any():
        return 0.0
    segs = box_segments(box[0], box[1], HALF)
    c, s_ = np.cos(poses[:, 2])[:, None], np.sin(poses[:, 2])[:, None]
    out = []
    for i in (0, 2):
        dx, dy = segs[:, i][None, :] - poses[:, 0:1], segs[:, i + 1][None, :] - poses[:, 1:2]
        out += [c * dx + s_ * dy, -s_ * dx + c * dy]
    local = np.stack(out, 2).reshape(-1, 4)
    return float(distances(local, 0.0, 0.0, 0.0, outline).min())


def near_box(rng, pose, duration):
    """두 외형의 진짜 최소 간격이 목표값(-0.01~0.05 m) 근처가 되도록 상자를 옮겨 놓는다(경계 사례를 많이 만든다)."""
    t = rng.uniform(0.5, duration - 0.5)
    x, y, a = pose(t)
    side = a + rng.choice((-1, 1)) * math.pi / 2 + rng.uniform(-0.6, 0.6)
    ux, uy = math.cos(side), math.sin(side)
    target = rng.uniform(-0.01, 0.05)
    reach = 0.115 + HALF + max(target, 0.0)
    for _ in range(5):
        box = (x + reach * ux, y + reach * uy)
        gap = min(true_min(pose, duration, box, o, 0.02) for o in OUTLINES.values())
        if not math.isfinite(gap):
            break
        reach += (max(target, 0.0) - gap) if gap > 0 or target > 0 else -0.01
        reach = min(max(reach, 0.15), 0.75)
    return (x + reach * ux, y + reach * uy)


def run(seeds, only=None):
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
        mode = rng.choice(('dense', 'gappy', 'sparse', 'jerky'))
        pose = trajectory(rng, jerky=mode == 'jerky')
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
        if r['separation_m'] is not None and r4['separation_m'] is not None and seed % 4 == 0:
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


def mutate(name):
    """고의 결함(음성 대조): 속성 시험이 이것을 잡지 못하면 시험이 약한 것이다."""
    if name == 'no_gap_floor':                      # 표본 사이를 모른다는 하한을 없앤다
        J.unseen_s = lambda a, b: 0.0
    elif name == 'old_check_ok':                    # 12-01 이전의 식: 자료 없음·0.0이 통과
        J.check_ok = lambda r: bool(r) and (r.get('separation_m') or 9) > 0.01
    elif name == 'sim_outline_only':                # 실차 크기 외형을 빼먹는다
        original = J._judge_outline
        J._judge_outline = lambda seg, bx, by, half, outline: original(seg, bx, by, half, OUTLINES['sim'])
    else:
        raise SystemExit('알 수 없는 변형')


if __name__ == '__main__':
    n = int(sys.argv[2]) if len(sys.argv) > 2 else 400
    if len(sys.argv) > 3:
        mutate(sys.argv[3])
    results, stats = run(n)
    print(json.dumps({'harness': H.name, 'seeds': n, 'mutation': sys.argv[3] if len(sys.argv) > 3 else None, 'judged': stats,
                      'properties': results}, ensure_ascii=False, indent=1))
    sys.exit(1 if any(r['fail'] for r in results.values()) else 0)
