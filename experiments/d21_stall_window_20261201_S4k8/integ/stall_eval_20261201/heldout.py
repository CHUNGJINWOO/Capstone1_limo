"""[12-01] PLAN.md의 1·2번: 평가 기록만으로 기준본·후보 STALL 노드를 재생한다(ROS 통신 없음, rosbag 읽기 전용).

사용(전용 netns, ROS source): python3 -s -B heldout.py <d15 stall_window 폴더> <bag> ...
"""
import sys
from pathlib import Path

import numpy as np
import rclpy

sys.path.insert(0, sys.argv[1])
sys.path.insert(0, str(Path(sys.argv[1]).resolve().parent / 'field'))
import eval_window as E  # noqa: E402
import replay_nodes as R  # noqa: E402

VARIANTS = (('기준본', R.BASE, None), ('후보 0.8', R.CAND, 0.8))
GAP = 0.35


def prepare(track, wheel):
    """track·wheel → [(t, x, y, cmd, v, w)] 연속 조각들."""
    wt = np.array([w[0] for w in wheel])
    pieces, cur = [], []
    for t, x, y, _ in track:
        k = min(int(np.searchsorted(wt, t)), len(wheel) - 1)
        if abs(wt[k] - t) > 0.3:
            row = None
        else:
            v, w = wheel[k][1], wheel[k][2]
            row = (t, x, y, max(abs(v), 0.08) if abs(v) >= 0.02 else 0.0, v, w)
        if row is None or (cur and t - cur[-1][0] > GAP):
            pieces.append(cur)
            cur = []
        if row is not None:
            cur.append(row)
    pieces.append(cur)
    return [p for p in pieces if len(p) >= 30]


def kind(piece, at):
    """래치 직전 1.5 s의 주행 상황."""
    recent = [r for r in piece if at - 1.5 <= r[0] <= at]
    before = [r for r in piece if at - 3.5 <= r[0] < at - 1.5]
    v = np.median([abs(r[4]) for r in recent]) if recent else 0.0
    if any(abs(r[4]) < 0.02 for r in before):
        return '재출발'
    if np.median([abs(r[5]) for r in recent]) >= 0.2:
        return '회전 동반'
    return '직진 저속' if v < 0.09 else '직진'


def exposure(pieces):
    out = {'직진': 0.0, '직진 저속': 0.0, '회전 동반': 0.0, '재출발': 0.0, '정지(명령 0)': 0.0}
    for p in pieces:
        last_stop = -1e9
        for a, b in zip(p, p[1:]):
            dt, v, w = b[0] - a[0], abs(a[4]), abs(a[5])
            if v < 0.02:
                out['정지(명령 0)'] += dt
                last_stop = a[0]
            elif v >= 0.06:
                out['재출발' if a[0] - last_stop <= 2.0 else '회전 동반' if w >= 0.2 else '직진 저속' if v < 0.09 else '직진'] += dt
    return out


def replay(piece, mod, window):
    """한 조각을 끝까지. 래치마다 상황을 적고 새 노드로 이어 간다."""
    events, start = [], 0
    while start < len(piece) - 10:
        rows = piece[start:]
        warm = [(rows[0][0] - 2.0 + k * 0.1, rows[0][1], rows[0][2], 0.0, 0.0) for k in range(20)]
        rig = R.Rig(mod, window)
        latched, seen = rig.run(warm + [(r[0], r[1], r[2], r[3], r[4]) for r in rows])
        assert 0 in seen and not seen & {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED}, ('무효 재생', seen)
        rig.close()
        if latched is None:
            break
        events.append((latched, kind(piece, latched)))
        start = next((i for i, r in enumerate(piece) if r[0] > latched + 3.0), len(piece))
    return events


def main(paths):
    rclpy.init()
    all_pieces, moving, still = [], [], []
    for path in paths:
        try:
            track, wheel = E.load(path)
        except RuntimeError as exc:
            print('OPEN_FAILED', path, str(exc)[:60])
            continue
        if len(track) < 100 or len(wheel) < 100:
            print('NO_DATA', path, len(track), len(wheel))
            continue
        pieces = prepare(track, wheel)
        all_pieces += [(path, p) for p in pieces]
        moving.append((track, E.wheel_mask(track, wheel, lambda v, w: abs(v) >= 0.06)))
        still.append((track, E.wheel_mask(track, wheel, lambda v, w: abs(v) < 0.005 and abs(w) < 0.01)))
        ex = exposure(pieces)
        print('%-60s 조각 %3d | %s' % (path[-60:], len(pieces), ' '.join('%s %.0fs' % kv for kv in ex.items())), flush=True)
    total = {}
    for p in all_pieces:
        for k, v in exposure([p[1]]).items():
            total[k] = total.get(k, 0.0) + v
    print('\n[1 연속 재생] 노출 시간 합:', ' | '.join('%s %.0f s' % kv for kv in total.items()))
    driving = [(path, p) for path, p in all_pieces if any(abs(r[4]) >= 0.06 for r in p)]
    for label, mod, window in VARIANTS:
        counts, detail = {}, []
        for path, piece in driving:
            for at, k in replay(piece, mod, window):
                counts[k] = counts.get(k, 0) + 1
                detail.append('%s t=%.1f %s' % (path.split('/')[-2][-24:], at - piece[0][0], k))
        print('  %-8s 래치 %d %s' % (label, sum(counts.values()), counts))
        for d in detail[:40]:
            print('      ', d)
        sys.stdout.flush()
    pm = [[t[i] for i in seg][k:k + 30] for t, m in moving for seg in E.segments(m, [r[0] for r in t], GAP) for k in range(0, max(len(seg) - 30, 0), 20)]
    ps = [[t[i] for i in seg][k:k + 80] for t, m in still for seg in E.segments(m, [r[0] for r in t], GAP) for k in range(0, max(len(seg) - 80, 0), 160)]
    print('\n[2 걸림 모사] 이동 조각 %d, 정지 조각 %d' % (len(pm), len(ps)))
    if not pm or not ps:
        print('  평가 못 함')
        return
    rng = np.random.default_rng(11)
    pairs = [(pm[rng.integers(len(pm))], ps[rng.integers(len(ps))]) for _ in range(300)]
    results = {}
    for label, mod, window in VARIANTS:
        delays, early = [], 0
        for m, s in pairs:
            samples, onset = R.scenario(m, s)
            rig = R.Rig(mod, window)
            latched, seen = rig.run(samples)
            assert 0 in seen and not seen & {mod.STATE_FAILSAFE_SENSOR_TIMEOUT, mod.STATE_FAILSAFE_ICP_DEGRADED}
            rig.close()
            early += latched is not None and latched < onset
            delays.append(None if latched is None or latched < onset or latched - onset > 5.0 else latched - onset)
        results[label] = delays
        hit = np.array([d for d in delays if d is not None])
        print('  %-8s 300건: 걸림 전 래치 %d | 5 s 미감지 %.1f%% | 지연 p50/p95/max %s' % (
            label, early, 100 * (1 - len(hit) / len(delays)),
            '%.2f/%.2f/%.2f' % (np.median(hit), np.percentile(hit, 95), hit.max()) if hit.size else '-'), flush=True)
    print('  후보가 기준본보다 늦거나 놓친 모사:', sum(1 for b, c in zip(results['기준본'], results['후보 0.8']) if b is not None and (c is None or c > b + 0.021)))
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[2:])
