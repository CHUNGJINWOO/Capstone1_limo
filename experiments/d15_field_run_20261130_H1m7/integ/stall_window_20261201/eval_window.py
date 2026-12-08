"""[12-01 오프라인 비교] STALL의 LiDAR 속도를 '최근 3개 표본(약 0.2 s)' 대신 시간 창으로 재면 어떻게 되는가.

문턱 0.025 m/s와 확인 시간 1.5 s는 바꾸지 않는다. 안전 노드는 수정하지 않고 계산만 한다(rosbag 읽기 전용).
지표
  static : 서 있는 구간의 모든 시작점에서 5 s 안에 감지 조건이 성립하지 않는 비율(미감지), 지연
  moving : 바퀴 |vx|>=0.06인 구간에서 조건이 1.5 s 이어진 횟수(오탐 후보)와 '미만' 표본 비율
  onset  : 실차 이동 구간 뒤에 같은 방식 실차 정지 잡음을 이어 붙인 모사. 이어 붙인 시각부터의 감지 지연
한계: 정지 기록은 바퀴가 헛도는 진동이 없다. onset은 이어 붙인 모사다. 바퀴 odom은 참값이 아니다.
사용: python3 -s -B eval_window.py --static <bag> ... [--assume-stationary <bag> ...] --moving <bag> ...
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'field'))
import stall_site_check as S  # noqa: E402

WINDOWS = (None, 0.5, 0.8, 1.0, ('min', 0.8))   # None = 현재 노드(maxlen=3), ('min', W) = 현재와 창 속도 중 작은 값(감지가 현재보다 늦어질 수 없음)
THR, HOLD = S.STALL_SPEED, S.CONFIRM_S


def speeds(track, window):
    """track: [(t, x, y, vx)] → [(t, speed)]"""
    if window is None:
        return S.lidar_speeds(track)
    if isinstance(window, tuple):
        return [(t, min(a, b)) for (t, a), (_, b) in zip(S.lidar_speeds(track), speeds(track, window[1]))]
    out, j = [], 0
    for i, (t, x, y, vx) in enumerate(track):
        while t - track[j][0] > window + 0.05:
            j += 1
        t0, x0, y0, _ = track[j]
        out.append((t, math.hypot(x - x0, y - y0) / (t - t0) if t - t0 > 0.04 else abs(vx)))
    return out


def segments(mask, times, max_gap=0.45):
    seg = []
    for i, m in enumerate(mask):
        if m and (not seg or times[i] - times[seg[-1]] <= max_gap):
            seg.append(i)
        else:
            if len(seg) > 1:
                yield seg
            seg = [i] if m else []
    if len(seg) > 1:
        yield seg


def wheel_mask(track, wheel, predicate):
    wt = np.array([w[0] for w in wheel])
    out = []
    for t, *_ in track:
        k = min(int(np.searchsorted(wt, t)), len(wheel) - 1)
        out.append(bool(abs(wt[k] - t) <= 0.3 and predicate(wheel[k][1], wheel[k][2])))
    return out


def load(path):
    data = S.read_bag(path)
    stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    track = sorted((stamp(m), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x) for m in data['/odometry/lidar_odom'])
    wheel = sorted((stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z) for m in data['/odom'])
    return track, wheel


def static_stats(tracks):
    """tracks: [(track, mask)]"""
    for window in WINDOWS:
        delays, high, n = [], 0, 0
        for track, mask in tracks:
            sp = speeds(track, window)
            for seg in segments(mask, [s[0] for s in sp]):
                part = [sp[i] for i in seg]
                high += sum(v >= THR for _, v in part)
                n += len(part)
                delays += S.detection_delays(part)
        hit = np.array([d for d in delays if d is not None])
        yield window, n, high / max(n, 1), len(delays), 1 - len(hit) / max(len(delays), 1), \
            (np.median(hit), np.percentile(hit, 95)) if hit.size else (float('nan'),) * 2


def moving_stats(tracks):
    for window in WINDOWS:
        n = low = events = 0
        longest = 0.0
        for track, mask in tracks:
            sp = speeds(track, window)
            for seg in segments(mask, [s[0] for s in sp]):
                start, counted = None, False
                for i in seg:
                    t, v = sp[i]
                    n += 1
                    if v < THR:
                        low += 1
                        start = t if start is None else start
                        longest = max(longest, t - start)
                        if t - start >= HOLD and not counted:
                            events += 1
                            counted = True
                    else:
                        start, counted = None, False
        yield window, n, low / max(n, 1), events, longest


def onset_stats(moving, static, lead=30, tail=80, step=40):
    """이동 3 s(30표본) 뒤에 정지 잡음 8 s를 이어 붙이고, 이음 시각부터 감지까지의 지연을 잰다."""
    pieces_m = [[t[i] for i in seg][k:k + lead] for t, mask in moving for seg in segments(mask, [s[0] for s in t])
                for k in range(0, max(len(seg) - lead, 0), step)]
    pieces_s = [[t[i] for i in seg][k:k + tail] for t, mask in static for seg in segments(mask, [s[0] for s in t])
                for k in range(0, max(len(seg) - tail, 0), tail * 3)]
    if not pieces_m or not pieces_s:
        return
    rng = np.random.default_rng(1)
    pairs = [(pieces_m[rng.integers(len(pieces_m))], pieces_s[rng.integers(len(pieces_s))]) for _ in range(600)]
    for window in WINDOWS:
        delays = []
        for m, s in pairs:
            t_end, x_end, y_end = m[-1][0], m[-1][1], m[-1][2]
            joined = list(m) + [(t_end + 0.1 + (row[0] - s[0][0]), x_end + row[1] - s[0][1], y_end + row[2] - s[0][2], row[3]) for row in s]
            sp = speeds(joined, window)
            onset, start, found = joined[len(m)][0], None, None
            for t, v in sp:
                if v < THR:
                    start = t if start is None else start
                    if t >= onset and t - max(start, 0) >= HOLD:
                        found = max(t - onset, 0.0)
                        break
                else:
                    start = None
            delays.append(found if found is not None and found <= 5.0 else None)
        hit = np.array([d for d in delays if d is not None])
        yield window, len(delays), 1 - len(hit) / len(delays), (np.median(hit), np.percentile(hit, 95)) if hit.size else (float('nan'),) * 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--static', nargs='*', default=[])
    ap.add_argument('--assume-stationary', nargs='*', default=[])
    ap.add_argument('--moving', nargs='*', default=[])
    a = ap.parse_args()
    still, moving = [], []
    for path in a.assume_stationary:
        track, _ = load(path)
        still.append((track, [True] * len(track)))
    for path in dict.fromkeys(a.static + a.moving):
        try:
            track, wheel = load(path)
        except RuntimeError:
            print('OPEN_FAILED', path)
            continue
        if not track or not wheel:
            print('NO_DATA', path)
            continue
        if path in a.static:
            still.append((track, wheel_mask(track, wheel, lambda v, w: abs(v) < 0.005 and abs(w) < 0.01)))
        if path in a.moving:
            moving.append((track, wheel_mask(track, wheel, lambda v, w: abs(v) >= 0.06)))
    name = lambda w: '현재(3표본)' if w is None else ('최소(현재,%.1f)' % w[1] if isinstance(w, tuple) else '창 %.1f s' % w)
    print('[static] 창 | 표본 | >=0.025 | 시작점 | 5 s 미감지 | 지연 p50/p95')
    for w, n, high, k, miss, d in static_stats(still):
        print('  %-10s | %6d | %5.1f%% | %6d | %5.1f%% | %.2f/%.2f' % (name(w), n, 100 * high, k, 100 * miss, *d))
    print('[moving] 창 | 표본 | <0.025 | 1.5 s 지속 횟수 | 최장[s]')
    for w, n, low, events, longest in moving_stats(moving):
        print('  %-10s | %6d | %5.1f%% | %3d | %.2f' % (name(w), n, 100 * low, events, longest))
    print('[onset]  창 | 모사 수 | 5 s 미감지 | 지연 p50/p95')
    for w, n, miss, d in onset_stats(moving, still):
        print('  %-10s | %4d | %5.1f%% | %.2f/%.2f' % (name(w), n, 100 * miss, *d))


if __name__ == '__main__':
    main()
