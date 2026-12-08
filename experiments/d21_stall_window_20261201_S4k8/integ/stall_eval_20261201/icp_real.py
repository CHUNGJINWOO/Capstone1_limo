"""[12-01 연구] 실차 /scan 재생: 대응점 처리 변형별 STALL 입력·게이트 정지 확인·이동 추정, 제거 점 분포와 Hessian 관측성.

rosbag 읽기 전용. 바퀴 odom은 참값이 아니라 비교 기준일 뿐이다(미끄러짐 가능).
사용: python3 -s -B icp_real.py <d15 stall_window> <배포 판 소스> <bag> ...
"""
import math
import sys
from pathlib import Path

import numpy as np
import rclpy

sys.path.insert(0, sys.argv[1])
sys.path.insert(0, str(Path(sys.argv[1]).resolve().parent / 'field'))
sys.path.insert(0, sys.argv[2])
sys.path.insert(0, str(Path(__file__).resolve().parent))
import eval_window as E  # noqa: E402
import icp_variants as V  # noqa: E402
import trim_real as T  # noqa: E402  (bag 읽기)

STILL = lambda v, w: abs(v) < 0.005 and abs(w) < 0.01
FWD = lambda v, w: abs(v) >= 0.06


def gate_still_share(track, mask):
    """게이트 정지 확인(|v|<0.01·|w|<0.02가 1 s)이 성립해 있는 시간 비율. track: [(t,x,y,vx,wz,vy)]"""
    ok = total = 0
    for seg in E.segments(mask, [r[0] for r in track]):
        since = None
        for i in seg:
            t, _, _, vx, wz, vy = track[i]
            since = (since if since is not None else t) if math.hypot(vx, vy) < 0.01 and abs(wz) < 0.02 else None
            if t - track[seg[0]][0] >= 1.0:
                total += 1
                ok += since is not None and t - since >= 1.0
    return ok / total if total else float('nan'), total


def main(paths):
    rclpy.init()
    data = {v: {'still': [], 'moving': [], 'ratio': [], 'gate': []} for v in V.VARIANTS}
    windows = []           # (1 s 창 LiDAR/바퀴 비, 전방 정보, λmin, σ) — trim85
    removed = {True: [0, 0], False: [0, 0]}
    for path in paths:
        try:
            scans, wheel = T.load(path)
        except RuntimeError as exc:
            print('OPEN_FAILED', path, str(exc)[:50])
            continue
        if len(scans) < 100 or len(wheel) < 100:
            print('NO_DATA', path)
            continue
        scans = scans[:4000]
        wt = np.array([w[0] for w in wheel])
        for variant in V.VARIANTS:
            node = V.make(variant)
            track = []
            node.pub_odom.publish = lambda m: track.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                                                           m.pose.pose.position.y, m.twist.twist.linear.x, m.twist.twist.angular.z,
                                                           m.twist.twist.linear.y))
            obs = []
            for n, s in enumerate(scans):
                key = node.keyframe_pts
                node.last = None
                node.on_scan(s)
                if variant == 'trim85' and key is not None and node.last is not None and n % 2 == 0:
                    src, used, valid, moved, nn, dist = node.last
                    t = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
                    k = min(int(np.searchsorted(wt, t)), len(wheel) - 1)
                    if abs(wheel[k][1]) >= 0.06:
                        nv, okn = V.normals(src)
                        info = okn & (np.abs(nv[:, 0]) > 0.5)
                        for flag in (True, False):
                            m = valid & okn & (info == flag)
                            removed[flag][0] += int((m & ~used).sum())
                            removed[flag][1] += int(m.sum())
                    o = V.observability(key, nn, valid, moved, dist)
                    if o:
                        obs.append((t,) + o)
            node.destroy_node()
            four = [r[:4] for r in track]
            still = E.wheel_mask(four, wheel, STILL)
            moving = E.wheel_mask(four, wheel, FWD)
            data[variant]['still'].append((four, still))
            data[variant]['moving'].append((four, moving))
            data[variant]['gate'].append(gate_still_share(track, still))
            for i in range(2, len(four)):
                if moving[i]:
                    k = min(int(np.searchsorted(wt, four[i][0])), len(wheel) - 1)
                    dt = four[i][0] - four[i - 2][0]
                    if dt > 0.04:
                        data[variant]['ratio'].append(math.dist(four[i - 2][1:3], four[i][1:3]) / dt / abs(wheel[k][1]))
            if variant == 'trim85' and obs:
                o = np.array(obs)
                for seg in E.segments(moving, [r[0] for r in four]):
                    for a in range(0, len(seg) - 10, 10):
                        i, j = seg[a], seg[a + 10]
                        t0, t1 = four[i][0], four[j][0]
                        part = wheel[np.searchsorted(wt, t0):np.searchsorted(wt, t1)]
                        sel = o[(o[:, 0] >= t0) & (o[:, 0] < t1)]
                        if len(part) > 5 and len(sel) >= 3:
                            expect = np.mean([abs(p[1]) for p in part]) * (t1 - t0)
                            windows.append((math.dist(four[i][1:3], four[j][1:3]) / expect, *np.median(sel[:, 1:], axis=0)))
        print('done', path[-48:], len(scans), flush=True)
    E.WINDOWS = (None, ('min', 0.8))
    for variant in V.VARIANTS:
        d = data[variant]
        print('\n== %s' % variant)
        for w, n, high, k, miss, delay in E.static_stats(d['still']):
            print('  정지 %-14s 표본 %6d | >=0.025 %5.1f%% | 5 s 미감지 %5.1f%%' % ('현재' if w is None else '최소(현재,0.8)', n, 100 * high, 100 * miss))
        g = [(s, n) for s, n in d['gate'] if n]
        print('  게이트 정지 확인 성립 비율(정지 표본 가중) %5.1f%%' % (100 * sum(s * n for s, n in g) / max(sum(n for _, n in g), 1)))
        for w, n, low, events, longest in E.moving_stats(d['moving']):
            print('  이동 %-14s 표본 %6d | <0.025 %5.1f%% | 1.5 s 지속 %d | 최장 %.2f s' % ('현재' if w is None else '최소(현재,0.8)', n, 100 * low, events, longest))
        r = np.array(d['ratio'] or [float('nan')])
        print('  이동 LiDAR/바퀴 속도비 p10 %.2f p50 %.2f p90 %.2f | 0.5 미만 %4.1f%%' % (*np.percentile(r, [10, 50, 90]), 100 * np.mean(r < 0.5)))
    t = removed[True][1] + removed[False][1]
    if t:
        print('\n[제거 분포·trim85·전진 중] 정보 점(|n_x|>0.5) 비중 %.1f%% | 제거율 정보 점 %.1f%% / 그 밖 %.1f%%' % (
            100 * removed[True][1] / t, 100 * removed[True][0] / max(removed[True][1], 1), 100 * removed[False][0] / max(removed[False][1], 1)))
    if windows:
        w = np.array(windows)
        bad = w[:, 0] < 0.5
        print('[Hessian·trim85·전진 1 s 창 %d개] LiDAR/바퀴 < 0.5인 창 %d개' % (len(w), bad.sum()))
        for c, name in ((1, '전방 정보/점'), (2, 'λmin/점'), (3, '예측 전방 σ[m]')):
            print('  %-14s 정상 창 p10/p50/p90 %.4f/%.4f/%.4f | 낮은 창 %s' % (name, *np.percentile(w[~bad, c], [10, 50, 90]),
                  '%.4f/%.4f/%.4f' % tuple(np.percentile(w[bad, c], [10, 50, 90])) if bad.sum() >= 5 else '표본 부족'))
    rclpy.shutdown()


if __name__ == '__main__':
    main(sys.argv[3:])
