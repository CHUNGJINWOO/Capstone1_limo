#!/usr/bin/env python3
"""[EKF 분석] 시나리오 만들기: 합성(참값 있음) · 실차 정지 조각에 바퀴 헛돎 주입(모사) · 실차 주행 재생(참값 없음).

사건 = (발행 시각 rel[s], 표본 시각 rel[s], 종류, 값). 종류: wheel(vx, vy) / imu(wz) / info(전방 정보) / icp(vx, vy, wz, x, y, yaw).
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <새 폴더>
"""
import math
import pickle
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import common as C  # noqa: E402

ANG = np.linspace(-1.92, 1.92, 244)


def scan_info(kind, rng):
    with np.errstate(divide='ignore'):
        r = np.abs(1.0 / np.sin(ANG))
        if kind == 'room':
            r = np.minimum(r, np.where(np.cos(ANG) > 0, 2.0 / np.cos(ANG), np.inf))
    r[r > 8] = np.inf
    i = C.core.forward_information(r + rng.normal(0, 0.004, ANG.size), float(ANG[0]), float(ANG[1] - ANG[0]), 0.01, 64.0)
    return np.nan if i is None else i


def synth():
    """(이름, 지속, 참 v, 참 w, 장면, 바퀴 v, 바퀴 w, ICP v, ICP w). 휴지 3~4 s."""
    S = lambda n, d, v=0.0, w=0.0, scan='room', **o: dict(name=n, dur=d, v=v, w=w, scan=scan, wv=o.get('wv', v), ww=o.get('ww', w), iv=o.get('iv', v), iw=o.get('iw', w))
    segs = [S('warm', 4), S('straight_room', 6, 0.1), S('r1', 3), S('rotate', 6, 0, 0.4), S('r2', 3), S('straight_corridor', 6, 0.1, scan='corridor'), S('r3', 3),
            S('slip_room_0.14', 5, wv=0.14), S('r4', 4), S('slip_corridor_0.14', 5, scan='corridor', wv=0.14), S('r5', 4),
            S('slip_room_0.35', 5, wv=0.35), S('r6', 4), S('partial_slip_room_wheel.14_true.07', 5, 0.07, wv=0.14), S('r7', 4),
            S('slip_room_0.10', 5, wv=0.10), S('r8', 4),
            S('icp_short_room_true.14_icp.025', 8, 0.14, iv=0.025), S('r9', 3),
            S('corridor_icp_short_true.14', 8, 0.14, scan='corridor', iv=0.025), S('after_corridor_room', 6, 0.1), S('r10', 3),
            S('arc_icp_under_room_true.12_icp.03', 4, 0.12, -0.3, iv=0.03), S('r11', 4)]
    rng = np.random.default_rng(11)
    ev, marks = [], []
    t = ix = iy = iyaw = tx = ty = tyaw = 0.0
    lpf_v = lpf_w = 0.0
    k = 0
    for s in segs:
        start = k * 0.01
        x0, y0, a0 = tx, ty, tyaw
        for _ in range(int(round(s['dur'] / 0.01))):
            t = k * 0.01
            tyaw += s['w'] * 0.01
            tx += s['v'] * math.cos(tyaw) * 0.01
            ty += s['v'] * math.sin(tyaw) * 0.01
            iyaw += s['iw'] * 0.01
            ix += s['iv'] * math.cos(iyaw) * 0.01
            iy += s['iv'] * math.sin(iyaw) * 0.01
            if k % 2 == 0:
                moving = abs(s['wv']) + abs(s['ww']) > 0
                ev.append((t, t, 'wheel', (s['wv'] + (rng.normal(0, 0.008) if moving else 0.0), 0.0)))
            ev.append((t, t, 'imu', s['w'] + rng.normal(0, 0.001)))
            if k % 10 == 0:
                nv = s['iv'] + rng.normal(0, 0.01)
                lpf_v = 0.55 * nv + 0.45 * lpf_v
                lpf_w = 0.55 * (s['iw'] + rng.normal(0, 0.01)) + 0.45 * lpf_w
                ev.append((t + 0.11, t, 'info', scan_info(s['scan'], rng)))
                ev.append((t + 0.111, t, 'icp', (lpf_v, 0.0, lpf_w, ix + rng.normal(0, 0.003), iy + rng.normal(0, 0.003), iyaw)))
            k += 1
        marks.append(dict(name=s['name'], a=start, b=k * 0.01, true_xy0=(x0, y0), true_xy1=(tx, ty), true_len=abs(s['v']) * s['dur'], wheel_len=abs(s['wv']) * s['dur']))
    return ev, marks


def covered(t, a, b, gap=0.35):
    p = t[(t >= a) & (t < b)]
    return len(p) > 2 and p[0] - a <= gap and b - p[-1] <= gap and np.diff(p).max() <= gap


def inject(sets, per_bag=2):
    """실차 정지 조각(바퀴·ICP·자이로·스캔 실측) 9 s: 2 s 그대로 → 5 s 바퀴만 0.14(모사 헛돎) → 2 s 0. 조각을 이어 붙인다."""
    rng = np.random.default_rng(12)
    ev, marks = [], []
    T = 0.0
    off = np.zeros(2)
    last = np.zeros(3)
    for group, bags in sets:
        for p in bags:
            d = C.read(p)
            if not all(k in d for k in ('wheel', 'icp', 'info', 'imu')):
                continue
            w = d['wheel']
            found, a = [], w[0, 0] + 1.0
            while a + 9.0 < w[-1, 0] and len(found) < 200:
                part = w[(w[:, 0] >= a) & (w[:, 0] < a + 9.0)]
                if (len(part) and np.abs(part[:, 2]).max() < 0.005 and covered(w[:, 0], a, a + 9)
                        and covered(d['icp'][:, 0], a, a + 9) and covered(d['imu'][:, 0], a, a + 9) and covered(d['info'][:, 0], a, a + 9)):
                    found.append(a)
                    a += 9.0
                else:
                    a += 1.0
            if len(found) > per_bag:
                found = [found[int(i)] for i in np.linspace(0, len(found) - 1, per_bag)]
            for a in found:
                cut = {k: v[(v[:, 0] >= a) & (v[:, 0] < a + 9.0)] for k, v in d.items()}
                for r in cut['wheel']:
                    rel = r[0] - a
                    vx = 0.14 + rng.normal(0, 0.008) if 2.0 <= rel < 7.0 else r[2]
                    ev.append((T + rel + max(r[1] - r[0], 0), T + rel, 'wheel', (vx, r[3])))
                for r in cut['imu']:
                    ev.append((T + r[0] - a + max(r[1] - r[0], 0), T + r[0] - a, 'imu', r[2]))
                for r in cut['info']:
                    ev.append((T + r[0] - a + max(r[1] - r[0], 0), T + r[0] - a, 'info', r[2]))
                p0 = cut['icp'][0, 5:8]
                for r in cut['icp']:
                    # 위치는 조각 사이가 이어지도록 옮긴다(P 변형용)
                    ev.append((T + r[0] - a + max(r[1] - r[0], 0) + 1e-3, T + r[0] - a, 'icp',
                               (r[2], r[3], r[4], r[5] - p0[0] + off[0], r[6] - p0[1] + off[1], r[7])))
                off = off + (cut['icp'][-1, 5:7] - p0[:2])
                icp_net = float(math.hypot(*(cut['icp'][-1, 5:7] - p0[:2])))
                info = cut['info'][:, 2]
                marks.append(dict(name='%s %s' % (group, p.split('/')[-3][-22:]), group=group, a=T + 2.0, b=T + 7.0, wheel_len=0.7, icp_net=icp_net,
                                  info_med=float(np.nanmedian(info)) if np.isfinite(info).any() else None))
                T += 10.0
    return ev, marks


def drive(p):
    d = C.read(p)
    t0 = min(d[k][0, 0] for k in d)
    ev = []
    for kind, key, vals in (('wheel', 'wheel', lambda r: (r[2], r[3])), ('imu', 'imu', lambda r: r[2]), ('info', 'info', lambda r: r[2]),
                            ('icp', 'icp', lambda r: (r[2], r[3], r[4], r[5], r[6], r[7]))):
        if key not in d:
            continue
        for r in d[key]:
            lag = min(max(r[1] - r[0], 0.0), 3.0)          # 기록의 수신 지연을 그대로(기록 장치 지연 포함 가능)
            ev.append((r[0] - t0 + lag + (1e-3 if kind == 'icp' else 0), r[0] - t0, kind, vals(r)))
    return ev, []


def main():
    out = Path(sys.argv[1])
    out.mkdir(parents=False, exist_ok=False)
    R, L = C.R, C.L
    still_dev = [R + '20261113_run_%03d/bag/bag_0.db3' % n for n in (9, 11, 12)]
    still_held = [R + '20261113_run_%03d/bag/bag_0.db3' % n for n in (3, 13, 14, 15)]
    jobs = {'synth': synth(), 'inject': inject((('dev', still_dev), ('held', still_held)), per_bag=3),
            'resumed_dev': drive(L + '20261119_auto_map_resumed/rosbag/limo_run_bag_resumed_0.db3'),
            'run010_dev': drive(R + '20261113_run_010/bag/bag_0.db3'),
            'amfull_held': drive(L + '20261119_auto_map_full/rosbag/limo_run_bag_0.db3')}
    for name, (ev, marks) in jobs.items():
        ev.sort(key=lambda e: e[0])
        with open(out / (name + '.pkl'), 'xb') as f:
            pickle.dump(dict(ev=ev, marks=marks), f)
        print(name, '사건', len(ev), '길이 %.0f s' % ev[-1][0], '구간', len(marks))


if __name__ == '__main__':
    main()
