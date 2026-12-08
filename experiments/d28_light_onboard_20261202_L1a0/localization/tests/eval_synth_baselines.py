#!/usr/bin/env python3
"""[Claude-06] 합성(참값): Wheel+IMU EKF(numpy 근사, ekf_light.yaml과 같은 입력·분산) vs 기존 ICP vs guard 후보 vs p2l+gyro. 끝 위치·방향 오차.
바퀴 = 참 속도 + 잡음(헛바퀴 각본은 참과 다름), 자이로 = 참 + 바이어스·잡음. 설치·ROS 없음."""
import json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'd25_icp_ekf_20261201_C6i1/ekf'))
import ekf_dt as E, filt, icp_lib as L, data      # noqa: E402
import icp_harness as H                           # noqa: E402

NAMES = ['room_normal', 'room_stopgo', 'room_spin', 'room_arc', 'corr_normal', 'doors_normal', 'longwall_normal', 'room_slip_full', 'room_slip50', 'corr_slip_full', 'lidar_person_alongside', 'lidar_bigblock']
res = {}
for name in NAMES:
    for seed in range(3):
        scans, truth, imu, wheel, (tt, P, V) = E.generate(name, seed)
        ex, ey = np.interp(scans[-1].t - 100, tt, P[:, 0]), np.interp(scans[-1].t - 100, tt, P[:, 1]); ea = np.interp(scans[-1].t - 100, tt, P[:, 2])
        out = {}
        f = filt.Filt()
        ev = [(w[0], 0, (w[1], 0.0)) for w in wheel] + [(a, 1, b) for a, b in imu if 100 <= a <= scans[-1].t]
        for t, k, v in sorted(ev, key=lambda e: (e[0], e[1])):
            if t > scans[-1].t:
                break
            f.update(t, [3, 4], list(v), [9e-4, 1e-4]) if k == 0 else f.update(t, [5], [v], [4e-4])
        f.predict(scans[-1].t)
        out['wheel_imu'] = (f.s[0], f.s[1], f.s[2])
        for which in ('orig', 'cand'):
            n, o, _ = H.run(which, scans)
            out[which] = (o[-1][1], o[-1][2], o[-1][3]) if o else (0, 0, 0)
        od = L.Odom(**L.VARIANTS['p2l_gyro']); prev = None
        for s in scans:
            q = od.step(s.t, s, data.gyro_between(imu, prev, s.t) if prev is not None else None)
            if q is None:
                continue
            prev = s.t; last = q
        out['p2l_gyro'] = (last['x'], last['y'], last['yaw'])
        for k, (x, y, a) in out.items():
            res.setdefault((name, k), []).append((math.hypot(x - ex, y - ey), abs(math.degrees(math.atan2(math.sin(a - ea), math.cos(a - ea))))))
    print('%-22s ' % name + ' | '.join('%s %.3f m %.1f°' % (k, np.median([m[0] for m in res[(name, k)]]), np.median([m[1] for m in res[(name, k)]])) for k in ('wheel_imu', 'orig', 'cand', 'p2l_gyro')), flush=True)
json.dump({'|'.join(k): v for k, v in res.items()}, open(sys.argv[1], 'x'))
