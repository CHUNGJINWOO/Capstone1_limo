#!/usr/bin/env python3
"""[Claude-06] robot_localization의 이상치 거부(*_twist_rejection_threshold, Mahalanobis² ≥ n² 거부) 효과: numpy 근사 필터(ekf/filt.py).
현행 후보 full(바퀴 var 9e-4 거부 없음, ICP var 2.5e-3·퇴화 1.0, ICP 거부 5)에서 문턱만 바꾼다. 합성(참값), ROS·ekf_node 없음.
대조: 바퀴 문턱 1e-6(전부 거부) = 바퀴 없음, 1e9 = 거부 없음. 사용: gate_eval.py <seed 수>"""
import json, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'ekf'))
import ekf_dt as E, filt, data

POL = {'full(ICP5)': (None, 5.0), '거부없음': (None, None), '바퀴5': (5.0, 5.0), '바퀴3': (3.0, 5.0), '바퀴5·ICP없음': (5.0, None), '바퀴3·ICP3': (3.0, 3.0),
       'CTL 바퀴전부거부': (0.0, 5.0), 'CTL 바퀴없음': ('nowheel', 5.0), 'CTL 1e9': (1e9, 5.0)}


def fuse(icp, imu, wheel, gw, gi):
    ev = [(w[0], 0, 'w', (w[1], w[2])) for w in wheel] + [(a, 1, 'g', b) for a, b in imu if 100 <= a < 117] + [(r['t'], 2, 'i', r) for r in icp]
    f = filt.Filt(); rec = []; rej = {'w': [0, 0], 'i': [0, 0]}
    for t, _, kind, v in sorted(ev, key=lambda e: (e[0], e[1])):
        if kind == 'w':
            if gw != 'nowheel':
                used = f.update(t, [3, 4], [v[0], 0.0], [9e-4, 1e-4], gate=gw); rej['w'][0] += not used; rej['w'][1] += 1
        elif kind == 'g':
            f.update(t, [5], [v], [4e-4])
        else:
            info = v['info']; degen = info is not None and info < E.C.core.LOW_FORWARD_INFO
            used = f.update(t, [3, 5], [v['vx'], v['wz']], [1.0 if degen else 2.5e-3, 3.6e-3], gate=gi); rej['i'][0] += not used; rej['i'][1] += 1
        rec.append((t - 100, f.s[3]))
    return np.array(rec), rej


E.SC['room_fast_real'] = ('room', E.drive(0.35, 4, 9), None, {})
E.SC['room_fast_real_nolidar'] = ('room', E.drive(0.35, 4, 9), None, {'drop_window': (3.5, 9.5, 1.0)})
names = ['room_fast_real', 'room_fast_real_nolidar', 'room_slip_fast', 'doors_slip_full', 'room_normal']
_unused = ['room_normal', 'room_stopgo', 'room_arc', 'corr_normal', 'doors_normal', 'longwall_normal', 'room_slip_full', 'room_slip_fromstop', 'room_slip50',
         'room_slip30', 'room_slip_fast', 'corr_slip_full', 'doors_slip_full', 'lidar_dropout70', 'lidar_bigblock', 'lidar_person_alongside']
N = int(sys.argv[1]); res = {}
for name in names:
    for seed in range(N):
        scans, truth, imu, wheel, (tt, P, V) = E.generate(name, seed)
        true_len = float(np.trapz(np.abs(V[tt < 17]), tt[tt < 17]))
        for kind in ('base', 'combo'):
            icp = E.run_icp(scans, imu, kind)
            for pol, (gw, gi) in POL.items():
                rec, rej = fuse(icp, imu, wheel, gw, gi)
                flen = float(np.sum(rec[1:, 1] * np.diff(rec[:, 0])))
                res.setdefault((name, kind, pol), []).append((abs(flen - true_len), rej['w'][0] / max(1, rej['w'][1]), rej['i'][0] / max(1, rej['i'][1]), flen))
    for kind in ('base', 'combo'):
        print('%-22s %-5s ' % (name, kind) + ' | '.join('%s %.3f (w%.0f%% i%.0f%%)' % (p, np.median([m[0] for m in res[(name, kind, p)]]),
              100 * np.median([m[1] for m in res[(name, kind, p)]]), 100 * np.median([m[2] for m in res[(name, kind, p)]])) for p in POL if not p.startswith('CTL')), flush=True)
same = all(abs(a[3] - b[3]) < 1e-9 for (n, k, p), v in res.items() if p == 'CTL 1e9' for a, b in zip(v, res[(n, k, 'full(ICP5)')]))
allrej = all(abs(a[3] - b[3]) < 1e-9 and a[1] == 1.0 for (n, k, p), v in res.items() if p == 'CTL 바퀴전부거부' for a, b in zip(v, res[(n, k, 'CTL 바퀴없음')]))
differs = np.mean([abs(res[(n, k, 'CTL 바퀴없음')][0][3] - res[(n, k, 'full(ICP5)')][0][3]) for n in names for k in ('base', 'combo')])
print('대조: 1e9 == full %s | 전부 거부 == 바퀴 없음 %s | 바퀴 없음이 full과 다른 평균 길이 %.3f m' % (same, allrej, differs))
json.dump({'|'.join(k): v for k, v in res.items()}, open(HERE / 'runs' / ('gate_ctl_seed%d.json' % N), 'x'))
