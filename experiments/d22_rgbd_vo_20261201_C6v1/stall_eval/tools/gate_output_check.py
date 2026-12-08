#!/usr/bin/env python3
"""[12-01] 원 기록의 Safety Gate 출력(/cmd_vel)이 입력(/cmd_vel_raw)대로 나갔는지: (1) 개발 기록의 회전 규칙 구간, (2) 분리 주행 기록의 노출 시간.
출력이 0 이면 로봇은 구동 명령을 받지 않았으므로 그 구간의 '걸림 판정'은 재생 산물이다. 읽기 전용.
사용(stall_eval, ROS source 뒤): python3 -s -B tools/gate_output_check.py"""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import dev_signals as S
import os
os.chdir(Path(__file__).resolve().parents[4])
EP = {'20261113_run_020': [(64.5, .7), (69.7, .65), (80.2, .35)], 'auto_map_02': [(25.6, .5), (28.3, .6)],
      'full_03': [(115.9, 0.0), (118.2, .05)], 'auto_map_resumed': [(73.4, 5.25)]}
print('(1) 개발 회전 구간: [t-1.5, t+지속] 의 평균 |명령 wz|, |원 출력 wz|, 출력이 0 인 시간 비율')
for p in S.DEV:
    for key, eps in EP.items():
        if key in p:
            d = S.read(p)
            c, o = d['/cmd_vel_raw'], d['/cmd_vel']
            for t, dur in eps:
                a, b = c[0, 0] + t - 1.5, c[0, 0] + t + dur + 0.05
                C, O = S.seg(c, a, b), S.seg(o, a, b)
                z = np.mean((np.abs(O[:, 1]) < 1e-3) & (np.abs(O[:, 2]) < 1e-3)) if len(O) else np.nan
                print('  %-18s t=%.1f  명령 %.3f  출력 %.3f (v %.3f)  출력0 비율 %.2f' % (key, t, np.mean(np.abs(C[:, 2])), np.mean(np.abs(O[:, 2])) if len(O) else np.nan, np.mean(np.abs(O[:, 1])) if len(O) else np.nan, z))
print('(2) 분리 주행 기록: 명령이 있는 시간 가운데 원 출력이 0 이 아닌 시간')
H = 'local_data/'
for name, p in (('auto_map_full', H + 'raw_results/limo_runs/20261119_auto_map_full/rosbag/limo_run_bag_0.db3'),
                ('run_021', H + 'robot_originals_20261122/limo-real-auto-mapping__20261113_run_021/bag/bag_0.db3')):
    d = S.read(p)
    c, o, l = d['/cmd_vel_raw'], d['/cmd_vel'], d['/scan']
    cnt = dict(fwd=0.0, fwd_out=0.0, rot=0.0, rot_out=0.0)
    last = None
    for t in np.arange(c[0, 0], c[-1, 0], 0.02):
        k = np.searchsorted(c[:, 0], t, side='right') - 1
        j = np.searchsorted(o[:, 0], t + 0.05, side='right') - 1
        if k < 0 or t - c[k, 0] > 0.25:
            continue
        ov = o[j] if j >= 0 and t - o[j, 0] <= 0.3 else np.zeros(3)
        if c[k, 1] >= 0.075:
            cnt['fwd'] += .02; cnt['fwd_out'] += .02 * (abs(ov[1]) >= 0.05)
        if abs(c[k, 2]) >= 0.2:
            cnt['rot'] += .02
            if abs(ov[2]) >= 0.1:
                cnt['rot_out'] += .02; last = t
    print(' ', name, {k: round(v, 1) for k, v in cnt.items()}, '| 마지막 회전 출력: 첫 scan 뒤', None if last is None else round(last - l[0, 0], 1), 's')
