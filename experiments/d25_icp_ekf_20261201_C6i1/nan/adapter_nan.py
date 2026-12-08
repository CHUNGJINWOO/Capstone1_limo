#!/usr/bin/env python3
"""[Claude-06] Claude-04 EKF 후보 어댑터(ekf_adapter_core.py, sha256 e3ee910c934f) 비유한·이상 값 반례. 순수 함수 호출, ROS 없음."""
import hashlib, math, sys
from pathlib import Path
import numpy as np
C = Path('/home/USER_NAME/school/2026-2/Capstone1_limo/experiments/d8_web_rmf_20261130_W8m4/ekf_20261201/cand/candidate/central')
assert hashlib.sha256((C / 'ekf_adapter_core.py').read_bytes()).hexdigest().startswith('e3ee910c934f')
sys.path.insert(0, str(C)); import ekf_adapter_core as core
HERE = Path(__file__).resolve().parent; sys.path.insert(0, str(HERE.parent / 'icp')); import synth
N = 1_000_000_000
BAD = (float('nan'), float('inf'), -float('inf'), 1e308, -1e308, 100.0, 0.7)


def fresh(): return core.Adapter('full')


print('== 값 거부(받으면 "수락") ==')
for v in BAD:
    r = {'wheel.vx': fresh().wheel(N, N, 0, v, 0.0), 'wheel.vy': fresh().wheel(N, N, 0, 0.1, v), 'imu.wz': fresh().imu(N, N, 0, v),
         'icp.vx': fresh().icp(N, N, 0, v, 0.0, 0.0), 'icp.vy': fresh().icp(N, N, 0, 0.1, v, 0.0), 'icp.wz': fresh().icp(N, N, 0, 0.1, 0.0, v)}
    print('  %8s : %s' % (v, ' '.join('%s=%s' % (k, '수락' if x else '거부') for k, x in r.items())))
print('== 퇴화 지표: 계산 불가(None)는 정상으로 취급되는가 ==')
corr = synth.generate('corr_straight', 0)[0][5]
good = dict(ranges=corr.ranges, angle_min=corr.angle_min, angle_increment=corr.angle_increment, range_min=corr.range_min, range_max=corr.range_max)
for name, ch in (('대조: 평행 복도', {}), ('angle_increment=NaN', {'angle_increment': float('nan')}), ('angle_min=inf', {'angle_min': float('inf')}),
                 ('range_min=NaN', {'range_min': float('nan')}), ('ranges 전부 NaN', {'ranges': np.full(242, np.nan)}), ('angle_increment=0', {'angle_increment': 0.0})):
    info = core.forward_information(**dict(good, **ch))
    a = fresh(); a.scan(N, info); out = a.icp(N, N, 0, 0.1, 0.0, 0.0)
    print('  %-22s info=%s → degenerate=%s, ICP vx 분산 %s' % (name, None if info is None else round(info, 4), a.degenerate, out['var_vx']))
a = fresh(); out = a.icp(N, N, 0, 0.1, 0.0, 0.0)
print('  %-22s degenerate=%s, ICP vx 분산 %s, 계수 %s' % ('스캔 자체가 없음', a.degenerate, out['var_vx'], {k: v for k, v in a.counts.items() if 'SCAN' in k}))
print('== OutputGuard ==')
for name, args in (('pose NaN', (N, float('nan'), 0, 0)), ('yaw inf', (N, 0, 0, float('inf'))), ('첫 표본 x=1e300', (N, 1e300, 0, 0))):
    g = core.OutputGuard(); g.health(True, 0.0)
    try:
        print('  %-18s → %s' % (name, g.check(*args, 0.0) or '통과'))
    except Exception as e:
        print('  %-18s → 예외 %s' % (name, type(e).__name__))
