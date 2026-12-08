#!/usr/bin/env python3
"""[읽기 전용] TF 가 어느 odom 을 따르는지, map→odom 이 수신 순서로 왔다갔다하는지(발행자 둘?) 확인한다. 사용: tfcheck.py <bag.db3> [시작초 끝초]"""
import json, math, sys
import numpy as np
sys.path.insert(0, __file__.rsplit('/', 1)[0])
from drift import *
db = sqlite3.connect('file:%s?mode=ro' % sys.argv[1], uri=True)
tf = read(db, '/tf', TFMessage)
W, E = odom_series(read(db, '/odom', Odometry)), odom_series(read(db, '/odometry/filtered', Odometry))
ob = [(sec(t.header), t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)) for _, m in tf for t in m.transforms
      if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint']
t = np.array([o[0] for o in ob]); y = np.unwrap([o[3] for o in ob])
for name, S in (('wheel', W), ('ekf', E)):
    m = (t > S.t[0]) & (t < S.t[-1])
    d = y[m] - S.at(t[m][0])[2] if False else y[m] - np.interp(t[m], S.t, S.v[:, 2])
    d -= np.round(np.median(d) / (2*math.pi)) * 2*math.pi
    print(f'TF odom->base 와 {name} 의 yaw 차: 중앙값 {math.degrees(np.median(d)):.2f}°, 95% 편차 {math.degrees(np.percentile(np.abs(d-np.median(d)),95)):.2f}°')
print('TF odom->base 발행 수', len(ob), '평균 Hz', round(len(ob)/(t.max()-t.min()), 1))
mo = [(rx, sec(tr.header), tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation)) for rx, m in tf for tr in m.transforms
      if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom']
m = np.array(mo)
back = int((np.diff(m[:, 1]) < -1e-6).sum()); dup = int((np.abs(np.diff(m[:, 1])) < 1e-6).sum())
yaw = np.unwrap(m[:, 4]); jy = np.degrees(np.diff(yaw)); jp = np.linalg.norm(np.diff(m[:, 2:4], axis=0), axis=1)
big = (np.abs(jy) > 3) | (jp > 0.15)
flip = sum(1 for i in np.nonzero(big)[0] for j in np.nonzero(big)[0] if i < j and m[j+1, 0]-m[i+1, 0] < 0.5 and abs(jy[i]+jy[j]) < 0.1 and abs(jp[i]-jp[j]) < 0.01)
print(f'map->odom {len(m)}개 · 평균 {len(m)/(m[-1,0]-m[0,0]):.1f} Hz · header 시각 역행 {back} · 같은 시각 {dup} · 수신 순서 큰 변화 {int(big.sum())} · 0.5초 안에 되돌아감 {flip}')
t0 = m[0, 0]
for i in np.nonzero(big)[0][:40]:
    print(f'  {m[i+1,0]-t0:7.1f}s  yaw {jy[i]:+5.1f}°  이동 {jp[i]:.2f} m  stamp 간격 {m[i+1,1]-m[i,1]:+.3f}')
if len(sys.argv) > 3:
    a, b = map(float, sys.argv[2:4])
    for r in m:
        if a <= r[0]-t0 <= b: print(f'    rx {r[0]-t0:.3f} stamp {r[1]-m[0,1]:.3f} x {r[2]:.3f} y {r[3]:.3f} yaw {math.degrees(r[4]):.2f}')
