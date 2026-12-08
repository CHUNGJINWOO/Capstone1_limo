"""baseline 재현 확인: 실기록의 /scan을 넣은 출력과 로봇이 낸 /odometry/lidar_odom 비교."""
import sys, math, numpy as np
sys.path.insert(0, 'experiments/d22_rgbd_vo_20261201_C6v1/ekf_slip/tools'); import common as C
sys.path.insert(0, 'experiments/d25_icp_ekf_20261201_C6i1/icp'); import data, icp_lib as L
for p in [C.DEV_DRIVE[2], C.DEV_DRIVE[4]]:
    scans, imu, odom, icp = data.load(p)
    o = L.Odom()
    mine = {round(s.t, 4): o.step(s.t, s) for s in scans}
    d = [(math.hypot(mine[round(r[0], 4)]['x'] - r[1], mine[round(r[0], 4)]['y'] - r[2]), abs(L.wrap(mine[round(r[0], 4)]['yaw'] - r[3])), mine[round(r[0], 4)]['vx'] - r[4]) for r in icp if mine.get(round(r[0], 4))]
    d = np.array(d); print(p[-60:], 'n', len(d), '위치차 중앙/최대 %.4f %.4f m yaw %.4f %.4f rad vx %.5f' % (np.median(d[:, 0]), d[:, 0].max(), np.median(d[:, 1]), d[:, 1].max(), np.abs(d[:, 2]).max()))
    pairs = [(r[:4], mine[round(r[0], 4)]) for r in icp if mine.get(round(r[0], 4))]; ref = np.array([a for a, _ in pairs]); me = np.array([[a[0], m['x'], m['y'], m['yaw']] for a, m in pairs])
    def rel(a, k):
        A, B = L.T_of(*a[k, 1:4]), L.T_of(*a[k + 10, 1:4]); return np.array(L.se2(np.linalg.inv(A) @ B))
    e = np.array([rel(me, k) - rel(ref, k) for k in range(0, len(ref) - 10)])
    h = np.hypot(e[:, 0], e[:, 1]); print('   1 s 상대 이동 차 중앙/p99/최대 %.5f %.5f %.5f m, yaw 중앙/최대 %.5f %.5f rad, 처음 pose(로봇) %s' % (np.median(h), np.percentile(h, 99), h.max(), np.median(np.abs(e[:, 2])), np.abs(e[:, 2]).max(), np.round(ref[0, 1:4], 4)))
