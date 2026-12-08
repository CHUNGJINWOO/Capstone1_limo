"""[Claude-06] 중간 스캔 1개의 이상(각도 증분 0, 전부 같은 거리)이 이후를 망가뜨리는지 전수. 170 스캔 전체."""
import math
import numpy as np
from types import SimpleNamespace
import icp_stub as H
S, T = H.scans()


def run(idx, edit):
    H.OVERRIDE.clear(); n = H.N.LidarScanMatcherOdomNode()
    for i, s in enumerate(S):
        m = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=int(s.t), nanosec=int((s.t % 1) * 1e9))), ranges=s.ranges.copy(), angle_min=s.angle_min,
                            angle_increment=s.angle_increment, range_min=s.range_min, range_max=s.range_max)
        if i == idx:
            edit(m)
        with np.errstate(all='ignore'):
            n.on_scan(m)
    p = n.pub_odom.msgs
    xy = np.array([[o.pose.pose.position.x, o.pose.pose.position.y, o.twist.twist.linear.x, o.twist.twist.linear.y] for o in p])
    return xy, [m.data[3] for m in n.pub_lat.msgs]


true_end = T[-1, 0] - T[0, 0]
clean, _ = run(-1, None)
print('대조: 끝 x %.3f y %.3f (참 x %.3f)' % (clean[-1, 0], clean[-1, 1], true_end))
for name, edit in (('angle_increment=0', lambda m: setattr(m, 'angle_increment', 0.0)),
                   ('전부 0.16 m', lambda m: setattr(m, 'ranges', np.full(242, 0.16, np.float32))),
                   ('전부 1.0 m', lambda m: setattr(m, 'ranges', np.full(242, 1.0, np.float32))),
                   ('angle_min=+1.0 rad 오류', lambda m: setattr(m, 'angle_min', m.angle_min + 1.0))):
    broken = []; jumps = []; frozen = 0
    for idx in range(5, 150, 5):
        xy, inl = run(idx, edit)
        err = math.hypot(xy[-1, 0] - true_end, xy[-1, 1])
        if err > 0.2:
            broken.append((idx, round(err, 2))); frozen += float(np.median(inl[-20:])) < 100
        jumps.append(np.abs(xy[:, 2:4]).max())
    print('%-22s 29개 삽입 위치 중 끝 오차>0.2 m: %2d개 (그중 끝까지 inlier<100: %d) | 최대 |v| %.2f m/s | 예 %s' % (name, len(broken), frozen, max(jumps), broken[:4]))
