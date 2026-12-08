#!/usr/bin/env python3
"""[노트북, 읽기 전용] 맵핑 rosbag 에서 바퀴 odom·IMU·EKF·SLAM 보정을 LiDAR 스캔 정합과 비교한다. ROS 그래프에 참여하지 않는다.

사용(ROS setup 을 source 한 셸): drift.py <bag.db3> <새 결과.json>

학습 메모
  * 기준은 LiDAR 이웃 스캔의 점-선 ICP 다. 이것도 추정값이라 '참값'이 아니다: 정합이 약한 구간(잔차·대응점·조건수)은 버린다.
  * 비율 = 다른 센서의 회전(또는 이동) / ICP. 1 에서 벗어난 센서가 지도 틀어짐의 의심 대상이다.
"""
import bisect, json, math, sqlite3, sys
import numpy as np
from scipy.spatial import cKDTree
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

def sec(h): return h.stamp.sec + h.stamp.nanosec * 1e-9
def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
def wrap(a): return (a+math.pi) % (2*math.pi) - math.pi

def read(db, name, cls):
    row = db.execute('select id from topics where name=?', (name,)).fetchone()
    if not row: return []
    return [(t*1e-9, deserialize_message(d, cls)) for t, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (row[0],))]

class Series:
    def __init__(self, t, v):
        o = np.argsort(t); self.t, self.v = np.asarray(t)[o], np.asarray(v)[o]
    def at(self, t): return np.array([np.interp(t, self.t, self.v[:, i]) for i in range(self.v.shape[1])])
    def covers(self, a, b): 
        i, j = bisect.bisect_left(self.t, a), bisect.bisect_right(self.t, b)
        return i > 0 and j < len(self.t) and (j-i < 2 or np.max(np.diff(self.t[i-1:j+1])) < 0.3)

def odom_series(msgs):
    t = [sec(m.header) for _, m in msgs]
    yaw = np.unwrap([yaw_of(m.pose.pose.orientation) for _, m in msgs])
    xy = [(m.pose.pose.position.x, m.pose.pose.position.y) for _, m in msgs]
    return Series(t, np.column_stack([xy, yaw]))

def points(s):
    r = np.asarray(s.ranges, float); a = s.angle_min + np.arange(r.size)*s.angle_increment
    ok = np.isfinite(r) & (r > 0.12) & (r < 10)
    return np.column_stack([r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok])])

def normals(p):
    tree = cKDTree(p)
    _, idx = tree.query(p, k=5)
    n = np.zeros_like(p); good = np.zeros(len(p), bool)
    for i, ids in enumerate(idx):
        q = p[ids] - p[ids].mean(0)
        w, v = np.linalg.eigh(q.T @ q)
        n[i] = v[:, 0]; good[i] = w[0] < 0.08*max(w[1], 1e-9) and np.linalg.norm(p[ids]-p[i], axis=1).max() < 0.6
    return tree, n, good

def icp(prev, cur, guess):
    """cur 점을 prev 좌표로: (dx, dy, dθ) = 레이저의 이동. 반환 (해, 잔차, 대응수, 최소 고유값/대응수)."""
    tree, n, good = normals(prev)
    x = np.array(guess, float)
    for gate in (0.3, 0.2, 0.12, 0.08, 0.06, 0.05, 0.05, 0.05, 0.05, 0.05):
        c, s = math.cos(x[2]), math.sin(x[2])
        q = cur @ np.array([[c, s], [-s, c]]) + x[:2]
        d, i = tree.query(q)
        m = (d < gate) & good[i]
        if m.sum() < 40: return None
        q, p, nn = q[m], prev[i[m]], n[i[m]]
        res = np.sum((q-p)*nn, 1)
        r = q - x[:2]
        J = np.column_stack([nn[:, 0], nn[:, 1], nn[:, 1]*r[:, 0] - nn[:, 0]*r[:, 1]])
        w = 1.0/(1.0+(res/0.03)**2)
        H = J.T @ (J*w[:, None])
        try: step = -np.linalg.solve(H + 1e-6*np.eye(3), J.T @ (w*res))
        except np.linalg.LinAlgError: return None
        x += step
    rms = float(np.sqrt(np.mean(res**2)))
    ev = np.linalg.eigvalsh(H[:2, :2])
    return x, rms, int(m.sum()), float(ev[0]/m.sum())

def main(path, out):
    db = sqlite3.connect('file:%s?mode=ro' % path, uri=True)
    wheel = read(db, '/odom', Odometry); ekf = read(db, '/odometry/filtered', Odometry)
    imu = read(db, '/imu', Imu); scans = read(db, '/scan', LaserScan); tf = read(db, '/tf', TFMessage)
    W, E = odom_series(wheel), odom_series(ekf)
    it = np.array([sec(m.header) for _, m in imu]); gz = np.array([m.angular_velocity.z for _, m in imu])
    o = np.argsort(it); it, gz = it[o], gz[o]
    # 정지 구간의 자이로 편향
    wt = np.array([sec(m.header) for _, m in wheel])
    still = np.array([abs(m.twist.twist.linear.x) < 1e-3 and abs(m.twist.twist.angular.z) < 1e-3 for _, m in wheel])
    quiet = np.interp(it, wt, still.astype(float)) > 0.999
    k = np.ones(100)/100
    quiet = np.convolve(quiet.astype(float), k, 'same') > 0.999
    bias = float(np.mean(gz[quiet])) if quiet.sum() > 200 else None
    I = Series(it, np.concatenate([[0], np.cumsum(0.5*(gz[1:]+gz[:-1])*np.clip(np.diff(it), 0, 0.1))])[:, None])
    mo = [(sec(t.header), t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
          for _, m in tf for t in m.transforms if t.header.frame_id.lstrip('/') == 'map' and t.child_frame_id.lstrip('/') == 'odom']
    steps, last = [], None
    L = 0.103
    for _, s in scans:
        t = sec(s.header)
        if last is None: last = (t, points(s)); continue
        if t - last[0] < 0.45: continue
        a, p0 = last; p1 = points(s); last = (t, p1)
        if t - a > 1.0 or len(p0) < 80 or len(p1) < 80: continue
        if not all(x.covers(a, t) for x in (W, E, I)): continue
        w0, w1 = W.at(a), W.at(t); dth = w1[2]-w0[2]
        c, sn = math.cos(w0[2]), math.sin(w0[2])
        d = np.array([[c, sn], [-sn, c]]) @ (w1[:2]-w0[:2])
        di = float(I.at(t)[0]-I.at(a)[0]) - (bias or 0.0)*(t-a)
        # 레이저는 로봇 중심에서 앞으로 L: 제자리 회전에도 레이저는 옆으로 움직인다
        guess = (d[0] + L*(math.cos(di)-1), d[1] + L*math.sin(di), di)
        got = icp(p0, p1, guess)
        if got is None: continue
        x, rms, n, cond = got
        if rms > 0.03 or n < 80 or abs(wrap(x[2]-di)) > 0.15: continue
        e0, e1 = E.at(a), E.at(t)
        lx = x[0] - L*(math.cos(x[2])-1); ly = x[1] - L*math.sin(x[2])
        steps.append(dict(t=a, dt=t-a, icp=float(x[2]), wheel=float(dth), imu=di, ekf=float(e1[2]-e0[2]),
                          icp_fwd=float(lx), icp_side=float(ly), wheel_fwd=float(d[0]), cond=cond, rms=rms))
    S = {k: np.array([s[k] for s in steps]) for k in steps[0]}
    res = {'bag': path.split('/')[-1], 'duration_s': round(float(wt[-1]-wt[0]), 1), 'scans': len(scans), 'steps_used': len(steps),
           'gyro_bias_dps': None if bias is None else round(math.degrees(bias), 4), 'quiet_s': round(float(quiet.sum())/ (len(it)/(it[-1]-it[0])), 1)}
    wz = np.interp(it, wt, [m.twist.twist.angular.z for _, m in wheel])
    res['total_abs_turn_deg'] = {'wheel': round(math.degrees(np.sum(np.abs(np.diff(W.v[:, 2])))), 0), 'ekf': round(math.degrees(np.sum(np.abs(np.diff(E.v[:, 2])))), 0)}
    res['path_m'] = round(float(np.sum(np.linalg.norm(np.diff(W.v[:, :2], axis=0), axis=1))), 1)
    res['net_yaw_deg'] = {'wheel': round(math.degrees(W.v[-1, 2]-W.v[0, 2]), 1), 'imu_unbiased': round(math.degrees(I.v[-1, 0]-I.v[0, 0] - (bias or 0)*(it[-1]-it[0])), 1), 'ekf': round(math.degrees(E.v[-1, 2]-E.v[0, 2]), 1)}
    turn = np.abs(S['icp']) > math.radians(3)
    spin = turn & (np.abs(S['wheel_fwd']) < 0.02)
    for label, m in (('turning', turn), ('spin_in_place', spin)):
        r = {'steps': int(m.sum()), 'icp_abs_deg': round(math.degrees(np.sum(np.abs(S['icp'][m]))), 0)}
        for src in ('wheel', 'imu', 'ekf'):
            x, y = S['icp'][m], S[src][m]
            if len(x) < 10: continue
            ratio = float(np.sum(x*y)/np.sum(x*x))
            r[src] = {'ratio': round(ratio, 3), 'resid_deg_rms': round(math.degrees(float(np.sqrt(np.mean((y-ratio*x)**2)))), 2),
                      'ccw': round(float(np.sum(y[x > 0])/np.sum(x[x > 0])), 3) if (x > 0).any() else None,
                      'cw': round(float(np.sum(y[x < 0])/np.sum(x[x < 0])), 3) if (x < 0).any() else None}
        res[label] = r
    quiet_turn = (np.abs(S['wheel']) < math.radians(0.3)) & (np.abs(S['wheel_fwd']) > 0.05)
    if quiet_turn.sum() > 10:
        res['straight_wheel_silent'] = {'steps': int(quiet_turn.sum()), 'icp_yaw_sum_deg': round(math.degrees(S['icp'][quiet_turn].sum()), 1), 'imu_yaw_sum_deg': round(math.degrees(S['imu'][quiet_turn].sum()), 1)}
    fwd = (np.abs(S['wheel_fwd']) > 0.05) & (np.abs(S['icp']) < math.radians(2)) & (S['cond'] > 0.08)
    if fwd.sum() > 10:
        res['forward_scale_wheel_over_icp'] = {'steps': int(fwd.sum()), 'ratio': round(float(S['wheel_fwd'][fwd].sum()/S['icp_fwd'][fwd].sum()), 3)}
    res['corridor_degenerate_fraction'] = round(float(np.mean(S['cond'] < 0.03)), 3)
    if mo:
        mo.sort(); m = np.array(mo)
        yaw = np.unwrap(m[:, 3]); jy = np.degrees(np.diff(yaw)); jp = np.linalg.norm(np.diff(m[:, 1:3], axis=0), axis=1)
        big = (np.abs(jy) > 3) | (jp > 0.15)
        res['slam_correction'] = {'final_yaw_deg': round(math.degrees(yaw[-1]-yaw[0]), 1), 'sum_abs_yaw_deg': round(float(np.abs(jy).sum()), 1),
                                  'jumps_over_3deg_or_15cm': int(big.sum()),
                                  'jumps': [dict(at_s=round(float(m[i+1, 0]-wt[0]), 1), yaw_deg=round(float(jy[i]), 1), pos_m=round(float(jp[i]), 2)) for i in np.nonzero(big)[0][:25]]}
    with open(out, 'x') as f: json.dump(res, f, ensure_ascii=False, indent=1)
    print(json.dumps(res, ensure_ascii=False))

if __name__ == '__main__': main(*sys.argv[1:3])
