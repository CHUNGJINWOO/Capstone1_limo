#!/usr/bin/env python3
"""[d56] rosbag(읽기 전용) 센서 통계 → CSV/JSON. ROS 와 capstone_ws 를 source 한 뒤 실행.
산출: topics.csv(토픽별 수·주기·최대 간격·p99 간격), gaps_<topic>.csv(간격 원자료), header_lag.csv(수신−헤더 시각),
rgbd_diff.csv(RGB-깊이 헤더 시각 차), imu.csv(가속·자이로 요약 시계열 샘플), scan_stats.csv, depth_stats.json, odom_vs_ekf.csv.
학습 메모: 시각은 두 종류다. recv = bag 에 기록된 수신 시각(LIMO 시계), stamp = 메시지 헤더. 둘의 차이는 전송·처리 지연이며 측정 노출 시각의 증명이 아니다.
측정하지 않은 항목은 만들지 않는다. 사용: sensor_stats.py <bag 폴더> <새 출력 폴더> [depth 표본 수=120]"""
import sys, json, csv, sqlite3, struct, io
from pathlib import Path
import numpy as np
import rclpy.serialization as ser
from rosidl_runtime_py.utilities import get_message
from PIL import Image
bag, out = Path(sys.argv[1]), Path(sys.argv[2]); out.mkdir(parents=True); nd = int(sys.argv[3]) if len(sys.argv) > 3 else 120
# 분할 저장된 bag 은 *.db3 가 여러 개다(_N 순서가 아니라 숫자 순). 모두 읽기 전용으로 열고 이어서 읽는다(토픽 id 는 파일마다 이름으로 다시 찾는다).
import re
fl = sorted(bag.glob('*.db3'), key=lambda f: int(re.search(r'_(\d+)\.db3$', f.name).group(1)))
dbs = [sqlite3.connect(f'file:{f}?mode=ro', uri=True) for f in fl]
tp = {n: (i, t) for i, n, t in dbs[0].execute('select id,name,type from topics')}
class _Q:
    def execute(self, sql, par):
        name = par[0]
        for d in dbs:
            r = d.execute('select id from topics where name=?', (name,)).fetchone()
            if r: yield from d.execute(sql, (r[0],))
db = _Q()
T = {}
for n, (i, t) in tp.items():
    a = np.array([r[0] for r in db.execute('select timestamp from messages where topic_id=? order by timestamp', (n,))], 'f8') / 1e9
    T[n] = a
t_start = min(a[0] for a in T.values() if len(a)); t_end = max(a[-1] for a in T.values() if len(a))
rows = []
for n, a in sorted(T.items()):
    if len(a) < 2: rows.append([n, tp[n][1], len(a), '', '', '', '', '']); continue
    g = np.diff(a); rows.append([n, tp[n][1], len(a), round((len(a) - 1) / (a[-1] - a[0]), 3), round(np.median(g), 4), round(np.percentile(g, 99), 4), round(g.max(), 3), int((g > 5 * np.median(g)).sum())])
    if n in ('/scan', '/odom', '/imu', '/odometry/filtered', '/rec/rgb/compressed', '/rec/depth/compressed', '/limo_status', '/cmd_vel_checked'):
        np.savetxt(out / ('gaps' + n.replace('/', '_') + '.csv'), g, fmt='%.5f', header='gap_s', comments='')
with open(out / 'topics.csv', 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['topic', 'type', 'count', 'rate_hz', 'median_gap_s', 'p99_gap_s', 'max_gap_s', 'gaps_over_5x_median']); w.writerows(rows)
def msgs(n, every=1, limit=None):
    cls = get_message(tp[n][1]); k = 0
    for ts, d in db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (n,)):
        if k % every == 0: yield ts / 1e9, ser.deserialize_message(d, cls)
        k += 1
        if limit and k >= limit * every: break
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
# 수신−헤더 지연
lag = []
for n in ('/scan', '/odom', '/imu', '/odometry/filtered'):
    if n in tp:
        d = np.array([r - st(m) for r, m in msgs(n, every=10)])
        lag.append([n, len(d), round(float(np.median(d)), 4), round(float(np.percentile(d, 5)), 4), round(float(np.percentile(d, 95)), 4)])
with open(out / 'header_lag.csv', 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['topic', 'samples', 'median_recv_minus_stamp_s', 'p5', 'p95']); w.writerows(lag)
# RGB-깊이 헤더 시각 차(RGB 마다 가장 가까운 깊이 헤더)
if '/rec/rgb/compressed' in tp and '/rec/depth/compressed' in tp:
    rg = np.array([st(m) for _, m in msgs('/rec/rgb/compressed')]); dp = np.array([st(m) for _, m in msgs('/rec/depth/compressed')])
    idx = np.clip(np.searchsorted(dp, rg), 1, len(dp) - 1); near = np.where(np.abs(dp[idx] - rg) < np.abs(dp[idx - 1] - rg), dp[idx], dp[idx - 1]); diff = (near - rg)
    np.savetxt(out / 'rgbd_diff.csv', diff, fmt='%.5f', header='depth_minus_rgb_header_s', comments='')
# IMU
if '/imu' in tp:
    a = np.array([[r, m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z] for r, m in msgs('/imu', every=5)])
    np.savetxt(out / 'imu.csv', a, delimiter=',', header='recv_t,ax,ay,az,gx,gy,gz', comments='', fmt='%.5f')
# 바퀴 odom vs EKF 선속도(시간 보간)
if '/odom' in tp and '/odometry/filtered' in tp:
    o = np.array([[r, m.twist.twist.linear.x, m.twist.twist.angular.z, m.pose.pose.position.x, m.pose.pose.position.y] for r, m in msgs('/odom', every=5)])
    e = np.array([[r, m.twist.twist.linear.x, m.twist.twist.angular.z, m.pose.pose.position.x, m.pose.pose.position.y] for r, m in msgs('/odometry/filtered', every=3)])
    ev = np.interp(o[:, 0], e[:, 0], e[:, 1]); ew = np.interp(o[:, 0], e[:, 0], e[:, 2])
    np.savetxt(out / 'odom_vs_ekf.csv', np.column_stack([o[:, 0], o[:, 1], ev, o[:, 2], ew, o[:, 3], o[:, 4], np.interp(o[:, 0], e[:, 0], e[:, 3]), np.interp(o[:, 0], e[:, 0], e[:, 4])]), delimiter=',', header='recv_t,odom_vx,ekf_vx,odom_wz,ekf_wz,odom_x,odom_y,ekf_x,ekf_y', comments='', fmt='%.5f')
# LiDAR
if '/scan' in tp:
    sc = []
    for r, m in msgs('/scan', every=5):
        z = np.array(m.ranges); fin = np.isfinite(z) & (z >= m.range_min) & (z <= m.range_max)
        sc.append([r, len(z), fin.mean(), z[fin].min() if fin.any() else np.nan, np.median(z[fin]) if fin.any() else np.nan, z[fin].max() if fin.any() else np.nan])
    np.savetxt(out / 'scan_stats.csv', np.array(sc), delimiter=',', header='recv_t,beams,valid_frac,min_m,median_m,max_m', comments='', fmt='%.4f')
    allr = np.concatenate([np.array(m.ranges)[np.isfinite(m.ranges)] for _, m in msgs('/scan', every=20)]); np.save(out / 'scan_ranges_sample.npy', allr.astype('f4'))
# 깊이(압축) 유효 비율·거리 분포 표본
if '/rec/depth/compressed' in tp:
    n_all = len(T['/rec/depth/compressed']); every = max(1, n_all // nd); fr = []; hist = np.zeros(32, 'i8'); edges = np.arange(0, 8.25, 0.25)
    for r, m in msgs('/rec/depth/compressed', every=every):
        b = bytes(m.data); k = b.find(b'\x89PNG')
        if k < 0: continue
        z = np.array(Image.open(io.BytesIO(b[k:]))).astype('f8')
        if z.dtype.kind == 'f' or z.max() > 100: z = z / 1000.0
        v = z[z > 0]; fr.append([r, v.size / z.size]); hist += np.histogram(v, bins=edges)[0]
    np.savetxt(out / 'depth_valid_frac.csv', np.array(fr), delimiter=',', header='recv_t,valid_pixel_frac', comments='', fmt='%.4f')
    json.dump({'frames_sampled': len(fr), 'bin_edges_m': edges.tolist(), 'hist_valid_pixels': hist.tolist(), 'format_example': m.format, 'unit_assumption': 'uint16 mm → m (PNG 16-bit 가정, 값 상한으로 판별)'}, open(out / 'depth_stats.json', 'w'), indent=1)
json.dump({'bag': str(bag), 'duration_s': t_end - t_start, 'topics': len(tp)}, open(out / 'meta.json', 'w'), indent=1)
print('done', len(tp), t_end - t_start)
