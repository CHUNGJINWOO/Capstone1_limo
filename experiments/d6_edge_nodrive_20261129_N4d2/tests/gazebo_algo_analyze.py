"""[D6 2026-11-30 Claude-03] 격리 Gazebo 알고리즘 시험 bag 분석. F4 odom(/odom_nav2)과 Gazebo 참값(/ground_truth/odom)을 시작 자세로 맞춰 비교하고
지도 성장·명령·STALL을 센다. 판정은 '자료가 실제로 있고 로봇이 움직였는지'만 한다. 사용: <bag> <결과 json>"""
import bisect
import json
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
data = {t: [] for t in types}
while r.has_next():
    t, d, ts = r.read_next()
    if t == '/clock':
        data[t].append((ts, None)); continue
    data[t].append((ts, deserialize_message(d, get_message(types[t]))))


def pose(m):
    q = m.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, yaw)


gt = [pose(m) for _, m in data.get('/ground_truth/odom', [])]
od = [pose(m) for _, m in data.get('/odom_nav2', [])]
out = {'counts': {t: len(v) for t, v in data.items()}}


def plen(a, step=0.02):
    """[학습 주석] 이동 거리 — 표본 잡음을 길이로 세지 않도록 마지막 기준점에서 step(m) 넘게 움직였을 때만 더한다."""
    L, ref = 0.0, None
    for _, x, y, _ in a:
        if ref is None:
            ref = (x, y); continue
        d = math.hypot(x - ref[0], y - ref[1])
        if d >= step:
            L += d; ref = (x, y)
    return L


if gt and od:
    ts = [g[0] for g in gt]
    pairs = []
    for o in od:                                   # 머리 시각(시뮬 시각)이 가장 가까운 참값과 짝짓기, 50 ms 넘으면 버림
        i = min(range(max(0, bisect.bisect(ts, o[0]) - 1), min(len(ts), bisect.bisect(ts, o[0]) + 1)), key=lambda k: abs(ts[k] - o[0]), default=None)
        if i is not None and abs(ts[i] - o[0]) <= 0.05:
            pairs.append((gt[i], o))
    if pairs:
        g0, o0 = pairs[0]
        def rel(p, p0):
            dx, dy = p[1] - p0[1], p[2] - p0[2]; c, s = math.cos(-p0[3]), math.sin(-p0[3])
            return (c * dx - s * dy, s * dx + c * dy, math.atan2(math.sin(p[3] - p0[3]), math.cos(p[3] - p0[3])))
        errs = []
        for g, o in pairs:
            a, b = rel(g, g0), rel(o, o0)
            errs.append((math.hypot(a[0] - b[0], a[1] - b[1]), abs(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2])))))
        Lg = plen([g for g, _ in pairs]); Lo = plen([o for _, o in pairs])
        out['f4_vs_gt'] = {'pairs': len(pairs), 'sim_duration_s': round(pairs[-1][0][0] - pairs[0][0][0], 1),
                           'gt_path_m': round(Lg, 3), 'f4_path_m': round(Lo, 3), 'path_ratio': round(Lo / Lg, 4) if Lg > 0 else None,
                           'final_pos_err_m': round(errs[-1][0], 3), 'max_pos_err_m': round(max(e[0] for e in errs), 3),
                           'final_yaw_err_deg': round(math.degrees(errs[-1][1]), 2), 'max_yaw_err_deg': round(math.degrees(max(e[1] for e in errs)), 2)}
maps = data.get('/map', [])
if maps:
    t0 = maps[0][0]
    grow = [(round((t - t0) / 1e9, 1), sum(1 for v in m.data if v >= 0) * m.info.resolution ** 2) for t, m in maps]
    out['map'] = {'n': len(maps), 'known_area_m2_first': round(grow[0][1], 2), 'known_area_m2_last': round(grow[-1][1], 2), 'last_t_s': grow[-1][0]}
cmd = [m for _, m in data.get('/cmd_vel', [])]
out['cmd_vel'] = {'n': len(cmd), 'nonzero': sum(1 for m in cmd if abs(m.linear.x) > 1e-4 or abs(m.angular.z) > 1e-4),
                  'max_abs_vx': round(max((abs(m.linear.x) for m in cmd), default=0.0), 3)}
st = {}
for _, m in data.get('/stall_detector/status_json', []):
    try:
        s = json.loads(m.data); k = str(s.get('state') or s.get('status') or s.get('reason')); st[k] = st.get(k, 0) + 1
    except ValueError:
        st['not_json'] = st.get('not_json', 0) + 1
out['stall_states'] = st
json.dump(out, open(sys.argv[2], 'w'), indent=1)
checks = [('gt_messages', len(gt) >= 500, len(gt)), ('odom_nav2_messages', len(od) >= 500, len(od)), ('map_messages', len(maps) >= 2, len(maps)),
          ('gt_moved_1m', out.get('f4_vs_gt', {}).get('gt_path_m', 0) >= 1.0, out.get('f4_vs_gt', {}).get('gt_path_m'))]
for n, ok, d in checks:
    print('%s %s(%s)' % ('PASS' if ok else 'FAIL', n, d))
print('METRICS', json.dumps(out, ensure_ascii=False))
sys.exit(0 if all(c[1] for c in checks) else 1)
