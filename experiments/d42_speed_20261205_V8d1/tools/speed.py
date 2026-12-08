#!/usr/bin/env python3
"""실차 rosbag 에서 시간 사용·속도·명령 응답·감속을 센다(원본 읽기만). 사용(ROS+limo_msgs setup): speed.py <새 출력 json> <bag> …
학습 메모
  * 속도는 /odom(바퀴)의 값이다. 미끄럼이 있으면 실제 이동과 다르다. 참값 없음.
  * 상태 구분(10 Hz 표본): 전진 = |vx|>0.03, 제자리 회전 = 그 외 |wz|>0.1, 정지. 정지는 제어기 명령(/cmd_vel_nav)이 0인지,
    명령은 있는데 안 움직이는지(차단·정체)로 나눈다. 최종 /cmd_vel 은 녹화에 없다.
  * 지연 = /cmd_vel_smoothed vx 와 /odom vx 의 상호상관이 가장 큰 시차(통신+드라이버+MCU+기구). 제동 = 명령이 0.08 이상에서 0 이 된 뒤
    바퀴 속도가 0.01 아래가 될 때까지의 시간과 거리.
"""
import json, math, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

WANT = ['/odom', '/cmd_vel_nav', '/cmd_vel_smoothed', '/safety/status', '/limo_status', '/navigate_to_pose/_action/status', '/plan']

def read(bag):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in WANT if t in types]))
    out = {t: [] for t in WANT}; missing = [t for t in WANT if t not in types]
    while r.has_next():
        t, d, ts = r.read_next()
        m = deserialize_message(d, get_message(types[t])); s = ts * 1e-9
        if t == '/odom':
            p = m.pose.pose.position; out[t].append((s, m.twist.twist.linear.x, m.twist.twist.angular.z, p.x, p.y))
        elif t.startswith('/cmd_vel'): out[t].append((s, m.linear.x, m.angular.z))
        elif t == '/safety/status':
            j = json.loads(m.data); out[t].append((s, j.get('state'), j.get('reason'), j.get('vx'), j.get('wz')))
        elif t == '/limo_status': out[t].append((s, m.battery_voltage, m.control_mode))
        elif t == '/plan':
            if m.poses: q = m.poses[-1].pose.position; out[t].append((s, q.x, q.y))
        else:
            for g in m.status_list: out[t].append((s, bytes(g.goal_info.goal_id.uuid).hex(), g.status))
    return out, missing

def hold(rows, t, col, max_age):
    """t 시점의 최신 값(max_age 초과면 0): 명령은 발행이 끊기면 0 으로 본다."""
    if not rows: return np.full(t.size, np.nan)
    x = np.array([r[0] for r in rows]); v = np.array([r[col] for r in rows], float)
    i = np.searchsorted(x, t, 'right') - 1
    y = np.where(i >= 0, v[np.clip(i, 0, None)], 0.0)
    return np.where((i >= 0) & (t - x[np.clip(i, 0, None)] <= max_age), y, 0.0)

def analyse(bag):
    d, missing = read(bag)
    od = np.array(d['/odom'])
    if len(od) < 500: return dict(bag=bag, status='insufficient', missing=missing)
    t = np.arange(od[0, 0], od[-1, 0], 0.1)
    vx, wz = np.interp(t, od[:, 0], od[:, 1]), np.interp(t, od[:, 0], od[:, 2])
    dist = float(np.hypot(np.diff(od[:, 3]), np.diff(od[:, 4])).sum()); dur = float(t[-1] - t[0])
    fwd = np.abs(vx) > .03; rot = ~fwd & (np.abs(wz) > .1); stop = ~fwd & ~rot
    o = dict(bag=bag, missing=missing, duration_s=round(dur), wheel_distance_m=round(dist, 1), avg_speed_mps=round(dist / dur, 3),
             time_pct=dict(forward=round(100 * fwd.mean(), 1), rotate_in_place=round(100 * rot.mean(), 1), stopped=round(100 * stop.mean(), 1)),
             forward_vx_p50_p95_max=[round(float(v), 3) for v in np.percentile(vx[fwd], (50, 95, 100))] if fwd.any() else None,
             forward_time_at_cruise_ge_0125_pct_of_total=round(100 * (vx >= .125).mean(), 1))
    cn = d['/cmd_vel_nav']
    if cn:
        nx, nw = hold(cn, t, 1, .5), hold(cn, t, 2, .5)
        idle = (np.abs(nx) < .005) & (np.abs(nw) < .02)
        o['stopped_split_pct_of_total'] = dict(no_command=round(100 * (stop & idle).mean(), 1), commanded_but_not_moving=round(100 * (stop & ~idle).mean(), 1))
        m = np.abs(nx) > .03
        if m.any(): o['nav_cmd_vx_hist_pct'] = {k: round(100 * float(((nx[m] >= lo) & (nx[m] < hi)).mean()), 1) for k, lo, hi in (('lt0.09', .03, .09), ('0.09_0.125', .09, .125), ('ge0.125', .125, 9))}
        runs, n = [], 0
        for s in stop:
            if s: n += 1
            elif n: runs.append(n * .1); n = 0
        if n: runs.append(n * .1)
        o['stops_ge3s'] = dict(count=sum(r >= 3 for r in runs), total_s=round(sum(r for r in runs if r >= 3), 1), longest_s=round(max(runs, default=0), 1))
    cs = d['/cmd_vel_smoothed']
    if len(cs) > 100:
        sx = hold(cs, t, 1, .5)
        fine = np.arange(t[0], t[-1], 0.02); a = hold(cs, fine, 1, .5); b = np.interp(fine, od[:, 0], od[:, 1])
        if a.std() > .01:
            lags = range(0, 60)
            c = [np.corrcoef(a[:len(a) - k], b[k:])[0, 1] for k in lags]
            k = int(np.argmax(c)); o['cmd_to_wheel_lag_s'] = dict(lag=round(k * .02, 2), corr=round(float(c[k]), 3))
            ev = []
            for i in range(25, len(fine) - 150):
                if a[i - 1] >= .08 and a[i] < .005 and (a[i:i + 100] < .005).all() and b[i] > .06:
                    j = next((j for j in range(i, i + 150) if abs(b[j]) < .01), None)
                    if j: ev.append(((j - i) * .02, float(np.abs(b[i:j]).sum() * .02), float(b[i])))
            if ev:
                e = np.array(ev)
                o['stop_from_cruise'] = dict(events=len(ev), time_s_p50_max=[round(float(np.median(e[:, 0])), 2), round(float(e[:, 0].max()), 2)],
                                             distance_m_p50_max=[round(float(np.median(e[:, 1])), 3), round(float(e[:, 1].max()), 3)], speed_p50=round(float(np.median(e[:, 2])), 3))
    sf = d['/safety/status']
    if sf:
        states = {}
        for r in sf: states[r[1]] = states.get(r[1], 0) + 1
        o['safety_state_share_pct'] = {k: round(100 * v / len(sf), 1) for k, v in states.items()}
    ls = np.array([(r[0], r[1]) for r in d['/limo_status']], float) if d['/limo_status'] else None
    if ls is not None and len(ls) > 20:
        n = len(ls) // 20
        o['battery_v'] = dict(start=round(float(np.median(ls[:n, 1])), 2), end=round(float(np.median(ls[-n:, 1])), 2), min=round(float(ls[:, 1].min()), 2))
    nv = d['/navigate_to_pose/_action/status']
    if nv:
        last = {}
        for r in nv: last[r[1]] = r[2]
        o['nav_goals'] = dict(count=len(last), per_min=round(60 * len(last) / dur, 1), final_status={str(s): list(last.values()).count(s) for s in set(last.values())})
    if d['/plan']:
        p = np.array(d['/plan']); jump = np.hypot(np.diff(p[:, 1]), np.diff(p[:, 2])) > .3
        o['plan_endpoint_changes_per_min'] = round(60 * float(jump.sum()) / dur, 1)
    return o

if __name__ == '__main__':
    res = [analyse(b) for b in sys.argv[2:]]
    with open(sys.argv[1], 'x') as f: json.dump(res, f, indent=1)
    for r in res: print(json.dumps(r))
