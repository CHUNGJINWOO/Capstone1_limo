#!/usr/bin/env python3
"""[d55 후속] 제자리 회전 구간별로 yaw 5종을 분리해 비교한다(읽기 전용).

  W wheel odom(/odom) yaw / G IMU 자이로 적분 / E EKF(/odometry/filtered, odom→base TF 와 같은 계열) yaw
  M map→odom 보정 yaw / F map 기준 최종 로봇 yaw (= M + odom→base yaw)
구간: 자이로 |gz| 0.3 rad/s 초과가 1.0 s 이상 이어지는 곳(임계값 의존이므로 0.2/0.4 도 함께 보고).
보정은 '점프'가 아니라 구간 중 / 종료 직후 0~2 s / 2~5 s / 다음 이동(2 s) 동안 map→odom yaw 의 총 변화(부호 포함, 작은 값 포함)로 센다.
참값이 없어 어느 yaw 가 맞는지는 판정하지 않는다. G 는 정지 구간 바이어스(처음 3 s 와 긴 정지 구간)도 비교한다.
사용: source /opt/ros/humble/setup.bash; python3 -B rotation_yaw.py <bag> <새 json>
"""
import bisect, glob, json, math, sqlite3, sys
from pathlib import Path
import numpy as np

def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

def main(bag, out):
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tf2_msgs.msg import TFMessage
    assert not Path(out).exists()
    W, E, G, MO, OB = [], [], [], [], []
    for db in sorted(glob.glob(bag+'/*.db3'), key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True); ids = {n: i for i, n in c.execute('select id,name from topics')}
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/odom'],)):
            m = deserialize_message(d, Odometry); W.append((t*1e-9, yaw_of(m.pose.pose.orientation)))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/odometry/filtered'],)):
            m = deserialize_message(d, Odometry); E.append((t*1e-9, yaw_of(m.pose.pose.orientation)))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/imu'],)):
            m = deserialize_message(d, Imu); G.append((t*1e-9, m.angular_velocity.z))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/tf'],)):
            for tr in deserialize_message(d, TFMessage).transforms:
                if (tr.header.frame_id, tr.child_frame_id) == ('map', 'odom'): MO.append((t*1e-9, yaw_of(tr.transform.rotation)))
                elif (tr.header.frame_id, tr.child_frame_id) == ('odom', 'base_footprint'): OB.append((t*1e-9, yaw_of(tr.transform.rotation)))
    un = lambda a: (np.array([x[0] for x in a]), np.unwrap([x[1] for x in a]))
    tw, yw = un(W); te, ye = un(E); tm, ym = un(MO); to, yo = un(OB)
    tg = np.array([x[0] for x in G]); gz = np.array([x[1] for x in G])
    # 자이로 바이어스: 처음 3 s, 긴 정지 구간(odom 정지 20 s 이상)
    b0 = float(gz[tg < tg[0]+3].mean()); vel = np.abs(np.gradient(yw, tw)); still_idx = []
    spd = None
    stillmask = np.zeros(len(tg), bool)
    # 정지: 바퀴 yaw 변화율 < 0.01 rad/s 가 20 s 이상 이어지는 곳(이동은 위치 미사용, 제자리 회전 없음만 확인)
    ok = vel < 0.01; i = 0; blocks = []
    while i < len(tw):
        if ok[i]:
            j = i
            while j+1 < len(tw) and ok[j+1]: j += 1
            if tw[j]-tw[i] >= 20: blocks.append((tw[i], tw[j]))
            i = j+1
        else: i += 1
    bias_blocks = []
    for a, b in blocks:
        s = (tg >= a) & (tg <= b)
        if s.sum() > 200: bias_blocks.append((round(a-tg[0], 0), round(b-a, 0), float(gz[s].mean())))
    bl = max(bias_blocks, key=lambda x: x[1]) if bias_blocks else None
    gint = np.cumsum((gz-b0)*np.gradient(tg))
    def interp(t, tt, yy): return float(np.interp(t, tt, yy))
    def episodes(th):
        sm = np.convolve(np.abs(gz), np.ones(50)/50, 'same'); on = sm > th; res = []; i = 0
        while i < len(on):
            if on[i]:
                j = i
                while j+1 < len(on) and on[j+1]: j += 1
                if tg[j]-tg[i] >= 1.0: res.append((tg[i], tg[j]))
                i = j+1
            else: i += 1
        return res
    out_d = {'gyro_bias_first3s': b0, 'gyro_bias_still_blocks_t_dur_bias': bias_blocks[:8], 'thresholds': {}}
    for th in (0.2, 0.3, 0.4):
        eps = episodes(th); rows = []
        for a, b in eps:
            d = lambda tt, yy, x0, x1: interp(x1, tt, yy)-interp(x0, tt, yy)
            dW, dE, dO = d(tw, yw, a, b), d(te, ye, a, b), d(to, yo, a, b)
            dG = interp(b, tg, gint)-interp(a, tg, gint)
            mo_dur = d(tm, ym, a, b); mo_0_2 = d(tm, ym, b, b+2); mo_2_5 = d(tm, ym, b+2, b+5); mo_next = d(tm, ym, b+5, b+7)
            rows.append({'t_s': round(a-tg[0], 1), 'dur_s': round(b-a, 1), 'dW_deg': round(math.degrees(dW), 1), 'dG_deg': round(math.degrees(dG), 1), 'dE_deg': round(math.degrees(dE), 1), 'dOdomTF_deg': round(math.degrees(dO), 1),
                         'dMapOdom_during_deg': round(math.degrees(mo_dur), 2), 'dMapOdom_0_2s_after_deg': round(math.degrees(mo_0_2), 2), 'dMapOdom_2_5s_after_deg': round(math.degrees(mo_2_5), 2), 'dMapOdom_5_7s_after_deg': round(math.degrees(mo_next), 2),
                         'dFinal_deg': round(math.degrees(dO+mo_dur), 1)})
        if rows:
            A = np.array([[r['dW_deg'], r['dG_deg'], r['dE_deg'], r['dMapOdom_during_deg'], r['dMapOdom_0_2s_after_deg'], r['dMapOdom_2_5s_after_deg']] for r in rows])
            tot = {'n_episodes': len(rows), 'sum_dW': round(A[:, 0].sum(), 1), 'sum_dG': round(A[:, 1].sum(), 1), 'sum_dE': round(A[:, 2].sum(), 1), 'sum_abs_dW_minus_dG': round(float(np.abs(A[:, 0]-A[:, 1]).sum()), 1),
                   'sum_dMapOdom_during': round(A[:, 3].sum(), 2), 'sum_dMapOdom_0_2s_after': round(A[:, 4].sum(), 2), 'sum_dMapOdom_2_5s_after': round(A[:, 5].sum(), 2),
                   'sum_abs_dMapOdom_during': round(float(np.abs(A[:, 3]).sum()), 2), 'sum_abs_dMapOdom_0_2s_after': round(float(np.abs(A[:, 4]).sum()), 2), 'sum_abs_dMapOdom_2_5s_after': round(float(np.abs(A[:, 5]).sum()), 2)}
        else: tot = {}
        out_d['thresholds'][str(th)] = {'totals': tot, 'episodes': rows if th == 0.3 else rows[:0]}
    # 전체 시간 대비 map→odom yaw 변화량 비중: 회전 중 / 비회전
    sm = np.convolve(np.abs(gz), np.ones(50)/50, 'same'); rot = sm > 0.3
    dm = np.abs(np.diff(ym)); tmid = tm[1:]; r = np.interp(tmid, tg, rot.astype(float)) > 0.5
    out_d['mapodom_abs_yaw_change_deg'] = {'during_rotation': round(math.degrees(dm[r].sum()), 1), 'not_rotating': round(math.degrees(dm[~r].sum()), 1), 'time_share_rotating': round(float(r.mean()), 3)}
    Path(out).write_text(json.dumps(out_d, indent=1, ensure_ascii=False)); print(json.dumps({k: v for k, v in out_d.items() if k != 'thresholds'}, ensure_ascii=False, indent=1)); 
    for th, v in out_d['thresholds'].items(): print(th, v['totals'])

if __name__ == '__main__': main(sys.argv[1], sys.argv[2])
