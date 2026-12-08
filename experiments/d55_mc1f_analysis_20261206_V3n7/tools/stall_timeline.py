#!/usr/bin/env python3
"""[d55 후속] d54 bag 에서 정지 시점 전후를 계층별로 1 s 간격 표로 대조한다(읽기 전용, 새 파일만 씀).

학습 메모
  * 명령 경로: /cmd_vel_nav(Nav2 controller) → /cmd_vel_smoothed → /cmd_vel_cm(Collision Monitor 뒤) → /cmd_vel_checked(Safety Gate 뒤). 최종 /cmd_vel 은 기록하지 않았다.
  * 각 단계 값이 줄어드는 곳이 '누가 막았는지'다. 명령은 있는데 odom 이 0 이면 '명령 있었으나 이동 없음'.
  * 시각은 모두 bag 수신 시각(LIMO 시계). 센서 header.stamp 와는 다를 수 있다.
사용: source /opt/ros/humble/setup.bash; source capstone_ws/install/setup.bash; python3 -B stall_timeline.py <bag> <t0 epoch> <t1 epoch> <새 출력.txt>
"""
import bisect, glob, math, sqlite3, sys
from pathlib import Path
import numpy as np

def main(bag, t0, t1, out):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from tf2_msgs.msg import TFMessage
    assert not Path(out).exists()
    want = ['/odom', '/odometry/filtered', '/imu', '/scan', '/limo_status', '/safety/status', '/auto_mapping/depth_status', '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_cm', '/cmd_vel_checked', '/safety/authority']
    D = {k: [] for k in want}; maps = []; logs = []
    for db in sorted(glob.glob(bag + '/*.db3'), key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True); top = {n: (i, t) for i, n, t in c.execute('select id,name,type from topics')}
        q = 'select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp'
        for k in want:
            if k in top:
                ty = get_message(top[k][1])
                D[k] += [(t * 1e-9, deserialize_message(d, ty)) for t, d in c.execute(q, (top[k][0], int(t0 * 1e9), int(t1 * 1e9)))]
        for t, d in c.execute(q, (top['/tf'][0], int(t0 * 1e9), int(t1 * 1e9))):
            for tr in deserialize_message(d, TFMessage).transforms:
                if tr.child_frame_id == 'odom':
                    r = tr.transform.rotation; maps.append((t * 1e-9, tr.transform.translation.x, tr.transform.translation.y, math.atan2(2 * r.w * r.z, 1 - 2 * r.z * r.z)))
        ty = get_message(top['/rosout'][1])
        for t, d in c.execute(q, (top['/rosout'][0], int(t0 * 1e9), int(t1 * 1e9))):
            m = deserialize_message(d, ty); logs.append((t * 1e-9, m.level, m.name, m.msg))
    def at(k, t):
        a = D[k]
        if not a: return None
        ts = [x[0] for x in a]; j = min(max(bisect.bisect_left(ts, t), 0), len(a) - 1); return a[j][1]
    lines = []
    lines.append('t(s from t0) odom_v odom_w | ekf_v ekf_w | gz | nav_v nav_w | smooth_v smooth_w | cm_v cm_w | chk_v chk_w | front±20° min | any min | limo mode/err | safety(요약)')
    for s in np.arange(t0, t1, 1.0):
        o = at('/odom', s).twist.twist; e = at('/odometry/filtered', s).twist.twist; gz = at('/imu', s).angular_velocity.z
        cv = {k: at(k, s) for k in ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_cm', '/cmd_vel_checked')}
        f = lambda m: ' %6.3f %6.3f' % (m.linear.x, m.angular.z) if m else '   n/a    n/a'
        sc = at('/scan', s); r = np.array(sc.ranges); ang = sc.angle_min + sc.angle_increment * np.arange(len(r)); ok = np.isfinite(r) & (r > 0.1)
        fr = ok & (abs(ang) < math.radians(20)); fm = r[fr].min() if fr.any() else float('nan')
        ls = at('/limo_status', s); sf = at('/safety/status', s)
        lines.append('%5.0f %6.3f %6.3f | %6.3f %6.3f | %5.2f |%s |%s |%s |%s | %5.2f %5.2f | %s | %s' % (s - t0, o.linear.x, o.angular.z, e.linear.x, e.angular.z, gz, f(cv['/cmd_vel_nav']), f(cv['/cmd_vel_smoothed']), f(cv['/cmd_vel_cm']), f(cv['/cmd_vel_checked']), fm, r[ok].min(), ('%s/%s' % (ls.control_mode, ls.error_code)) if ls else 'n/a', (sf.data[:90] if sf else 'n/a')))
    lines.append('--- /rosout (WARN 이상 또는 explore·stall·collision·safety 이름 포함) ---')
    for t, lv, nm, ms in logs:
        if lv >= 30 or any(x in nm.lower() for x in ('explore', 'stall', 'collision', 'safety', 'slam')):
            lines.append('%7.1f L%d %s: %s' % (t - t0, lv, nm, ms[:200].replace('\n', ' ')))
    Path(out).write_text('\n'.join(lines) + '\n'); print('\n'.join(lines[:80]))

if __name__ == '__main__': main(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4])
