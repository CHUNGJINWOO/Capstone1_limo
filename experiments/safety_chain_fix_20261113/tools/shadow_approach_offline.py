#!/usr/bin/env python3
"""shadow_approach_offline.py - validate tools/shadow_approach.py against RECORDED Collision Monitor behaviour.
For every recorded /cmd_vel_raw (monitor output) the latest /cmd_vel_pre_cm (monitor input) before it and the latest two
/collision_monitor/memory_points messages before that input are paired; the memory-only bound is max(ratio of the two) * input.
violation = |v_out| > bound_v + tol_v or |w_out| > bound_w + tol_w. Where the monitor applies the memory there must be 0 violations
(model validation); where it does not (topic drift / footprint missing) violations are expected (detection). Read-only.
usage: source /opt/ros/humble/setup.bash; PYTHONNOUSERSITE=1 python3 tools/shadow_approach_offline.py <out.json> <bag_dir> [...]"""
import bisect, glob, json, os, sqlite3, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from shadow_approach import memory_only_ratio
TOL_V, TOL_W = 0.005, 0.01


def load(bag):
    db = glob.glob(bag + '/*.db3')[0]; c = sqlite3.connect(f'file:{db}?mode=ro', uri=True); T = {n: i for i, n in c.execute('select id,name from topics')}
    def rows(tp, typ):
        if tp not in T: return []
        return [(ts * 1e-9, deserialize_message(d, typ)) for ts, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (T[tp],))]
    pre = [(t, m.linear.x, m.angular.z) for t, m in rows('/cmd_vel_pre_cm', Twist)]; out = [(t, m.linear.x, m.angular.z) for t, m in rows('/cmd_vel_raw', Twist)]
    mem = [(t, m.header.frame_id, np.array([(float(p[0]), float(p[1])) for p in point_cloud2.read_points(m, field_names=('x', 'y'), skip_nans=True)]).reshape(-1, 2)) for t, m in rows('/collision_monitor/memory_points', PointCloud2)]
    t0 = pre[0][0] if pre else None
    return pre, out, mem, t0


def main():
    res = {}
    for bag in sys.argv[2:]:
        pre, out, mem, t0 = load(bag)
        if not pre or not out or not mem: res[bag] = dict(skipped='missing topics'); continue
        if mem[-1][1] != 'base_footprint': res[bag] = dict(skipped=f'memory frame {mem[-1][1]} (offline check needs base_footprint points)'); continue
        pt = [x[0] for x in pre]; mt = [x[0] for x in mem]; viol = []; n = 0; limited = 0; eq = 0
        for t, vo, wo in out:
            k = bisect.bisect_right(pt, t) - 1
            if k < 0: continue
            ti, vi, wi = pre[k]
            if abs(vi) < 1e-6 and abs(wi) < 1e-6: continue
            j = bisect.bisect_right(mt, ti) - 1
            if j < 0: continue
            r = max(memory_only_ratio(mem[jj][2], vi, wi) for jj in (j, j - 1) if jj >= 0)
            n += 1; limited += int(r < 0.999)
            if abs(vo) > r * abs(vi) + TOL_V or abs(wo) > r * abs(wi) + TOL_W: viol.append((round(t - t0, 3), round(vi, 3), round(vo, 3), round(r, 2)))
            elif r < 0.999 and abs(abs(vo) - r * abs(vi)) <= TOL_V: eq += 1
        res[bag] = dict(outputs_checked=n, memory_limited_outputs=limited, output_equals_bound=eq, violations=len(viol), first_violations=viol[:5])
    json.dump(res, open(sys.argv[1], 'w'), indent=1)
    for b, v in res.items(): print(f"{'/'.join(b.split('/')[-4:-1]):55s} {v}")


if __name__ == '__main__':
    main()
