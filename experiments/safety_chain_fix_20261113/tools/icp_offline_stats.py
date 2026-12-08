#!/usr/bin/env python3
"""Offline replay of the F4 scan matcher (fixed/nodes/lidar_scan_matcher_odom_node.py, estimator code unchanged) over /scan of a rosbag.
No ROS graph: the node class is used without rclpy.init (publishers stubbed). Prints the distribution of the diagnostics the Gate uses.
usage: python3 tools/icp_offline_stats.py <bag_dir> <out.json>"""
import json, math, os, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'fixed', 'nodes'))
import lidar_scan_matcher_odom_node as f4


class Offline(f4.LidarScanMatcherOdomNode):
    def __init__(self):                                   # no Node.__init__: same defaults as the node
        self.laser_x_offset, self.max_iter, self.max_dist = 0.103, 18, 0.30
        self.keyframe_pts = None; self.T_odom_keyframe = np.eye(3); self.T_keyframe_curr = np.eye(3); self.T_odom_curr = np.eye(3)
        self.prev_t = None; self.prev_pose = (0.0, 0.0, 0.0); self.vx = self.vy = self.wz = 0.0; self.last_inliers = 350.0
        self.last_valid = 0.0; self.last_ratio = 0.0; self.last_res_med = float('nan'); self.last_res_p90 = float('nan'); self.last_total = 0.0
        self.rows = []; self.pub_lat = self; self._published = False
    def publish_odom_msg(self, *a): self._published = True
    def publish(self, m): self.diag = list(m.data)
    def get_clock(self):
        class C:
            def now(s):
                class N: nanoseconds = 0
                return N()
        return C()


def main(bag, out):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    n = Offline(); rows = []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic != '/scan': continue
        m = deserialize_message(data, LaserScan); rg = np.asarray(m.ranges, dtype=np.float64); fin = rg[np.isfinite(rg) & (rg >= m.range_min)]
        n._published = False; n.diag = None; n.on_scan(m)
        rows.append(dict(t=t * 1e-9, beams=len(rg), min_range=float(fin.min()) if len(fin) else None, published=n._published,
                         inliers=None if n.diag is None else n.diag[3], valid=None if n.diag is None else n.diag[6], ratio=None if n.diag is None else n.diag[7],
                         res_med=None if n.diag is None else n.diag[8], res_p90=None if n.diag is None else n.diag[9], vx=None if n.diag is None else n.diag[4]))
    d = [x for x in rows if x['inliers'] is not None]
    q = lambda k, p: round(float(np.nanpercentile([x[k] for x in d], p)), 4)
    summ = dict(bag=bag, scans=len(rows), with_diag=len(d), beams=sorted({x['beams'] for x in rows}), no_output_scans=sum(1 for x in rows if not x['published']),
                inliers=dict(p1=q('inliers', 1), p5=q('inliers', 5), p50=q('inliers', 50), min=q('inliers', 0)), valid=dict(p1=q('valid', 1), p50=q('valid', 50), min=q('valid', 0)),
                ratio=dict(p1=q('ratio', 1), p5=q('ratio', 5), p50=q('ratio', 50), min=q('ratio', 0)),
                res_med_m=dict(p50=q('res_med', 50), p95=q('res_med', 95), p99=q('res_med', 99), max=q('res_med', 100)), res_p90_m=dict(p50=q('res_p90', 50), p99=q('res_p90', 99), max=q('res_p90', 100)),
                below_100_inliers=sum(1 for x in d if x['inliers'] < 100), min_range_m=dict(min=round(min(x['min_range'] for x in rows if x['min_range']), 3)))
    near = [x for x in d if x['min_range'] is not None and x['min_range'] < 0.35]; far = [x for x in d if x['min_range'] is not None and x['min_range'] >= 0.35]
    for name, grp in (('min_range<0.35', near), ('min_range>=0.35', far)):
        if grp: summ[name] = dict(n=len(grp), inliers_p5=round(float(np.percentile([x['inliers'] for x in grp], 5)), 1), valid_p5=round(float(np.percentile([x['valid'] for x in grp], 5)), 1),
                                   ratio_p5=round(float(np.percentile([x['ratio'] for x in grp], 5)), 3), res_med_p95=round(float(np.nanpercentile([x['res_med'] for x in grp], 95)), 4))
    json.dump(dict(summary=summ, rows=rows), open(out, 'w')); print(json.dumps(summ, indent=1))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
