#!/usr/bin/env python3
"""[Claude-06] ICP guard 후보를 실제 rclpy 노드로 격리 실행(합성 방 스캔 10 Hz, 첫 스캔과 40번째에 angle_increment=0).
대조: 원본 노드는 고정돼야 하고 후보는 이동을 따라가야 한다. tools/run_icp.sh로만 실행."""
import json, math, os, signal, subprocess, sys, time
from pathlib import Path
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

L = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(L.parents[1] / 'd25_icp_ekf_20261201_C6i1/icp'))
import synth                                           # noqa: E402


def main():
    assert os.environ.get('ROS_DOMAIN_ID') == '228'
    rundir = Path(sys.argv[1]).resolve(); rundir.mkdir(parents=True)
    scans, truth = synth.generate('room_straight', 0)[:2]
    true_x = float(truth[-1, 0] - truth[0, 0])
    rclpy.init(); node = rclpy.create_node('scan_rig')
    res = []
    for name, f in (('orig_control', L / 'icp/lidar_scan_matcher_odom_node.py.orig6e8246a7'), ('candidate', L / 'icp/lidar_scan_matcher_odom_node.py')):
        script = rundir / (name + '_node.py'); script.write_bytes(f.read_bytes())
        proc = subprocess.Popen([sys.executable, '-s', '-B', '-u', str(script), '--ros-args', '-p', 'laser_x_offset:=0.103'], stdout=open(rundir / (name + '.log'), 'x'), stderr=subprocess.STDOUT, start_new_session=True)
        odom, diag = [], []
        pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        subs = [node.create_subscription(Odometry, '/odometry/lidar_odom', lambda m: odom.append((m.pose.pose.position.x, m.twist.twist.linear.x)), 50),
                node.create_subscription(Float32MultiArray, '/diagnostics/f4_latency', lambda m: diag.append(list(m.data)), 50)]
        try:
            end = time.monotonic() + 10
            while (pub.get_subscription_count() < 1 or node.count_publishers('/odometry/lidar_odom') < 1) and time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.5); t0 = time.monotonic()
            for i, s in enumerate(scans):
                while time.monotonic() - t0 < i * 0.1:
                    rclpy.spin_once(node, timeout_sec=0.01)
                m = LaserScan(); m.header.stamp = node.get_clock().now().to_msg(); m.header.frame_id = 'laser_link'
                m.angle_min, m.angle_increment, m.range_min, m.range_max = float(s.angle_min), 0.0 if i in (0, 40) else float(s.angle_increment), 0.01, 64.0
                m.angle_max = m.angle_min + m.angle_increment * (len(s.ranges) - 1); m.ranges = [float(r) for r in s.ranges]
                pub.publish(m)
            e = time.monotonic() + 1.0
            while time.monotonic() < e:
                rclpy.spin_once(node, timeout_sec=0.05)
            r = {'name': name, 'scans': len(scans), 'odom_n': len(odom), 'x_end': odom[-1][0] if odom else None, 'true_x': true_x, 'finite': all(math.isfinite(v) for o in odom for v in o),
                 'inlier_tail': [d[3] for d in diag[-3:]], 'alive': proc.poll() is None}
            ok = bool(odom) and abs(odom[-1][0] - true_x) < 0.2 and r['odom_n'] > 150 and r['alive']
            r['verdict'] = ('PASS' if ok else 'FAIL') if name == 'candidate' else ('CONTROL_FROZEN' if odom and abs(odom[-1][0]) < 0.05 else 'CONTROL_FAILED')
            res.append(r); print(json.dumps(r), flush=True)
        finally:
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL); proc.wait(3)
            for sb in subs:
                node.destroy_subscription(sb)
            node.destroy_publisher(pub)
            e = time.monotonic() + 2.0
            while time.monotonic() < e:
                rclpy.spin_once(node, timeout_sec=0.05)
    (rundir / 'result.json').write_text(json.dumps(res, indent=1))
    node.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
