"""DIAGNOSTIC: independent /scan receiver (separate process) -> one JSON row per scan: receipt monotonic_ns + header stamp.
Compared with gate_trace.py's Gate-side /scan callback times (same CLOCK_MONOTONIC), it separates delivery (DDS / publisher)
delay from delay inside the Gate process. Read-only: subscribes /scan and /stall_detector/status_json only (no velocity topics)."""
import json, os, sys, time
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1' and os.environ.get('ROS_DOMAIN_ID') not in (None, '', '0', '77')
import rclpy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
f = open(sys.argv[1], 'x', buffering=1)
rclpy.init(); n = rclpy.create_node('scan_witness')
n.create_subscription(LaserScan, '/scan', lambda m: f.write(json.dumps({'m': time.monotonic_ns(), 'k': 'scan', 's': m.header.stamp.sec + m.header.stamp.nanosec * 1e-9}) + '\n'), 50)
n.create_subscription(String, '/stall_detector/status_json', lambda m: f.write(json.dumps({'m': time.monotonic_ns(), 'k': 'status'}) + '\n'), 50)
try: rclpy.spin(n)
except Exception: pass
