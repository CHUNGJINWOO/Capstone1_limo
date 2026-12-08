"""Depth 필터 시험 측정 노드(구독만, 발행·TF 조작 없음).
기록: 필터 출력(/depth_obstacles/points, /clearing_points) 수신 시각·stamp·점 수, /auto_mapping/depth_status JSON(코드 전환·카운터),
TF 조회(base_footprint ← 점군 frame, 최신·stamp 시점)와 값. 큰 원본 점군(4 MB)은 구독하지 않는다(C++ 관측자가 담당).
사용: measure_filter.py <run_dir> <duration_s>"""
import csv, json, sys, time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
out, dur = sys.argv[1], float(sys.argv[2])
rclpy.init(); n = rclpy.create_node('depth_filter_measure_c7d2')
now_ns = lambda: n.get_clock().now().nanoseconds
f = open(f'{out}/filter_samples.csv', 'w', newline=''); w = csv.writer(f); w.writerow(['topic', 'recv_ros_ns', 'stamp_ns', 'steady_ns', 'width', 'height', 'extra'])
st = open(f'{out}/status_events.jsonl', 'w')
tfl = open(f'{out}/tf_lookups.csv', 'w'); tfl.write('recv_ros_ns,frame,ok,latest_ok,tx,ty,tz,qx,qy,qz,qw,err\n')
last = {'code': None}
rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
def on_cloud(topic):
    def cb(m): w.writerow([topic, now_ns(), m.header.stamp.sec * 10**9 + m.header.stamp.nanosec, time.monotonic_ns(), m.width, m.height, m.header.frame_id])
    return cb
def on_status(m):
    d = json.loads(m.data); rec = {'recv_ros_ns': now_ns(), 'steady_ns': time.monotonic_ns(), 'code': d.get('code'), 'state': d.get('state')}
    for k in ('input_points', 'valid_points', 'obstacle_points', 'input_age_sec', 'output_age_sec', 'processing_sec', 'tf_wait_sec', 'source_frame', 'source_stamp_sec', 'message'):
        if k in d: rec[k] = d[k]
    rec['tf_timing'] = {k: v for k, v in d.get('tf_timing', {}).items() if k != 'resolved_wait_10ms_bins'}
    st.write(json.dumps(rec, ensure_ascii=False) + '\n')
    if d.get('code') != last['code']: last['code'] = d.get('code'); rec['transition'] = True; open(f'{out}/status_transitions.jsonl', 'a').write(json.dumps(rec, ensure_ascii=False) + '\n')
n.create_subscription(PointCloud2, '/depth_obstacles/points', on_cloud('/depth_obstacles/points'), rel)
n.create_subscription(PointCloud2, '/depth_obstacles/clearing_points', on_cloud('/depth_obstacles/clearing_points'), rel)
n.create_subscription(String, '/auto_mapping/depth_status', on_status, 10)
buf = Buffer(); TransformListener(buf, n)
def lookup():
    frame = last.get('frame', 'camera_depth_optical_frame')
    try:
        t = buf.lookup_transform('base_footprint', frame, rclpy.time.Time()); tr = t.transform.translation; q = t.transform.rotation
        tfl.write(f'{now_ns()},{frame},1,1,{tr.x:.4f},{tr.y:.4f},{tr.z:.4f},{q.x:.4f},{q.y:.4f},{q.z:.4f},{q.w:.4f},\n')
    except Exception as e:
        tfl.write(f'{now_ns()},{frame},0,0,,,,,,,,{type(e).__name__}\n')
    tfl.flush()
n.create_timer(1.0, lookup)
# 원본 점군 frame_id는 필터 상태의 source_frame에서 알아낸다
n.create_subscription(String, '/auto_mapping/depth_status', lambda m: last.update(frame=json.loads(m.data).get('source_frame', last.get('frame', 'camera_depth_optical_frame'))), 10)
end = time.monotonic() + dur
while time.monotonic() < end and rclpy.ok(): rclpy.spin_once(n, timeout_sec=0.1)
f.close(); st.close(); tfl.close(); n.destroy_node(); rclpy.shutdown()
