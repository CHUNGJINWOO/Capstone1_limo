"""[격리 시험] 카메라·로봇 없이: 가짜 센서 → record.sh(압축 기록·감시) → bag 재생 + 복원 → 원본과 비교. 실제 장치·RTAB-Map 시험이 아니다."""
import json, os, subprocess, sys, time
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from tf2_msgs.msg import TFMessage

H = Path(__file__).resolve().parents[1]
OUT = Path(sys.argv[1])
fails = []
def check(c, m):
    print(('ok   ' if c else 'FAIL ') + m, flush=True)
    if not c: fails.append(m)

rclpy.init()
n = rclpy.create_node('fake_sensors')
pub = n.create_publisher
rgb, dep = pub(Image, '/camera/color/image_raw', 10), pub(Image, '/camera/depth/image_raw', 10)
ci, di = pub(CameraInfo, '/camera/color/camera_info', 10), pub(CameraInfo, '/camera/depth/camera_info', 10)
scan, odom, imu, tf = pub(LaserScan, '/scan', 10), pub(Odometry, '/odom', 10), pub(Imu, '/imu', 10), pub(TFMessage, '/tf', 10)
ekf = pub(Odometry, '/odometry/filtered', 10)
sent, rng = {}, np.random.default_rng(1)

def frame(i, color_h):
    stamp = n.get_clock().now().to_msg()
    d = rng.integers(0, 4000, (400, 640), np.uint16); d[:10] = 0
    c = np.full((color_h, 640, 3), (i * 7) % 255, np.uint8); c[100:200, 100:300] = (10, 200, 30)
    k = [455.0, 0.0, 320.0, 0.0, 455.0, 200.0, 0.0, 0.0, 1.0]
    m = Image(height=color_h, width=640, encoding='rgb8', step=1920, data=c.tobytes()); m.header.stamp = stamp; m.header.frame_id = 'camera_color_optical_frame'
    z = Image(height=400, width=640, encoding='16UC1', step=1280, data=d.tobytes()); z.header = m.header
    info = CameraInfo(height=color_h, width=640, k=k); info.header = m.header
    ci.publish(info); di.publish(CameraInfo(header=m.header, height=400, width=640, k=k)); rgb.publish(m); dep.publish(z)
    sent[(stamp.sec, stamp.nanosec)] = (d, c)
    s = LaserScan(header=m.header, angle_increment=.01, range_max=10., ranges=[1.0] * 100); scan.publish(s)
    o = Odometry(header=m.header); odom.publish(o); ekf.publish(o); imu.publish(Imu(header=m.header))
    a = TransformStamped(header=m.header, child_frame_id='base_footprint'); a.header = type(m.header)(stamp=stamp, frame_id='odom')
    b = TransformStamped(child_frame_id='odom'); b.header = type(m.header)(stamp=stamp, frame_id='map')
    tf.publish(TFMessage(transforms=[a, b]))

def record(name, color_h, extra, secs=14):
    sent.clear()
    p = subprocess.Popen([str(H / 'tools/record.sh'), str(OUT / name), str(secs), *extra], stdout=(OUT / (name + '.log')).open('x'), stderr=subprocess.STDOUT)
    i, start = 0, time.monotonic()
    while p.poll() is None:
        frame(i, color_h); i += 1
        end = start + i / 15                      # 생성 시간이 걸려도 15 Hz 일정
        while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.005)
    print('info %s fake input %.1f Hz' % (name, i / (time.monotonic() - start)), flush=True)
    return p.returncode

check(record('same', 400, []) == 0, 'record.sh succeeds with matching sizes')
original = dict(sent)
mon = [json.loads(l) for l in (OUT / 'same/monitor.jsonl').read_text().splitlines()]
busy = [m for m in mon if m['topics']['/scan']['hz'] > 5]
check(len(mon) >= 8 and busy and busy[-1]['topics']['/scan']['latency_ms'] is not None and busy[-1]['cpu_pct'] and busy[-1]['mem_mb'], 'monitor records rates, latency, per-core cpu, memory (%d lines)' % len(mon))
check(mon[-1]['topics']['/camera/color/image_raw' if '/camera/color/image_raw' in mon[-1]['topics'] else '/scan'] is not None, 'monitor topic table')

got = {'depth': [], 'rgb': [], 'info': [], 'tf': []}
n.create_subscription(Image, '/camera/depth/image_raw', got['depth'].append, 50)
n.create_subscription(Image, '/camera/color/image_raw', got['rgb'].append, 50)
n.create_subscription(CameraInfo, '/camera/color/camera_info', got['info'].append, 50)
n.create_subscription(TFMessage, '/tf', got['tf'].append, 200)
r = subprocess.Popen(['python3', '-s', '-B', str(H / 'tools/record_relay.py'), 'restore'], stdout=(OUT / 'restore.log').open('x'), stderr=subprocess.STDOUT)
t = time.monotonic() + 3
while time.monotonic() < t: rclpy.spin_once(n, timeout_sec=0.05)
play = subprocess.Popen(['ros2', 'bag', 'play', str(OUT / 'same/bag'), '--remap', '/tf:=/tf_bag'], stdout=(OUT / 'play.log').open('x'), stderr=subprocess.STDOUT)
while play.poll() is None: rclpy.spin_once(n, timeout_sec=0.01)
t = time.monotonic() + 2
while time.monotonic() < t: rclpy.spin_once(n, timeout_sec=0.01)
r.terminate(); r.wait(5)
keys = [(m.header.stamp.sec, m.header.stamp.nanosec) for m in got['depth']]
match = [k for k in keys if k in original]
check(len(got['depth']) >= 30 and len(match) == len(keys), 'restored depth frames keep original stamps: %d' % len(keys))
exact = sum(np.array_equal(np.frombuffer(bytes(m.data), np.uint16).reshape(400, 640), original[k][0]) for k, m in zip(keys, got['depth']) if k in original)
check(exact == len(match) and exact > 0, 'depth is lossless (%d/%d)' % (exact, len(match)))
rk = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in got['rgb']}
ik = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in got['info']}
check(rk and len(rk & ik) >= 0.9 * len(rk) and len(rk & set(keys)) >= 0.9 * len(rk), 'rgb, camera_info, depth share stamps')
rate = (len(keys) - 1) / ((keys[-1][0] - keys[0][0]) + (keys[-1][1] - keys[0][1]) * 1e-9)
check(3.5 <= rate <= 5.5, 'recorded pair rate %.1f Hz (target 5)' % rate)
frames = {t.header.frame_id for m in got['tf'] for t in m.transforms}
check(frames == {'odom'}, 'replay drops recorded map->odom, keeps odom TF: %s' % frames)

check(record('mismatch', 480, [], 9) == 4, 'size mismatch records nothing and fails (negative control)')
check(record('crop', 480, ['--crop-top'], 10) == 0 and '"cropped":' in (OUT / 'crop/relay.log').read_text(), '--crop-top records and reports cropping')
size = sum(f.stat().st_size for f in (OUT / 'same/bag').glob('*.db3')) / 1e6
print('info bag size %.1f MB for 14 s (random depth = worst case)' % size)
n.destroy_node(); rclpy.shutdown()

# 런치: 하드웨어 없이 EKF·관문만 / RTAB-Map 없음 / DB 덮어쓰기 거부
bundle = str(H.parent / 'd28_light_onboard_20261202_L1a0/deploy/dist/afternoon_1202_1530')
def launch(name, args, secs=12):
    p = subprocess.Popen(['ros2', 'launch', str(H / 'profile/rtabmap_trial.launch.py'), 'bundle:=' + bundle, 'hardware:=false', *args],
                         stdout=(OUT / name).open('x'), stderr=subprocess.STDOUT, start_new_session=True)
    try: p.wait(secs)
    except subprocess.TimeoutExpired:
        nodes = subprocess.run(['ros2', 'node', 'list', '--no-daemon'], capture_output=True, text=True, timeout=20).stdout
        os.killpg(p.pid, 2); p.wait(15)
        return None, nodes
    return p.returncode, ''
rc, nodes = launch('launch_sensors.log', ['rtabmap:=false'])
check(rc is None and '/ekf_filter_node' in nodes and '/light_safety' in nodes and 'slam' not in nodes and 'rtabmap' not in nodes, 'rtabmap:=false starts EKF + locked safety only: ' + nodes.replace('\n', ' '))
rc, _ = launch('launch_nodb.log', ['db:=' + str(OUT / 'new.db')])
check(rc not in (None, 0) and 'RTAB-Map' in (OUT / 'launch_nodb.log').read_text(), 'refuses without RTAB-Map packages')
(OUT / 'old.db').write_bytes(b'x')
rc, _ = launch('launch_olddb.log', ['db:=' + str(OUT / 'old.db')])
check(rc not in (None, 0) and '덮어쓰기 방지' in (OUT / 'launch_olddb.log').read_text() and (OUT / 'old.db').read_bytes() == b'x', 'refuses existing DB and leaves it untouched')
print('ALL_PASS' if not fails else 'FAILED %d' % len(fails))
sys.exit(1 if fails else 0)
