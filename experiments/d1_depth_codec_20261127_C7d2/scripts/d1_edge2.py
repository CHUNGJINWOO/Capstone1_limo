#!/usr/bin/env python3
"""[D1-2 파생: d1_edge.py → d1_edge2.py] 추가: ① GROUP(all|ctl|depth) — 용도별 혼합 RMW 시험에서 센서·제어와 Depth 를 *다른 프로세스(다른 RMW)* 로 분리 ② 임의 코덱 이름(zstd1·lz4·png3 등 depthcodec 이 아는 이름) ③ 환경변수 DEPTH_QOS(be|rel)·DEPTH_KL ④ 손상 주입 CORRUPT_PCT(%)·CORRUPT_SEED — Central 디코더가 오류 프레임에서 죽거나 잘못된 센서 데이터를 내지 않는지 시험하고, 손상한 순번을 `<csv>.corrupt.csv` 로 남긴다.
[원본 설명] [D1 가상망 시험] Edge(LIMO 역할) 쪽 프로세스: 센서를 발행하고 Central 의 /ctrl(제어) 메시지를 수신·기록한다.
기존 `scripts/distributed/vnet/sensor_pub.py`(분산 작업트리)의 주기·QoS·메시지 형태를 그대로 따르고(재사용, 원본 무수정), 다음을 더했다:
  ① **실제 H107 Depth**: 3개 bag 중 하나의 실프레임(npz)을 15 Hz 로 순환 발행. 형태 선택: none | raw(sensor_msgs/Image 16UC1 0.5 MB)
     | zstd3·rvl(sensor_msgs/CompressedImage, format "16UC1; ldc1 <코덱>", payload = LDC1 컨테이너 — 기존 depthcodec.py). 압축은 시작 전에 한꺼번에 해 둔다(여기서는 *전송*을 보므로).
  ② /ctrl(Central→Edge, TwistStamped 20 Hz Reliable KL10) 수신 기록 → 센서 대량 전송과 제어 메시지의 상호 간섭 측정.
시계: 같은 호스트의 두 netns = 같은 커널 시계(Data Age 가 정확한 편도 지연+발행 지연). 실제 두 호스트에서는 시간 동기가 별도 필요.
사용: python3 -s d1_edge.py <초> <depth: none|raw|zstd3|rvl> <frames.npz> <원자료 csv>"""
import array, math, os, random, sys, time
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from tf2_msgs.msg import TFMessage
sys.path.insert(0, '/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/capstone_ws/src/limo_depth_codec/scripts')
import depthcodec as dc
DUR, MODE, NPZ, OUT = float(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4]; GROUP = sys.argv[5] if len(sys.argv) > 5 else 'all'
DEPTH_QOS, DEPTH_KL = os.environ.get('DEPTH_QOS', 'be'), int(os.environ.get('DEPTH_KL', '2')); CORRUPT_PCT, SEED = float(os.environ.get('CORRUPT_PCT', '0')), int(os.environ.get('CORRUPT_SEED', '7'))
USE_CTL, USE_DEPTH = GROUP in ('all', 'ctl'), GROUP in ('all', 'depth') and MODE != 'none'
COV = [0.01 * (i + 1) for i in range(36)]
def stamp(m, t): m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9)) % 1_000_000_000
def main():
    frames = np.load(NPZ)['depth'] if MODE != 'none' else None
    blobs = None
    if MODE != 'raw' and MODE != 'none':
        blobs = [dc.encode(dc.DepthImage('16UC1', 640, 400, 1280, 0, f.tobytes()), MODE) for f in frames]   # rclpy 는 uint8[] 에 array.array('B') 를 받는다(numpy 배열은 거부)
    elif MODE == 'raw':
        blobs = [f.tobytes() for f in frames]
    rclpy.init(); n = rclpy.create_node('d1_edge')
    p_scan = n.create_publisher(LaserScan, '/scan', QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    p_imu = n.create_publisher(Imu, '/imu', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    p_odom = n.create_publisher(Odometry, '/odom', QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
    p_tfs = n.create_publisher(TFMessage, '/tf_static', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    msgT = Image if MODE == 'raw' else CompressedImage
    p_depth = n.create_publisher(msgT, '/depth', QoSProfile(depth=DEPTH_KL, reliability=ReliabilityPolicy.RELIABLE if DEPTH_QOS == 'rel' else ReliabilityPolicy.BEST_EFFORT)) if USE_DEPTH else None
    rows = []; corrupted = []; rcorr = random.Random(SEED)
    if USE_CTL: n.create_subscription(TwistStamped, '/ctrl', lambda m: rows.append(f'/ctrl,{round((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9) / 0.05)},{m.header.stamp.sec + m.header.stamp.nanosec * 1e-9:.6f},{time.time():.6f},1\n'),
                          QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    ts = TransformStamped(); ts.header.frame_id, ts.child_frame_id = 'base_footprint', 'laser_link'; ts.transform.translation.x, ts.transform.rotation.w = 0.103, 1.0
    if USE_CTL: p_tfs.publish(TFMessage(transforms=[ts]))
    t_disc = time.time() + 2.0
    while time.time() < t_disc: rclpy.spin_once(n, timeout_sec=0.01)   # discovery 동안에도 /ctrl 구독 처리
    t0 = math.ceil(time.time()) + 0.5
    nxt = {'scan': 0, 'imu': 0, 'odom': 0, 'depth': 0}; per = {'scan': 0.1, 'imu': 0.01, 'odom': 0.02, 'depth': 1 / 15}; end = t0 + DUR
    while time.time() < end:
        now = time.time()
        for k in ('imu', 'odom', 'scan', 'depth'):
            if k == 'depth' and not USE_DEPTH: continue
            if k != 'depth' and not USE_CTL: continue
            t = t0 + nxt[k] * per[k]
            if now >= t:
                if k == 'scan':
                    m = LaserScan(); m.header.frame_id = 'laser_link'; m.angle_min, m.angle_max = -math.pi, math.pi; m.angle_increment = 2 * math.pi / 243
                    m.range_min, m.range_max, m.scan_time = 0.12, 12.0, 0.1; m.ranges = [2.0 + 0.1 * math.sin(i * 0.1 + nxt[k]) for i in range(244)]; stamp(m, t); p_scan.publish(m)
                elif k == 'imu':
                    m = Imu(); m.header.frame_id = 'imu_link'; m.orientation.w = 1.0; m.orientation_covariance = COV[:9]; m.angular_velocity_covariance = COV[9:18]
                    m.linear_acceleration_covariance = COV[18:27]; stamp(m, t); p_imu.publish(m)
                elif k == 'odom':
                    m = Odometry(); m.header.frame_id, m.child_frame_id = 'odom', 'base_footprint'; m.pose.pose.orientation.w = 1.0; m.pose.covariance = COV; m.twist.covariance = COV; stamp(m, t); p_odom.publish(m)
                else:
                    i = math.floor(t * 15 + 1e-6) % len(blobs)   # 절대 순번 k=round(stamp×15) 로 프레임을 고른다(수신 쪽이 stamp 만으로 같은 프레임을 복원해 SHA-1 비교)
                    m = msgT(); m.header.frame_id = 'camera_depth_optical_frame'; stamp(m, t)
                    if MODE == 'raw': m.height, m.width, m.encoding, m.is_bigendian, m.step = 400, 640, '16UC1', 0, 1280
                    else: m.format = f'16UC1; ldc1 {MODE}'
                    payload = blobs[i]
                    if CORRUPT_PCT > 0 and MODE != 'raw' and rcorr.random() < CORRUPT_PCT / 100:
                        mode = ('bitflip', 'truncate', 'zero_head', 'garbage_tail', 'byteset')[len(corrupted) % 5]; b = bytearray(payload)
                        if mode == 'bitflip': j = rcorr.randrange(len(b)); b[j] ^= 1 << rcorr.randrange(8)
                        elif mode == 'truncate': b = b[:rcorr.randrange(1, len(b))]
                        elif mode == 'zero_head': b[40:48] = b'\0' * 8
                        elif mode == 'garbage_tail': b += b'\xff' * 33
                        else: b[rcorr.randrange(40, len(b))] = rcorr.randrange(256)
                        payload = bytes(b); corrupted.append((int(math.floor(t * 15 + 1e-6)), mode))
                    m.data = array.array('B', payload) if MODE != 'raw' else array.array('B', payload); p_depth.publish(m)
                nxt[k] += 1
        rclpy.spin_once(n, timeout_sec=0.0005)   # /ctrl 수신 처리(발행 루프와 같은 스레드 — 실제 Edge 노드의 단일 스레드 실행기 가정)
    print(f'EDGE_DONE t0={t0} sent={nxt} ctrl_rows={len(rows)}', flush=True)
    t_end = t0 + DUR + 4.0   # Central 의 /ctrl 발행 구간(DUR+2 s)보다 늦게까지 수신 — 종료 시점 차이로 제어 손실이 과대 집계되지 않게
    while time.time() < t_end: rclpy.spin_once(n, timeout_sec=0.01)
    open(OUT, 'w').write('topic,k,stamp,recv,ok\n' + ''.join(rows)); open(OUT + '.corrupt.csv', 'w').write('k,mode\n' + ''.join(f'{a},{b}\n' for a, b in corrupted)); rclpy.shutdown()
if __name__ == '__main__': main()
