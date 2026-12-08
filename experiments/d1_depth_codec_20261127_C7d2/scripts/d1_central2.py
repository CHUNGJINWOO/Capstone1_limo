#!/usr/bin/env python3
"""[D1-2 파생: d1_central.py → d1_central2.py] 추가: GROUP(all|ctl|depth), 환경변수 POLICY(safe|strict) — **디코더 오류 정책 시험**: safe=모든 예외를 *프레임 폐기*로 처리(운영 권고), strict=`CodecError` 만 잡고 그 밖의 예외는 그대로 전파(LZ4BlockError 결함 재현 → 프로세스 종료), 프레임별 판정 status(OK·HASH_MISMATCH·REJECT_CODEC·REJECT_OTHER) 기록, DEPTH_QOS(be|rel)·DEPTH_KL.
[원본 설명] [D1 가상망 시험] Central(노트북 역할) 쪽 프로세스: 센서를 구독·기록(표본별 원자료)하고 /ctrl 을 20 Hz 로 발행한다.
Depth 는 *무결성*을 end-to-end 로 확인한다: 수신 payload 를 복원(압축형은 기존 depthcodec.decode, CRC 포함)하고 원본 프레임의 SHA-1 과 비교 → ok=1/0.
(수신 시 복원 비용을 이 프로세스가 지므로 Central CPU 에 포함된다.) 구독 QoS 는 Edge 발행과 동일.
사용: python3 -s d1_central.py <초> <depth: none|raw|zstd3|rvl> <frames.npz> <원자료 csv>"""
import hashlib, math, os, sys, time, traceback, collections
import numpy as np
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from tf2_msgs.msg import TFMessage
sys.path.insert(0, '/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/capstone_ws/src/limo_depth_codec/scripts')
import depthcodec as dc
DUR, MODE, NPZ, OUT = float(sys.argv[1]), sys.argv[2], sys.argv[3], sys.argv[4]; GROUP = sys.argv[5] if len(sys.argv) > 5 else 'all'
POLICY = os.environ.get('POLICY', 'safe'); DEPTH_QOS, DEPTH_KL = os.environ.get('DEPTH_QOS', 'be'), int(os.environ.get('DEPTH_KL', '2'))
USE_CTL, USE_DEPTH = GROUP in ('all', 'ctl'), GROUP in ('all', 'depth') and MODE != 'none'
COV = [0.01 * (i + 1) for i in range(36)]; PER = {'/scan': 0.1, '/imu': 0.01, '/odom': 0.02, '/depth': 1 / 15}
def main():
    hashes = [hashlib.sha1(f.tobytes()).hexdigest() for f in np.load(NPZ)['depth']] if USE_DEPTH else []
    rclpy.init(); n = rclpy.create_node('d1_central'); rows = []; dec_ms = []; stat = collections.Counter(); died = None
    st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    def rec(topic, m, ok): s = st(m); rows.append(f'{topic},{round(s / PER[topic])},{s:.6f},{time.time():.6f},{int(ok)}\n')
    if USE_CTL: n.create_subscription(LaserScan, '/scan', lambda m: rec('/scan', m, m.header.frame_id == 'laser_link' and len(m.ranges) == 244), QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
    if USE_CTL: n.create_subscription(Imu, '/imu', lambda m: rec('/imu', m, m.header.frame_id == 'imu_link' and list(m.orientation_covariance) == COV[:9]), QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    if USE_CTL: n.create_subscription(Odometry, '/odom', lambda m: rec('/odom', m, m.header.frame_id == 'odom' and list(m.pose.covariance) == COV), QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE))
    if USE_CTL: n.create_subscription(TFMessage, '/tf_static', lambda m: rows.append(f'/tf_static,0,0,{time.time():.6f},1\n'), QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def on_depth(m):
        s = st(m); k = math.floor(s * 15 + 1e-6); i = k % len(hashes)   # round()는 .5에서 짝수로 반올림해 연속 프레임이 같은 k로 겹친다(첫 행렬 무효 원인) → floor 사용
        t_dec = time.perf_counter()
        status = 'OK'
        try:
            raw = bytes(m.data) if MODE == 'raw' else dc.decode(bytes(m.data)).data
            ok = hashlib.sha1(raw).hexdigest() == hashes[i] and m.header.frame_id == 'camera_depth_optical_frame'
            if not ok: status = 'HASH_MISMATCH'
        except dc.CodecError: ok = False; status = 'REJECT_CODEC'
        except Exception:
            if POLICY == 'strict': raise                   # 결함 재현: CodecError 만 잡는 호출자 → LZ4BlockError 가 콜백 밖으로 새어 프로세스가 죽는다
            ok = False; status = 'REJECT_OTHER'
        stat[status] += 1
        dec_ms.append((time.perf_counter() - t_dec) * 1000); rows.append(f'/depth,{k},{s:.6f},{time.time():.6f},{int(ok)},{status}\n')
    if USE_DEPTH:
        n.create_subscription(Image if MODE == 'raw' else CompressedImage, '/depth', on_depth, QoSProfile(depth=DEPTH_KL, reliability=ReliabilityPolicy.RELIABLE if DEPTH_QOS == 'rel' else ReliabilityPolicy.BEST_EFFORT))
    p_ctrl = n.create_publisher(TwistStamped, '/ctrl', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)) if USE_CTL else None
    t_disc = time.time() + 2.0
    while time.time() < t_disc: rclpy.spin_once(n, timeout_sec=0.01)
    PUB = DUR - 8   # vnet3_run.sh 는 Central 에 (발행 초 + 8) 을 넘긴다 → 실제 발행 구간
    t0 = math.ceil(time.time()) + 0.5; k = 0; end = t0 + DUR + 3
    try:
      while time.time() < end:
        now = time.time(); t = t0 + k * 0.05
        if USE_CTL and now >= t and k * 0.05 <= PUB + 2:
            m = TwistStamped(); m.header.frame_id = 'ctrl'; m.header.stamp.sec, m.header.stamp.nanosec = int(t), int(round((t - int(t)) * 1e9)) % 1_000_000_000
            m.twist.linear.x = 0.0; p_ctrl.publish(m); k += 1
        rclpy.spin_once(n, timeout_sec=0.0005)
    except BaseException as e:   # strict 정책의 미처리 예외 등: 기록은 남기고 프로세스는 비정상 종료(원인 보존)
        died = f'{type(e).__name__}: {str(e)[:80]}'; traceback.print_exc()
    finally:
        open(OUT, 'w').write('topic,k,stamp,recv,ok,status\n' + ''.join(r if r.count(',') >= 5 else r.rstrip('\n') + ',\n' for r in rows))
        d = np.array(dec_ms) if dec_ms else np.zeros(1)
        print(f'CENTRAL_DONE rows={len(rows)} ctrl_sent={k} depth_decode_ms_p50={np.percentile(d, 50):.2f} p99={np.percentile(d, 99):.2f} status={dict(stat)} died={died}', flush=True)
    if died: sys.exit(3)
    rclpy.shutdown()
if __name__ == '__main__': main()
