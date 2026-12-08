"""설치된 Depth 필터(process_cloud)의 단계별 연산 부담을 *합성 데이터* 로 노트북에서 측정(센서·로봇 불필요, 설치 코드 무수정).
단계: S0 rclpy 역직렬화(4 MB PointCloud2 구독 1건당) / S1 read_points+column_stack(stride) / S2 filter_points(NumPy 벡터화) / S3 create_cloud_xyz32 ×2 / 합계.
각 단계의 벽시계(ms)와 프로세스 CPU 시간(ms, 모든 스레드 합)을 함께 기록 → CPU/벽시계 비가 1을 크게 넘으면 BLAS 등 다중 스레드 사용·스핀 의심.
filtering.py·필터 순서는 로봇 설치본(SHA-256 b622ec77…)과 동일하며 point_cloud2.py(sensor_msgs_py 4.9.2)도 로봇과 해시 일치. numpy 버전만 다름(노트북 2.x / 로봇 1.26.4 사용자 설치)."""
import json, os, sys, time
import numpy as np
import rclpy.serialization as ser
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Transform
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from filtering_installed_copy import filter_points

N = int(sys.argv[1]) if len(sys.argv) > 1 else 60
W, H, STRIDE = 640, 400, 4
rng = np.random.default_rng(7)
xyz = np.full((H * W, 3), np.nan, np.float32)
valid = rng.random(H * W) < 0.737                      # 실측: 입력 64,000 중 유효 47,165(73.7%)
n = int(valid.sum()); z = rng.uniform(0.3, 2.4, n)
inwin = rng.random(n) < 0.455                          # 실측: 유효 중 장애물 마킹 약 45%(카메라 3 cm 가정 + 케이스 면)
y = np.where(inwin, rng.uniform(-0.31, 0.0, n), rng.uniform(0.02, 0.9, n))   # 카메라 y(아래) → 몸체 z = 0.03 - y
x = rng.uniform(-1.0, 1.0, n) * z * 0.5
xyz[valid] = np.column_stack([x, y, z]).astype(np.float32)
msg = PointCloud2(); msg.header.frame_id = 'camera_depth_optical_frame'; msg.header.stamp = Time(sec=1, nanosec=2)
msg.height, msg.width, msg.point_step, msg.row_step, msg.is_dense = H, W, 16, 16 * W, False
msg.fields = [PointField(name=n_, offset=o, datatype=PointField.FLOAT32, count=1) for n_, o in (('x', 0), ('y', 4), ('z', 8))]
buf = np.zeros((H * W, 4), np.float32); buf[:, :3] = xyz; msg.data = buf.tobytes()      # 4,096,000 B
raw_bytes = ser.serialize_message(msg)
tf = Transform(); tf.translation.x, tf.translation.z = 0.084, 0.03
tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = -0.5, 0.5, -0.5, 0.5
args = (0.20, 2.50, 0.025, 0.35, 0.19)
stats = {k: [] for k in ('S0_deserialize', 'S1_read_points', 'S2_filter_points', 'S3_create_cloud_x2', 'S4_serialize_x2_for_publish', 'TOTAL_S1_S3')}
cpu = {k: [] for k in stats}
def timed(name, fn):
    w0, c0 = time.perf_counter(), time.process_time(); r = fn(); w1, c1 = time.perf_counter(), time.process_time()
    stats[name].append((w1 - w0) * 1e3); cpu[name].append((c1 - c0) * 1e3); return r
for i in range(N + 5):
    keep = i >= 5                                       # 워밍업 5회 제외
    t0w, t0c = time.perf_counter(), time.process_time()
    timed('S0_deserialize', lambda: ser.deserialize_message(raw_bytes, PointCloud2))
    raw = timed('S1_read_points', lambda: point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=False))
    pts = np.column_stack([raw[k].ravel()[::STRIDE] for k in ('x', 'y', 'z')])
    marked, clear, counts = timed('S2_filter_points', lambda: filter_points(pts, tf, *args))
    o = timed('S3_create_cloud_x2', lambda: (point_cloud2.create_cloud_xyz32(msg.header, marked), point_cloud2.create_cloud_xyz32(msg.header, clear)))
    timed('S4_serialize_x2_for_publish', lambda: (ser.serialize_message(o[0]), ser.serialize_message(o[1])))
    if not keep:
        for d in (stats, cpu):
            for k in d: d[k] = d[k][:0] if k != 'TOTAL_S1_S3' else d[k]
        continue
    for d, v in ((stats, None), (cpu, None)): pass
    # 합계(S1~S3)는 개별 합으로 계산
q = lambda a, p: sorted(a)[min(len(a) - 1, int(p * len(a)))]
out = {'points_in': int(pts.shape[0]), 'counts': counts, 'msg_bytes': len(msg.data), 'env': {k: os.environ.get(k) for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS')}, 'numpy': np.__version__, 'cpu_count': os.cpu_count()}
tot_w = [sum(v) for v in zip(*[stats[k] for k in ('S1_read_points', 'S2_filter_points', 'S3_create_cloud_x2')])]
tot_c = [sum(v) for v in zip(*[cpu[k] for k in ('S1_read_points', 'S2_filter_points', 'S3_create_cloud_x2')])]
for k in ('S0_deserialize', 'S1_read_points', 'S2_filter_points', 'S3_create_cloud_x2', 'S4_serialize_x2_for_publish'):
    out[k] = {'wall_ms_p50': round(q(stats[k], .5), 2), 'wall_ms_p99': round(q(stats[k], .99), 2), 'cpu_ms_p50': round(q(cpu[k], .5), 2), 'cpu_over_wall': round(q(cpu[k], .5) / max(q(stats[k], .5), 1e-6), 2)}
out['S1_S3_total'] = {'wall_ms_p50': round(q(tot_w, .5), 2), 'cpu_ms_p50': round(q(tot_c, .5), 2), 'cpu_over_wall': round(q(tot_c, .5) / q(tot_w, .5), 2)}
print(json.dumps(out, ensure_ascii=False, indent=1))
