"""로봇에서 stdin으로 실행하는 센서 없는 합성 벤치마크(파일을 쓰지 않음). 실제 설치된 numpy·limo_depth_obstacles.filtering·sensor_msgs_py 사용.
호출 측이 `OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` 를 *python 시작 전*(NumPy 초기화 이전)에 환경으로 준다.
인자: 처리 Hz(4) 지속 초(20) 역직렬화 Hz(15, 구독 부담 모사) 중단 온도 °C(75).
기록(stdout JSON): 환경변수 적용·OpenBLAS 스레드 수(import 직후/행렬곱 후), 모듈 경로·해시, 호출별 처리시간 분포, 호출 간격 지터, 프로세스·스레드별 CPU, 온도 중단 조건."""
import hashlib, json, os, re, sys, time
def threads(): return int(re.search(r'Threads:\s*(\d+)', open('/proc/self/status').read()).group(1))
rep = {'env': {k: os.environ.get(k) for k in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS')}, 'threads_before_numpy': threads()}
import numpy as np
rep['numpy'] = {'version': np.__version__, 'file': np.__file__}; rep['threads_after_numpy_import'] = threads()
import rclpy.serialization as ser
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Transform
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2
import limo_depth_obstacles.filtering as F
rep['filtering'] = {'file': F.__file__, 'sha256': hashlib.sha256(open(F.__file__, 'rb').read()).hexdigest()[:16]}
HZ, DUR, DESER, TMAX = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
W, H, STRIDE = 640, 400, 4
rng = np.random.default_rng(7); xyz = np.full((H * W, 3), np.nan, np.float32); valid = rng.random(H * W) < 0.737; n = int(valid.sum()); z = rng.uniform(0.3, 2.4, n)
inwin = rng.random(n) < 0.455; y = np.where(inwin, rng.uniform(-0.31, 0.0, n), rng.uniform(0.02, 0.9, n)); x = rng.uniform(-1, 1, n) * z * 0.5
xyz[valid] = np.column_stack([x, y, z]).astype(np.float32)
msg = PointCloud2(); msg.header.frame_id = 'camera_depth_optical_frame'; msg.header.stamp = Time(sec=1, nanosec=2); msg.height, msg.width, msg.point_step, msg.row_step, msg.is_dense = H, W, 16, 16 * W, False
msg.fields = [PointField(name=k, offset=o, datatype=PointField.FLOAT32, count=1) for k, o in (('x', 0), ('y', 4), ('z', 8))]
buf = np.zeros((H * W, 4), np.float32); buf[:, :3] = xyz; msg.data = buf.tobytes(); raw_bytes = ser.serialize_message(msg)
tf = Transform(); tf.translation.x, tf.translation.z = 0.084, 0.03; tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = -0.5, 0.5, -0.5, 0.5
args = (0.20, 2.50, 0.025, 0.35, 0.19)
def temp(): return int(open('/sys/class/thermal/thermal_zone1/temp').read()) / 1000.0     # x86_pkg_temp
def task_cpu():
    r = {}
    for t in os.listdir('/proc/self/task'):
        try: f = open(f'/proc/self/task/{t}/stat').read().rsplit(')', 1)[1].split(); r[t] = int(f[11]) + int(f[12])
        except Exception: pass
    return r
def one():
    t0 = time.perf_counter(); raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=False)
    pts = np.column_stack([raw[k].ravel()[::STRIDE] for k in ('x', 'y', 'z')]); m, c, counts = F.filter_points(pts, tf, *args)
    a = point_cloud2.create_cloud_xyz32(msg.header, m); b = point_cloud2.create_cloud_xyz32(msg.header, c); ser.serialize_message(a); ser.serialize_message(b)
    return (time.perf_counter() - t0) * 1e3, counts
for _ in range(3): one()
rep['threads_after_warmup'] = threads(); rep['temp_start_c'] = temp(); HZ_I = 1.0 / HZ
HOT = TMAX
t_start = time.perf_counter(); c_start = time.process_time(); tk0 = task_cpu(); nxt = t_start; nd = t_start; lat = []; gaps = []; last = None; aborted = None; ndes = 0; tmax_seen = rep['temp_start_c']; nt = t_start
while time.perf_counter() - t_start < DUR:
    now = time.perf_counter()
    if now >= nt: tt = temp(); tmax_seen = max(tmax_seen, tt); nt += 1.0
    if tmax_seen >= HOT: aborted = f'온도 {tmax_seen} °C ≥ 중단 기준 {HOT}'; break
    if now >= nxt:
        ms, counts = one(); lat.append(ms); gaps.append((now - last) * 1e3 if last else None); last = now; nxt += HZ_I
    if DESER and now >= nd: ser.deserialize_message(raw_bytes, PointCloud2); nd += 1.0 / DESER; ndes += 1
    time.sleep(0.001)
wall = time.perf_counter() - t_start; cpu = time.process_time() - c_start; tk1 = task_cpu(); tick = os.sysconf('SC_CLK_TCK')
q = lambda a, p: round(sorted(a)[min(len(a) - 1, int(p * len(a)))], 3)
g = [x for x in gaps if x is not None]
rep.update({'aborted': aborted, 'duration_s': round(wall, 2), 'calls': len(lat), 'deserialize_calls': ndes, 'cores_used_process': round(cpu / wall, 4),
            'process_latency_ms': {'p50': q(lat, .5), 'p90': q(lat, .9), 'p99': q(lat, .99), 'max': round(max(lat), 3)}, 'call_interval_ms': {'p50': q(g, .5), 'min': round(min(g), 1), 'max': round(max(g), 1)},
            'per_thread_cpu_s': {t: round((tk1.get(t, 0) - tk0.get(t, 0)) / tick, 3) for t in tk1}, 'n_threads_end': threads(), 'temp_end_c': temp(), 'temp_max_seen_c': tmax_seen, 'counts_last': counts})
print(json.dumps(rep, ensure_ascii=False))
