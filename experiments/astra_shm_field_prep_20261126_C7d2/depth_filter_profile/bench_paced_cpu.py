"""필터 파이프라인(S1~S3)을 실제 처리 주기(4 Hz)로 돌리며 *프로세스 총 CPU 시간*(모든 스레드, 호출 사이 대기·스핀 포함)을 잰다.
가설: filter_points 의 (N×3)@(3×3) 행렬곱이 OpenBLAS 다중 스레드를 깨워, 호출 사이에도 워커 스레드가 한동안 스핀 대기 → 4 Hz에서 여러 코어가 계속 바쁨.
출력: cores_used = Δprocess_time / Δwall (1.0 = 코어 1개 상시 사용). OPENBLAS_NUM_THREADS=1 과 비교한다."""
import os, sys, time, importlib.util
import numpy as np
spec = importlib.util.spec_from_file_location('b', 'bench_filter_pipeline.py')
src = open('bench_filter_pipeline.py').read().split("stats = {k:")[0].replace("N = int(sys.argv[1]) if len(sys.argv) > 1 else 60", "N = 0")
ns = {'__name__': 'x', 'sys': sys}; exec(compile(src, 'b', 'exec'), ns)
point_cloud2, filter_points, msg, tf, args, STRIDE, ser, PointCloud2 = (ns[k] for k in ('point_cloud2', 'filter_points', 'msg', 'tf', 'args', 'STRIDE', 'ser', 'PointCloud2'))
raw_bytes = ns['raw_bytes']
hz = float(sys.argv[1]); dur = float(sys.argv[2]); deser_hz = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
def one():
    raw = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=False)
    pts = np.column_stack([raw[k].ravel()[::STRIDE] for k in ('x', 'y', 'z')])
    m, c, _ = filter_points(pts, tf, *args)
    point_cloud2.create_cloud_xyz32(msg.header, m); point_cloud2.create_cloud_xyz32(msg.header, c)
for _ in range(5): one()
t0, c0 = time.perf_counter(), time.process_time(); nxt = t0; nd = t0; k = 0
while time.perf_counter() - t0 < dur:
    now = time.perf_counter()
    if now >= nxt: one(); k += 1; nxt += 1.0 / hz
    if deser_hz and now >= nd: ser.deserialize_message(raw_bytes, PointCloud2); nd += 1.0 / deser_hz
    time.sleep(0.001)
w, c = time.perf_counter() - t0, time.process_time() - c0
print(f"process hz={hz} deser_hz={deser_hz} dur={w:.1f}s calls={k} → cores_used={c / w:.3f} (OPENBLAS_NUM_THREADS={os.environ.get('OPENBLAS_NUM_THREADS')}, cpus={os.cpu_count()}, numpy={np.__version__})")
