"""같은 합성 입력에 대한 filter_points 출력(마킹 점·clearing 점·카운트)의 해시를 낸다. 스레드 수/numpy 버전별로 *별도 프로세스*에서 실행해 비교한다."""
import hashlib, json, os, sys, numpy as np
from filtering_installed_copy import filter_points
rng = np.random.default_rng(7); H, W = 400, 640
xyz = np.full((H * W, 3), np.nan, np.float32); valid = rng.random(H * W) < 0.737; n = int(valid.sum()); z = rng.uniform(0.3, 2.4, n)
inwin = rng.random(n) < 0.455; y = np.where(inwin, rng.uniform(-0.31, 0.0, n), rng.uniform(0.02, 0.9, n)); x = rng.uniform(-1, 1, n) * z * 0.5
xyz[valid] = np.column_stack([x, y, z]).astype(np.float32)
class T: pass
tf = T(); tf.translation = T(); tf.rotation = T(); tf.translation.x, tf.translation.y, tf.translation.z = 0.084, 0.0, 0.03; tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w = -0.5, 0.5, -0.5, 0.5
m, c, counts = filter_points(xyz[::4], tf, 0.20, 2.50, 0.025, 0.35, 0.19)
h = lambda a: hashlib.sha256(np.ascontiguousarray(a).tobytes()).hexdigest()[:16]
print(json.dumps({'numpy': np.__version__, 'OPENBLAS_NUM_THREADS': os.environ.get('OPENBLAS_NUM_THREADS'), 'counts': counts, 'marked_sha': h(m), 'clear_sha': h(c), 'marked_shape': list(m.shape), 'clear_shape': list(c.shape)}))
