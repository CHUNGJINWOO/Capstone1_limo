#!/usr/bin/env python3
"""CPU 처리 시간 측정(단일 프로세스). 사용: python3 -B tools/bench.py <run_id>  — 배타 잠금 안에서, 다른 시험과 겹치지 않게 실행.

장면 2개(평지, 올라가는 계단)의 합성 640×400 깊이로 analyze 전체와 칸 산포(bin_points) 구간, 보정 estimate_frame을 반복 측정한다.
GPU 병렬화 검토용 구간 분해이며 GPU 구현·측정은 없다."""
import json
import os
import platform
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'terrain'))
sys.path.insert(0, str(ROOT / 'tools'))
import analyze as A                     # noqa: E402
import calibrate as C                   # noqa: E402
import geometry as G                    # noqa: E402
import synth                            # noqa: E402


def pct(v):
    return {'median_ms': round(float(np.median(v)), 2), 'p95_ms': round(float(np.percentile(v, 95)), 2), 'max_ms': round(float(max(v)), 2)}


def main():
    out = ROOT / 'runs' / sys.argv[1]
    out.mkdir(parents=False, exist_ok=False)
    cpu = [l.split(':', 1)[1].strip() for l in open('/proc/cpuinfo') if l.startswith('model name')][0]
    res = {'cpu': cpu, 'affinity': sorted(os.sched_getaffinity(0)), 'numpy': np.__version__, 'python': platform.python_version(),
           'load_before': os.getloadavg(), 'cases': {}}
    cam = G.default_camera(0.185, 0.04)
    S = synth.scenes()
    for name in ('flat', 'stairs_up_05_30'):
        depth, up, _ = synth.render(S[name]['f'], cam)
        for stride in (1, 2, 4):
            p = A.Params(stride=stride, min_points=4 if stride < 4 else 2)
            rays = cam.rays(stride)
            total, binning = [], []
            for k in range(60):
                t0 = time.perf_counter()
                A.bin_points(depth, cam, p, rays)
                t1 = time.perf_counter()
                A.analyze(depth, cam, p, up=up, rays=rays)
                t2 = time.perf_counter()
                if k >= 10:
                    binning.append(1000 * (t1 - t0))
                    total.append(1000 * (t2 - t1))
            res['cases']['%s_stride%d' % (name, stride)] = {'analyze_total': pct(total), 'bin_points_only': pct(binning),
                                                            'pixels': int(depth[::stride, ::stride].size)}
    intr = {k: G.INTRINSICS_1127[k] for k in ('fx', 'fy', 'cx', 'cy')}
    depth, _, _ = synth.render(S['flat']['f'], cam)
    t = []
    rng = np.random.default_rng(0)
    for k in range(60):
        t0 = time.perf_counter()
        C.estimate_frame(depth, intr, C.CalParams(), rng)
        if k >= 10:
            t.append(1000 * (time.perf_counter() - t0))
    res['calibrate_estimate_frame'] = pct(t)
    res['load_after'] = os.getloadavg()
    (out / 'bench.json').write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == '__main__':
    main()
