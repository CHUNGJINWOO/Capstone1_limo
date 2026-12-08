#!/usr/bin/env python3
"""프레임당 처리 시간과 CPU 시간. 시험 잠금 안에서 실행. 사용(ROS source 뒤): python3 -s -B tools/bench.py <run_id>"""
import json, os, platform, sys, time
import cv2, numpy as np
from common import ROOT, load
import rgbd_vo as V
out = ROOT / 'runs' / sys.argv[1]; out.mkdir(exist_ok=False)
frames, K, T, _ = load()
res = {'cpu': [l.split(':', 1)[1].strip() for l in open('/proc/cpuinfo') if l.startswith('model name')][0], 'cv2': cv2.__version__,
       'affinity_cpus': len(os.sched_getaffinity(0)), 'load_before': os.getloadavg()}
for threads in (1, 4):
    cv2.setNumThreads(threads)
    p = V.Params()
    t = {'decode_jpeg_gray': [], 'features': [], 'pnp': [], 'rotation': []}
    raw = [cv2.imencode('.jpg', f['gray'], [cv2.IMWRITE_JPEG_QUALITY, 80])[1] for f in frames[:200]]
    prev = None
    c0, w0 = time.process_time(), time.perf_counter()
    for f, buf in zip(frames[:200], raw):
        a = time.perf_counter(); cv2.imdecode(buf, cv2.IMREAD_GRAYSCALE)
        b = time.perf_counter(); fr = V.Frame(f['gray'], f['depth'], K, p)
        c = time.perf_counter()
        if prev is not None:
            V.estimate(prev, fr, T, p); d = time.perf_counter(); V.estimate_rotation(prev, fr, T, p); e = time.perf_counter()
            t['pnp'].append(d - c); t['rotation'].append(e - d)
        t['decode_jpeg_gray'].append(b - a); t['features'].append(c - b); prev = fr
    wall, cpu = time.perf_counter() - w0, time.process_time() - c0
    res['threads_%d' % threads] = {k: {'median_ms': round(1000 * float(np.median(v)), 2), 'p95_ms': round(1000 * float(np.percentile(v, 95)), 2)} for k, v in t.items()}
    res['threads_%d' % threads].update(frames=200, wall_ms_per_frame=round(1000 * wall / 200, 2), cpu_ms_per_frame=round(1000 * cpu / 200, 2),
                                       one_core_percent_at_20hz=round(cpu / 200 * 20 * 100, 1))
res['load_after'] = os.getloadavg()
(out / 'bench.json').write_text(json.dumps(res, indent=1)); print(json.dumps(res, indent=1))
