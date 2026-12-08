#!/usr/bin/env python3
"""H107 실프레임 코덱 벤치 *작업자*: 한 데이터셋 × 한 코덱을 별도 프로세스로 측정한다(RSS·CPU 시간이 코덱별로 깨끗하게 분리되도록).
사용: python3 -s bench_codec_worker.py <frames.npz> <codec> <passes> > result.json
재사용: 코덱 구현은 기존 `capstone_ws/src/limo_depth_codec/scripts/depthcodec.py`(분산 작업트리, 읽기 전용 import)를 그대로 쓴다 — 새 코덱 코드를 만들지 않는다.
  codec 이름: raw rvl png1 png3 lz4 zstd1 zstd3. 컨테이너(LDC1: 40 B 헤더 + CRC32 2개)를 포함한 *실제 전송 단위* 로 측정한다.
측정: 프레임마다 인코드·디코드 지연(ns, perf_counter), 컨테이너 크기, 비트 일치(복원 == 원본), 프로세스 CPU 시간·최대 RSS. 단일 스레드(OPENBLAS/OMP=1, cv2 스레드 1)."""
import json, os, resource, sys, time
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1'); os.environ.setdefault('OMP_NUM_THREADS', '1')
sys.path.insert(0, '/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/capstone_ws/src/limo_depth_codec/scripts')
import numpy as np
import depthcodec as dc
try:
    import cv2; cv2.setNumThreads(1)
except Exception:
    pass
npz, codec, passes = sys.argv[1], sys.argv[2], int(sys.argv[3])
Z = np.load(npz); F = Z['depth']; N, H, W = F.shape
imgs = [dc.DepthImage('16UC1', W, H, W * 2, 0, F[i].tobytes()) for i in range(N)]
rss_base = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss      # KiB: 데이터 적재 직후(코덱 작업 전)
for i in range(min(5, N)):                                         # 워밍업(결과 폐기)
    dc.decode(dc.encode(imgs[i], codec))
c0, w0 = time.process_time(), time.perf_counter()
enc, dec, size, exact, errs = [], [], [], 0, 0
for p in range(passes):
    pe, pd = [], []
    for i in range(N):
        t0 = time.perf_counter_ns(); blob = dc.encode(imgs[i], codec); t1 = time.perf_counter_ns()
        try:
            out = dc.decode(blob)
        except Exception:
            errs += 1; out = None
        t2 = time.perf_counter_ns()
        pe.append(t1 - t0); pd.append(t2 - t1)
        if p == 0: size.append(len(blob))
        if out is not None and out.data == imgs[i].data and (out.width, out.height, out.step, out.encoding) == (W, H, W * 2, '16UC1'): exact += 1
    enc.append(pe); dec.append(pd)
cpu, wall = time.process_time() - c0, time.perf_counter() - w0
rss_peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
q = lambda a, p: float(np.percentile(a, p))
E, D = np.array(enc) / 1e6, np.array(dec) / 1e6             # (passes, N) ms
raw = W * H * 2; S = np.array(size)
json.dump(dict(npz=os.path.basename(npz), codec=codec, frames=N, passes=passes, raw_bytes=raw,
    ratio=dict(p50=q(raw / S, 50), p5=q(raw / S, 5), p95=q(raw / S, 95), min=float((raw / S).min()), max=float((raw / S).max()), mean_total=float(raw * N / S.sum())),
    container_bytes=dict(p50=q(S, 50), p95=q(S, 95), max=int(S.max())),
    encode_ms={k: q(E, v) for k, v in (('p50', 50), ('p95', 95), ('p99', 99))} | dict(max=float(E.max()), mean=float(E.mean())),
    decode_ms={k: q(D, v) for k, v in (('p50', 50), ('p95', 95), ('p99', 99))} | dict(max=float(D.max()), mean=float(D.mean())),
    pass_median_encode_ms=[float(np.median(r)) for r in E], pass_median_decode_ms=[float(np.median(r)) for r in D],
    exact_roundtrip=f'{exact}/{N * passes}', decode_errors=errs,
    cpu_s=cpu, wall_s=wall, cpu_over_wall=cpu / wall,
    sustainable_fps_encode_1core=1000.0 / float(E.mean()), sustainable_fps_decode_1core=1000.0 / float(D.mean()), sustainable_fps_pipeline_1core=1000.0 / float(E.mean() + D.mean()),
    load_fraction_at_15hz=dict(encode=15 * float(E.mean()) / 1000, decode=15 * float(D.mean()) / 1000),
    rss_kib=dict(base_after_load=rss_base, peak=rss_peak, delta=rss_peak - rss_base)), sys.stdout)
