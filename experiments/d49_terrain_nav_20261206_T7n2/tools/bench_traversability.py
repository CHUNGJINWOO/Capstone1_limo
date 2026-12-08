#!/usr/bin/env python3
"""[d49] 고도 격자 누적(build)과 직진 판정(classify)의 노트북 단일 스레드 지연 측정.

원리: 판정 한 번은 '과거 약 6 s 의 깊이 장면을 odom 으로 현재 좌표에 모으기' + '두 바퀴 자국을 따라 높이 변화 검사'
두 단계다. 어느 쪽이 비용인지 나눠 잰다. 결과는 노트북 값이며 LIMO(온보드) 성능이 아니다.

사용: /usr/bin/python3 -s -B tools/bench_traversability.py <출력 json(새)>
"""
import json
import resource
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'terrain'))
sys.path.insert(0, str(HERE / 'tools'))
import data as D  # noqa: E402
import eval_traversability as E  # noqa: E402
import traversability as T  # noqa: E402
from eval_methods import traversed  # noqa: E402


def stats(v):
    v = np.array(v)
    return {k: round(float(f), 1) for k, f in (('p50', np.percentile(v, 50)), ('p95', np.percentile(v, 95)),
                                               ('p99', np.percentile(v, 99)), ('max', v.max()))}


def main(out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    rec = D.Recording('west2')
    pool = [i for i in range(0, len(rec.frames_t), 4) if traversed(rec, i)][:100]
    build, judge, frames = [], [], []
    for i in pool:
        t = rec.frames_t[i]
        a = time.perf_counter()
        m = E.build(rec, t)
        b = time.perf_counter()
        T.classify(m, 0.50, 0.90)
        c = time.perf_counter()
        build.append(1000 * (b - a))
        judge.append(1000 * (c - b))
        frames.append(len(E.history(rec, t)))
    res = {'n': len(pool), 'history_frames_median': int(np.median(frames)), 'build_ms': stats(build), 'classify_ms': stats(judge),
           'peak_rss_mb': round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024), 'machine': '노트북 CPU, numpy 단일 프로세스'}
    Path(out).write_text(json.dumps(res, ensure_ascii=False, indent=1))
    print(json.dumps(res, ensure_ascii=False))


if __name__ == '__main__':
    main(sys.argv[1])
