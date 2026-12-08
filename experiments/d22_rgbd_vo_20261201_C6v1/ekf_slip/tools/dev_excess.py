#!/usr/bin/env python3
"""개발 주행 기록에서 '바퀴 속력 − ICP 속력'(ICP 표본 시각마다, 둘 다 앞 W초 평균; r1 은 바퀴 0.3 s·ICP 순간값) 분포. 적응 공분산의 문턱을 정하는 데만 쓴다.
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <새 결과 파일>"""
import sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import common as C


def one(args):
    p, W = args
    d = C.read(p)
    w, icp, info = d['wheel'], d['icp'], d['info']
    infos = dict(zip(np.round(info[:, 0], 6), info[:, 2]))
    rows = []
    for x in icp:
        h = x[0]
        part = w[(w[:, 0] > h - W) & (w[:, 0] <= h + 0.02), 2]
        ip = icp[(icp[:, 0] > h - W) & (icp[:, 0] <= h + 1e-6), 2]
        if len(part) < 5 or abs(part.mean()) < 0.05 or len(ip) < max(3, int(7 * W)):
            continue
        i = infos.get(round(h, 6), np.nan)
        rows.append((h, abs(part.mean()) - abs(ip.mean()), bool(np.isfinite(i) and i < C.core.LOW_FORWARD_INFO), abs(part.mean())))
    return p, rows


if __name__ == '__main__':
    out = Path(sys.argv[1])
    assert not out.exists()
    lines = []
    for W in (0.6, 1.0):
        with Pool(8) as pool:
            res = pool.map(one, [(p, W) for p in C.DEV_DRIVE], chunksize=1)
        lines.append('== 창 %.1f s' % W)
        allr = [r for _, rr in res for r in rr]
        for name, sel in (('관측 가능', [r for r in allr if not r[2]]), ('퇴화 표시', [r for r in allr if r[2]])):
            e = np.array([r[1] for r in sel])
            lines.append('%s: 표본 %d, 초과 p50 %.3f p90 %.3f p95 %.3f p99 %.3f 최대 %.3f' % (name, len(e), *np.percentile(e, [50, 90, 95, 99]), e.max()) if len(e) else name + ': 0')
        lines.append('문턱·연속 표본 수별 "불일치" 표시 비율(관측 가능, 켜짐=연속 N개 초과, 꺼짐=연속 N개 이하)과 켜진 구간 수')
        for th in (0.03, 0.04, 0.05, 0.06, 0.08):
            for n in (2, 3):
                on_n = tot = ev = 0
                for _, rr in res:
                    flag, up, dn, prev = False, 0, 0, None
                    for h, e, deg, _v in rr:
                        if prev is not None and h - prev > 0.35:
                            flag, up, dn = False, 0, 0
                        prev = h
                        if deg:
                            flag, up, dn = False, 0, 0
                            continue
                        up, dn = (up + 1, 0) if e > th else (0, dn + 1)
                        if not flag and up >= n:
                            flag, ev = True, ev + 1
                        elif flag and dn >= n:
                            flag = False
                        on_n += flag; tot += 1
                lines.append('  th %.2f N %d: %.2f %% (구간 %d, 표본 %d)' % (th, n, 100 * on_n / tot, ev, tot))
    out.write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
