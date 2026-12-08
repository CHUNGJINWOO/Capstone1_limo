#!/usr/bin/env python3
"""[EKF 분석] 표시 유지 시간(꺼짐 지연)의 영향: 표시 비율·횟수. 값 고르기: 개발 기록, 분리는 같은 값으로 확인만.
사용(저장소 루트, ROS source 뒤): python3 -s -B <이 파일> <새 결과 파일>"""
import sys
from multiprocessing import Pool
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).parent))
import common as C
import display_rules as D


def main():
    out = Path(sys.argv[1])
    assert not out.exists()
    L = []
    with Pool(8) as pool:
        for name, bags in (('개발', C.DEV_DRIVE), ('분리', C.HELD_DRIVE)):
            data = pool.map(D.prep, bags, chunksize=1)
            for hold in (0.0, 1.0, 2.0):
                n = 0
                on = np.zeros(4); ep = np.zeros(4); dur = {1: [], 3: []}
                for d in data:
                    f = D.flags(*d[1:], 2.0, 0.7)
                    it, m = d[3], f[:, 0]
                    n += m.sum()
                    for c in (1, 3):
                        last, prev, start = -1e9, False, 0.0
                        for k, t in enumerate(it):
                            if not m[k]:
                                if prev and t - last > hold:
                                    dur[c].append(last - start); prev = False
                                continue
                            if f[k, c]:
                                last = t
                            shown = f[k, c] or t - last <= hold
                            if shown and not prev:
                                start = t; ep[c] += 1
                            if prev and not shown:
                                dur[c].append(t - start)
                            prev = shown
                            on[c] += shown
                mins = n * 0.1 / 60
                L.append('%s 유지 %.0f s: ' % (name, hold) + ' · '.join('U%d 표시 %.1f%%, %.1f회/분, 지속 중앙 %.1f s' % (c, 100 * on[c] / n, ep[c] / mins, np.median(dur[c]) if dur[c] else 0) for c in (1, 3)))
    out.write_text('\n'.join(L) + '\n')
    print('\n'.join(L))


if __name__ == '__main__':
    main()
