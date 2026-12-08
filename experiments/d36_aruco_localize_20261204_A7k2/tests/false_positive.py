"""실제 녹화 영상(표지가 없는 장면)에서 아루코 오검출을 센다. 사용: false_positive.py <영상 …>"""
import collections, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'aruco'))
from frames import read_frames        # noqa: E402
import markers as M                   # noqa: E402
total, hits, big = 0, collections.Counter(), collections.Counter()
for f in sys.argv[1:]:
    n = k = 0
    for g in read_frames([f], step=5):
        n += 1
        for i, c in M.detect(g).items():
            hits[i] += 1; k += 1
            side = sum(((c[j] - c[(j + 1) % 4]) ** 2).sum() ** .5 for j in range(4)) / 4
            big[i] += side >= M.MIN_SIDE_PX
    total += n
    print(Path(f).parent.parent.name, Path(f).name, 'frames', n, 'detections', k, flush=True)
print('합계 장면', total, '· 검출', dict(hits), '· 24px 이상', dict(+big), '· 등록 대상(30~37) 검출', sum(v for i, v in hits.items() if 30 <= i <= 37))
sys.exit(0 if total else 1)
