#!/usr/bin/env python3
"""[d49 A3/A5] manual9 의 실제 단차 오름 접근에서 기존 방식(고정 2.5 cm)과 후보 방법이 단차를 어떻게 보는지.

각 장면(오름 시작 1~4 s 전부터 0.2 s 간격)에서 앞 격자(x 0.45~1.3, |y|<0.15)에 HAZARD 가 하나라도 있으면 '막음'으로 센다.
로봇은 이 접근 두 번 모두 수동 조종으로 실제로 올라갔다. 사용: eval_real_climb.py <출력 json(새)>
"""
import datetime
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'terrain'))
sys.path.insert(0, str(HERE / 'tools'))
import data as D  # noqa: E402
import methods as M  # noqa: E402
from eval_methods import CORR_X, CORR_Y, NAMES, region, run  # noqa: E402


def main(out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    rec = D.Recording('manual9')
    result = {}
    for when in ('20:59:39', '21:11:07'):
        t0 = datetime.datetime.strptime('2026-12-05 ' + when, '%Y-%m-%d %H:%M:%S').timestamp()
        ts = np.arange(t0 - 2.0, t0 + 6.0, 0.02)
        pitch = -rec.tilt_deg(ts)[0]
        onset = float(ts[np.argmax(pitch > 1.8)])
        ids = [i for i, t in enumerate(rec.frames_t) if onset - 4.0 <= t <= onset - 0.2]
        counts = {n: [0, 0] for n in NAMES}
        for i in ids:
            rec.up_i = rec.up(rec.frames_t[i])
            rec.R_i = D.rotation_between(rec.up_i, rec.level)
            z = rec.depth[i].astype(np.float32) * 0.001
            for n in NAMES:
                c = region(run(rec, z, n), CORR_X, CORR_Y)
                counts[n][0] += int((c == M.HAZARD).any())
                counts[n][1] += 1
        result[when] = {n: {'blocked_frames': a, 'frames': b} for n, (a, b) in counts.items()}
        print(when, {n: f'{a}/{b}' for n, (a, b) in counts.items()})
    Path(out).write_text(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
