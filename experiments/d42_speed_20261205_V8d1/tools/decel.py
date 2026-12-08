#!/usr/bin/env python3
"""바퀴 속도가 0.12 m/s 이상에서 0.01 아래로 떨어진 구간의 시간·거리·감속도를 모은다(어떤 계층이 줄였는지는 구분하지 않는다).
사용(ROS setup): decel.py <새 출력 json> <bag> …"""
import json, sys
import numpy as np
sys.dont_write_bytecode = True
from speed import read

def events(bag):
    od = np.array(read(bag)[0]['/odom'])
    t = np.arange(od[0, 0], od[-1, 0], 0.02); v = np.interp(t, od[:, 0], od[:, 1])
    out = []; i = 0
    while i < len(v) - 1:
        if v[i] >= .12 and v[i + 1] < .12:
            j = i
            while j < len(v) - 1 and j - i < 150 and v[j] >= .01 and v[j] < .125: j += 1
            j = max(j, i + 1)
            k = i + 1
            while k < len(v) - 1 and k - i < 150 and .01 <= v[k] < .12: k += 1
            if v[k] < .01 and k - i < 150:
                out.append(((k - i) * .02, float(v[i:k].sum() * .02)))
            i = k
        i += 1
    return out

if __name__ == '__main__':
    e = np.array([x for b in sys.argv[2:] for x in events(b)])
    r = dict(events=len(e))
    if len(e):
        r.update(time_s_p50_p90_max=[round(float(x), 2) for x in np.percentile(e[:, 0], (50, 90, 100))],
                 distance_m_p50_p90_max=[round(float(x), 3) for x in np.percentile(e[:, 1], (50, 90, 100))],
                 mean_decel_mps2_p50=round(float(np.median(.11 / e[:, 0])), 2))
    with open(sys.argv[1], 'x') as f: json.dump(r, f)
    print(r)
