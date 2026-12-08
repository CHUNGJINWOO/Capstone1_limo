#!/usr/bin/env python3
"""[d49 A1/A2] 단차 통과의 기울기 모양(주행거리 대 pitch). 자이로를 사건 직전 기준에서 적분해 가속도의 충격 영향을 줄인다.

원리: 휠베이스 L 인 로봇이 '수직 턱'을 지나면 앞바퀴가 떨어지는 순간 pitch 가 급히 asin(h/L) 로 뛰고 L 만큼 유지된다.
길이 ℓ≥L 인 경사면이면 pitch 가 L 에 걸쳐 서서히 오른다. 바퀴 반경(약 4~5 cm)이 턱을 둥글게 만들어 둘의 차이는 줄어든다.
사용: step_profile.py <출력 png(새)> <step_events_map.json>
"""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'terrain'))
import data as D  # noqa: E402
from step_events import read  # noqa: E402

PICK = {'field1205_b9_bag_170830': '17:11:20', 'field1205_b9_bag_172717': '17:32:41', 'field1205_b10_bag_183622': '18:38:13',
        'field1205_b9_bag_173953': '17:42:49', 'field1205_b7_bag_150406': '15:18:13', 'field1205_b9_bag_164855': '16:50:43'}


def main(out, events):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    rows = []
    fig, ax = plt.subplots(2, 3, figsize=(14, 6.5), sharey=True)
    panels = iter(ax.ravel())
    for r in json.load(open(events)):
        key = Path(r['bag']).parent.name
        if key not in PICK:
            continue
        e = next(x for x in r['events'] if x['time'] == PICK[key])
        imu, odom, *_ = read(str(D.ROOT / r['bag']))
        t = imu[:, 0]
        t0 = next(v for v in t if time.strftime('%H:%M:%S', time.localtime(v)) == e['time'])
        base = (t >= t0 - 2.0) & (t < t0)
        bias = imu[base, 5].mean()                          # 자이로 y 영점(사건 직전 2 s)
        s = (t >= t0 - 0.5) & (t <= t0 + max(4.0, e['duration_s']))
        dt = np.gradient(t[s])
        gyro_pitch = np.degrees(np.cumsum((imu[s, 5] - bias) * dt))   # +y 회전 = 앞이 숙음
        v = np.interp(t[s], odom[:, 0], odom[:, 4])
        dist = np.cumsum(np.abs(v) * dt)
        dz = -np.cumsum(v * np.sin(np.radians(gyro_pitch)) * dt) * 1000
        a = next(panels)
        a.plot(dist, gyro_pitch, color='#2a78d6', label='pitch (gyro) [deg]')
        a.plot(dist, dz / 5, color='#eb6834', label='height change [mm]/5')
        a.axhline(0, color='#999', lw=0.6)
        a.set_title(f"{e['time']}  map x{e['map_xy'][0]} y{e['map_xy'][1]} heading {e['map_heading_deg']}°", fontsize=9)
        a.set_xlabel('wheel odometry distance [m]')
        k = int(np.argmax(np.abs(gyro_pitch)))
        half = np.abs(gyro_pitch) > 0.5 * np.abs(gyro_pitch[k])
        i = k
        while i > 0 and half[i - 1]:
            i -= 1
        j = i
        while j > 0 and np.abs(gyro_pitch[j]) > 0.15 * np.abs(gyro_pitch[k]):
            j -= 1
        rows.append({'time': e['time'], 'peak_pitch_deg': round(float(gyro_pitch[k]), 2), 'rise_15to50pct_m': round(float(dist[i] - dist[j]), 3),
                     'net_dz_mm': round(float(dz[-1]), 1), 'min_or_max_dz_mm': round(float(dz[np.argmax(np.abs(dz))]), 1),
                     'wheelbase_asin_mm': round(float(200 * np.sin(np.radians(abs(gyro_pitch[k])))), 1)})
    ax[0, 0].legend(fontsize=8)
    fig.suptitle('LIMO crossing the level change near map x = -0.8 (IMU gyro + wheel odometry, not tape-measured)')
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    Path(out).with_suffix('.json').write_text(json.dumps(rows, indent=1))
    for r in rows:
        print(r)


if __name__ == '__main__':
    main(*sys.argv[1:])
