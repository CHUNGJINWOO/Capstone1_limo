"""[d48] Phase 8: 실제로 '도착해 멈춘' 구간을 12-05 기록에서 센다(읽기 전용). 정지 정답은 실제 정지 영상·자세에만 만든다.

자료: field1205_b7/tour.jsonl 목표 결과, 모든 field1205 bag 의 /odometry/filtered, UVC·압축 RGB 영상 시각.
도착 정지 = goal SUCCEEDED 뒤 다음 목표 전까지 EKF 속도 < 0.02 m/s 이고 yaw 속도 < 3°/s 인 연속 시간.
수동 주행 정지 = 2 m 이상 움직인 뒤 3 s 이상 같은 기준으로 멈춘 구간(도착 의도는 알 수 없음).
사용: (d45 env) python find_stops.py
"""
import bisect
import json
import math
import sys
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'd45_alpamayo_train_20261205_T3k1/scripts'))
import build_gazebo_subset as G                 # noqa: E402
import build_limo1205_manual_subset as M        # noqa: E402
import build_limo1205_subset as B               # noqa: E402


def speeds(times, odo):
    """각 EKF 표본의 속도: 앞뒤 0.25 s 창의 이동·회전."""
    out = []
    for i, t in enumerate(times):
        a = bisect.bisect_left(times, t - 0.25)
        b = bisect.bisect_right(times, t + 0.25) - 1
        dt = times[b] - times[a]
        if dt < 0.3:
            out.append(None)
            continue
        pa, pb = odo[a][1], odo[b][1]
        ya, yb = (math.atan2(2 * (p[6] * p[5] + p[3] * p[4]), 1 - 2 * (p[4] ** 2 + p[5] ** 2)) for p in (pa, pb))
        out.append((math.dist(pa[:2], pb[:2]) / dt, abs(math.degrees(math.remainder(yb - ya, 2 * math.pi))) / dt))
    return out


def still(v):
    return v is not None and v[0] < 0.02 and v[1] < 3


def frames_in(stamps, lo, hi):
    return bisect.bisect_right(stamps, hi) - bisect.bisect_left(stamps, lo)


def main():
    times, odo = B.ekf_samples()
    v = speeds(times, odo)
    uvc = B.uvc_frames()
    rgbd = B.rgbd_frames()
    manual = M.manual_recordings()
    man_frames = {}
    for name, dbs in manual.items():
        fr = []
        for db in dbs:
            fr += [G.compressed(d)[0] for d in B.bag_messages(db, '/rec/rgb/compressed')]
        man_frames[name] = sorted(fr)
    ustamp, rstamp = [f[0] for f in uvc], [f[0] for f in rgbd]
    uval = [f[0] for f in uvc if f[1] == B.VAL_RECORDING]

    rows = [json.loads(x) for x in open(B.FIELD / 'field1205_b7/tour.jsonl', encoding='utf-8')]
    sent_t = sorted(r['t'] for r in rows if r['event'] == 'goal_sent')
    arrivals, outcomes = [], Counter()
    sent = None
    for r in rows:
        if r['event'] == 'goal_sent':
            sent = r
        elif r['event'] in ('abort', 'tour_stopped', 'cancel_sent'):
            outcomes[(r['event'], str(r.get('reason') or r.get('problem') or r.get('why'))[:70])] += 1
        elif r['event'] == 'goal_done' and sent:
            outcomes[('goal_done', r['status'])] += 1
            if r['status'] == 'SUCCEEDED':
                t0 = r['t']
                nxt = next((t for t in sent_t if t > t0), t0 + 60)
                i = bisect.bisect_left(times, t0)
                # 결과 통보 직후 2 s 안에 멈춘 시점부터 연속 정지 시간
                while i < len(times) and times[i] < t0 + 2 and not still(v[i]):
                    i += 1
                j = i
                while j < len(times) and times[j] < nxt and still(v[j]) and (j == i or times[j] - times[j - 1] < 0.5):
                    j += 1
                dur = times[j - 1] - times[i] if j > i else 0.0
                a, b = (times[i], times[j - 1]) if j > i else (t0, t0)
                arrivals.append({'name': sent.get('name'), 'clock': r['clock'], 'sent_t': sent['t'], 'done_t': t0, 'still_s': round(dur, 1),
                                 'still_from': a, 'still_to': b, 'uvc_frames': frames_in(ustamp, a, b), 'rgbd_frames': frames_in(rstamp, a, b),
                                 'uvc_frames_drive': frames_in(ustamp, sent['t'], b),
                                 'rgbd_frames_drive': frames_in(rstamp, sent['t'], b),
                                 'val_recording': bool(uval) and uval[0] <= t0 <= uval[-1]})
            sent = None

    manual_stops = {}
    for name, fr in sorted(man_frames.items()):
        if not fr:
            continue
        i = bisect.bisect_left(times, fr[0])
        end = bisect.bisect_right(times, fr[-1])
        moved, last, found = 0.0, None, []
        while i < end:
            if still(v[i]):
                j = i
                while j < end and still(v[j]) and (j == i or times[j] - times[j - 1] < 0.5):
                    j += 1
                if times[j - 1] - times[i] >= 3 and moved >= 2:
                    found.append({'from': times[i], 'to': times[j - 1], 's': round(times[j - 1] - times[i], 1),
                                  'moved_before_m': round(moved, 1), 'frames': frames_in(fr, times[i], times[j - 1])})
                    moved = 0.0
                i = max(j, i + 1)
                last = None
                continue
            p = odo[i][1][:2]
            if last is not None:
                moved += math.dist(last, p)
            last = p
            i += 1
        manual_stops[name] = {'frames': len(fr), 'duration_s': round(fr[-1] - fr[0], 1), 'stops': found}

    usable = [a for a in arrivals if a['still_s'] >= 1 and (a['uvc_frames'] or a['rgbd_frames'])]
    out = {'arrivals_total': len(arrivals), 'arrivals_with_still_video': len(usable),
           'usable_train_not_val': sum(not a['val_recording'] for a in usable),
           'arrivals': arrivals, 'outcomes': {f'{k[0]}:{k[1]}': n for k, n in outcomes.items()}, 'manual_stops': manual_stops}
    with open(HERE / 'runs/stops.json', 'x') as f:
        json.dump(out, f, ensure_ascii=False, indent=1)
    print({k: out[k] for k in ('arrivals_total', 'arrivals_with_still_video', 'usable_train_not_val')})
    for a in arrivals:
        print(a['clock'], a['name'], a['still_s'], a['uvc_frames'], a['rgbd_frames'], a['uvc_frames_drive'], a['rgbd_frames_drive'], a['val_recording'])
    print(out['outcomes'])
    for n, m in manual_stops.items():
        print(n, m['frames'], m['duration_s'], [(s['s'], s['moved_before_m'], s['frames']) for s in m['stops']])


main()
