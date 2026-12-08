#!/usr/bin/env python3
"""[노트북] 녹화 켬/끔 구간의 명령 나이(180 ms 지연)·CPU·온도를 같은 실행의 기록으로 비교한다.

사용: check_ab.py <light_runs/실행 폴더(복사본)> <카메라 session.json>... [--skip 30]

학습 메모: 시각은 모두 LIMO 시계라 보정이 필요 없다. 숫자만 낸다. 표본이 0 인 구간은 '정상'이 아니라 '자료 없음'이다.
180 ms 현상은 실행을 시작할 때 정해져 계속되는 모양이었으므로, 한 실행 안의 비교로 '녹화가 시작 빈도를 바꾸지 않는다'를
증명할 수는 없다. 그 판단에는 녹화 켬/끔으로 나눈 여러 번의 기동이 필요하다.
"""
import argparse
import json
import re
from pathlib import Path

GUARD = re.compile(rb'\[(\d{9,}\.\d+)\] \[limo_base\]: GUARD_STATE .*?stamp_age_ms=([0-9.]+)')


def pct(values, q):
    values = sorted(values)
    return values[min(len(values) - 1, int(q * len(values)))] if values else None


def summarize(ages, heat):
    row = {'guard_lines': len(ages), 'heat_samples': len(heat)}
    if ages:
        row.update(bad_ge_70ms=sum(a >= 70 for a in ages), bad_fraction=round(sum(a >= 70 for a in ages) / len(ages), 4),
                   age_p50_ms=pct(ages, 0.5), age_p99_ms=pct(ages, 0.99), age_max_ms=max(ages))
    if heat:
        total = [h['cpu']['cpu'] for h in heat]
        temp = [h['temp_c'].get('Package id 0') for h in heat if h.get('temp_c', {}).get('Package id 0') is not None]
        thr = [h['throttle'].get('package_throttle_count') for h in heat if h.get('throttle')]
        rec = [sum(p[0] for p in h.get('proc', []) if 'limo_cam_record' in str(p[1])) for h in heat]
        astra = [sum(p[0] for p in h.get('proc', []) if 'camera' in str(p[1]) or 'astra' in str(p[1])) for h in heat]
        row.update(cpu_total_mean_pct=round(sum(total) / len(total), 1), cpu_total_p99_pct=pct(total, 0.99),
                   package_temp_max_c=max(temp) if temp else None, package_throttle_delta=(thr[-1] - thr[0]) if thr else None,
                   recorder_cpu_mean_pct_of_core=round(sum(rec) / len(rec), 2), astra_cpu_mean_pct_of_core=round(sum(astra) / len(astra), 1))
    return row


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run', type=Path)
    ap.add_argument('sessions', type=Path, nargs='+')
    ap.add_argument('--skip', type=float, default=30, help='실행 시작 직후 제외(초)')
    a = ap.parse_args(argv)
    ages = [(float(m[1]), float(m[2])) for m in GUARD.finditer((a.run / 'launch.log').read_bytes())]
    heat = []
    if (a.run / 'heat.jsonl').is_file():
        for line in (a.run / 'heat.jsonl').read_text().splitlines():
            try:
                heat.append(json.loads(line))
            except ValueError:
                pass
    windows = []
    for path in a.sessions:
        s = json.loads(path.read_text())
        windows.append((s['start_epoch'], s['stop_epoch'], s.get('stop_reason')))
    first = min([t for t, _ in ages] + [h['t'] for h in heat] or [0])
    on = lambda t: any(b <= t <= e for b, e, _ in windows)
    keep = lambda t: t >= first + a.skip
    result = {'run': str(a.run), 'windows': [{'start': b, 'stop': e, 'seconds': round(e - b, 1), 'stop_reason': r} for b, e, r in windows],
              'recording_on': summarize([v for t, v in ages if keep(t) and on(t)], [h for h in heat if keep(h['t']) and on(h['t'])]),
              'recording_off': summarize([v for t, v in ages if keep(t) and not on(t)], [h for h in heat if keep(h['t']) and not on(h['t'])])}
    result['insufficient_data'] = [k for k in ('recording_on', 'recording_off') if result[k]['guard_lines'] < 60]
    print(json.dumps(result, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
