"""[T-A 준비] 11-30 실차 Central 상태 기록의 시계 프로브에 T-A 규칙을 대입해, 운영자 재승인이 얼마나 자주 필요할지 추정한다(오프라인).

사용: python3 -I integ/ta/ta_replay.py <net_status.jsonl이 있는 폴더>...
모형: 초과 프로브(worst > 20 ms) 하나면 차단. 그 뒤 HOLD_S 동안 초과가 없으면 다시 승인 가능. 운영자는 REARM_S 뒤에 재승인·맵핑 재개를 마친다
      (가정값). 구간 전체가 한도 밖인 프로브(|오프셋| - 불확실도 > 20 ms)는 T-A에서도 영구 래치라 따로 센다.
한계: 판정 코드를 실행한 것이 아니다. 만료 사유(CLOCK_PROBE_EXPIRED 등)는 빠진다. 불확실도는 왕복/2로 근사. 기록은 80~400 s로 짧고
      그날 그 장소의 무선이다. 기숙사 무선에는 그대로 쓸 수 없다.
"""
import json
import sys

LIMIT_MS, HOLD_S, REARM_S = 20.0, 10.0, 15.0

for d in sys.argv[1:]:
    seen = {}
    for line in open(d + '/net_status.jsonl'):
        r = json.loads(line)
        c = (r.get('adapter') or {}).get('clock_sync') or {}
        s = c.get('probe_seq')
        if s is not None and s not in seen and all(c.get(k) is not None for k in ('probe_rtt_ns', 'offset_ns', 'worst_abs_error_ns')):
            seen[s] = (r['t_mono'], c['probe_rtt_ns'] / 1e6, c['offset_ns'] / 1e6, c['worst_abs_error_ns'] / 1e6)
    p = sorted(seen.values())
    if len(p) < 60:
        print('==', d, 'INCONCLUSIVE: 프로브', len(p))
        continue
    t0 = p[0][0] + 30.0                                   # 시작 30 s는 제외(기존 분석과 같은 기준)
    v = [x for x in p if x[0] >= t0]
    if len(v) < 60:
        print('==', d, 'INCONCLUSIVE: 30 s 뒤 프로브', len(v))
        continue
    dur = v[-1][0] - v[0][0]
    bad = [x for x in v if x[3] > LIMIT_MS]
    outside = [x for x in bad if abs(x[2]) - x[1] / 2 > LIMIT_MS]
    spans, start, last_bad, cuts = [], v[0][0], None, 0   # 승인 가능 구간 [시작, 끝], 열린 상태에서 끊긴 횟수
    for x in v:
        if x[3] > LIMIT_MS:
            if start is not None:
                spans.append((start, x[0]))
                cuts += 1
            start, last_bad = None, x[0]
        elif start is None and x[0] - last_bad >= HOLD_S:
            start = x[0]
    if start is not None:
        spans.append((start, v[-1][0]))
    open_s = sum(b - a for a, b in spans)
    usable = [max(0.0, b - a - REARM_S) for a, b in spans]
    print('== %s  분석 %.0f s, 프로브 %d, 초과 %d, 구간 전체가 한도 밖 %d' % (d.rstrip('/').split('/')[-1], dur, len(v), len(bad), len(outside)))
    print('   열린 상태에서 끊김 %.2f회/분 | 승인 가능 시간 %.0f%% | 재승인 %g s 가정 시 이동 가능 시간 %.0f%% | 한 번에 이어진 최장 %.0f s'
          % (cuts / dur * 60, 100 * open_s / dur, REARM_S, 100 * sum(usable) / dur, max(usable, default=0)))
