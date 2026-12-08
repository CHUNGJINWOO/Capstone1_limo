"""**분석 전용(코드에 적용하지 않음)**: 기록된 프로브(오프셋·왕복)로, 지금 판정(최신 프로브 하나)과 '최근 N개 중 가장 좁은 상한'을 비교한다.
상한_i = |offset_i| + RTT_i/2 (drift 항은 2 s 창에서 0.3 ms 이하라 무시). 각 프로브의 상한은 그 시점의 참 오차에 대한 유효한 상한이므로
(시계 점프가 없다면) 창 안의 최솟값도 상한이다. 점프는 별도의 벽시각·boottime 연속성 검사가 담당한다. 20 ms 예산은 바꾸지 않는다."""
import json
import sys

for run in sys.argv[1:]:
    seen, b = None, []
    for x in open('runs/%s/net_status.jsonl' % run):
        c = json.loads(x)['adapter'].get('clock_sync') or {}
        v, o = c.get('probe_rtt_ns'), c.get('offset_ns')
        if v is not None and o is not None and v != seen:
            seen = v
            b.append((abs(o) + v / 2) / 1e6)
    for n in (1, 4, 8):
        w = [min(b[max(0, i - n + 1):i + 1]) for i in range(len(b))]
        first = next((i for i, v in enumerate(w) if v > 20), None)
        print('%-22s window=%d probes=%d over20ms=%d first_over_at=%s max=%.1f' % (run, n, len(w), sum(v > 20 for v in w), first, max(w) if w else 0))
