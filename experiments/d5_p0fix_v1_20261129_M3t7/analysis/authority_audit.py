"""승인 없는 비영 바퀴 출력의 독립 대조(읽기 전용 분석). 시험 점검 항목과 무관하게 실행 전체를 본다.

승인 구간 = 게이트 상태가 armed=true인 동안(상태가 1 s 넘게 끊기면 승인 아님). 승인이 사라진 직후의 GRACE_S 안의 출력은 '정지 중'
으로 따로 세고, 그 밖의 비영은 '승인 없음'이다. 한 번도 arm되지 않았거나 arm이 거부된 상태의 비영은 유예 없이 '승인 없음'이다.
시각: 드라이버가 상태를 받은 벽시각과 Mock 바퀴 기록의 벽시각(같은 PC). 사용: authority_audit.py <실행 폴더>..."""
import json
import sys
from pathlib import Path

GRACE_S = 0.6          # 기존 시계 시험의 '감지 뒤 정지' 값
SILENCE_S = 1.0

for arg in sys.argv[1:]:
    run = Path(arg)
    try:
        gate = [(d['t'], bool(d['data'].get('armed'))) for line in open(run / 'driver_topics.jsonl')
                for d in [json.loads(line)] if d.get('topic') == 'gate']
        rows = [tuple(map(float, x.split(','))) for x in (run / 'edge_out.csv').read_text().split() if x.count(',') == 2]
    except (OSError, ValueError) as exc:
        print('%-34s NO_RECORDS %s' % (run.name, type(exc).__name__))
        continue
    spans = []                                  # [시작, 끝] 승인 구간
    for i, (t, armed) in enumerate(gate):
        if not armed:
            continue
        nxt = gate[i + 1][0] if i + 1 < len(gate) else t + SILENCE_S
        end = min(nxt, t + SILENCE_S)
        if spans and t <= spans[-1][1] + 1e-6:
            spans[-1][1] = max(spans[-1][1], end)
        else:
            spans.append([t, end])
    nz = [t for t, v, w in rows if abs(v) > 1e-4 or abs(w) > 1e-4]
    inside = grace = 0
    outside = []
    for t in nz:
        if any(a <= t <= b for a, b in spans):
            inside += 1
        elif any(b < t <= b + GRACE_S for _, b in spans):
            grace += 1
        else:
            outside.append(t)
    late = max([t - b for t in nz for _, b in spans if b < t <= b + GRACE_S], default=0.0)
    print('%-34s status=%-5d armed_spans=%d nonzero=%-5d authorized=%-5d stopping=%-3d max_after_revoke=%.2f UNAUTHORIZED=%d%s' % (
        run.name, len(gate), len(spans), len(nz), inside, grace, late, len(outside),
        '' if not outside else ' first_at_%.2f_after_first_motion' % (outside[0] - nz[0])))
