"""승인 없는 비영 바퀴 출력의 판정 규칙(순수 함수 하나 + 읽기 전용 실행). 3A3 제안과 같은 규칙이다.
허용: 승인 구간(게이트 armed=true, 상태가 1 s 넘게 끊기면 승인 아님) 안의 출력, 그리고 승인이 사라지기 직전부터 **끊기지 않고 이어지던**
출력이 STOP_S 안에 멈추는 것. 그 밖(승인 전, 거부 뒤, 한 번 멈춘 뒤의 새 출력, STOP_S 초과)은 한 건이라도 위반이다."""
import json
import sys
from pathlib import Path

STOP_S, SILENCE_S, CONTIGUOUS_S = 0.6, 1.0, 0.1


def unauthorized(gate, refusals, rows):
    """gate: [(t, armed)], refusals: [t], rows: [(t, v, w)] → (위반 시각 목록, 정지 중으로 센 행 수)."""
    spans = []
    for i, (t, armed) in enumerate(gate):
        if armed:
            end = min(gate[i + 1][0] if i + 1 < len(gate) else t + SILENCE_S, t + SILENCE_S)
            if spans and t <= spans[-1][1] + 1e-6:
                spans[-1][1] = max(spans[-1][1], end)
            else:
                spans.append([t, end])
    bad, stopping, chain = [], 0, None          # chain: 승인 구간에서 시작해 끊기지 않은 마지막 비영 시각
    for t, v, w in rows:
        if abs(v) <= 1e-4 and abs(w) <= 1e-4:
            chain = None                       # 한 번 0이 되면 승인 없는 재출발은 정지로 보지 않는다
            continue
        if any(a <= t <= b for a, b in spans):
            chain = t
            continue
        ended = [b for _, b in spans if b < t]
        b = ended[-1] if ended else None
        if (b is not None and chain is not None and t - chain <= CONTIGUOUS_S and t - b <= STOP_S
                and not any(b <= r <= t for r in refusals)):
            chain = t
            stopping += 1
        else:
            bad.append(t)
            chain = None
    return bad, stopping


def read(run):
    gate, refusals = [], []
    for line in open(run / 'driver_topics.jsonl'):
        d = json.loads(line)
        if d.get('topic') == 'gate':
            gate.append((d['t'], d['data'].get('armed') is True))
        elif d.get('topic') == 'event' and d['data'].get('type') == 'arm_rejected':
            refusals.append(d['t'])
    rows = [tuple(map(float, x.split(','))) for x in (run / 'edge_out.csv').read_text().split() if x.count(',') == 2]
    return gate, refusals, rows


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        run = Path(arg)
        try:
            gate, refusals, rows = read(run)
        except (OSError, ValueError):
            print(run.parts[-3].split('_2026')[0], run.name, 'NO_RECORDS')
            continue
        bad, stopping = unauthorized(gate, refusals, rows)
        nz = sum(1 for _, v, w in rows if abs(v) > 1e-4 or abs(w) > 1e-4)
        print(run.parts[-3].split('_2026')[0], run.name, 'nonzero=%d stopping=%d VIOLATIONS=%d' % (nz, stopping, len(bad)),
              'wd=%s' % ('1' if 'watchdog_chain=1' in (run / 'env.txt').read_text() else '0') if (run / 'env.txt').exists() else '')
