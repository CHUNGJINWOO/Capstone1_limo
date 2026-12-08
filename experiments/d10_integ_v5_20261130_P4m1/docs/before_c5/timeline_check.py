"""승인 상태와 바퀴 출력의 시간선 대조(읽기 전용). 중단 도구보다 엄격하며 불확실은 PASS가 아니다.
상태 주기 0.2 s(실측). 인접 상태 간격이 G_S를 넘거나 앞뒤 상태가 없으면 그 출력은 UNCERTAIN이다.
행 분류: APPROVED(앞뒤 모두 armed) / BOUNDARY(해제 표본 구간, 이어지던 출력) / STOPPING(해제 뒤, 마지막 armed 관측부터 0.6 s 이내인
이어지던 출력) / UNCERTAIN / VIOLATION(승인 전, 거부 뒤, 멈춘 뒤 새 출력, 해제 관측 뒤 0.6 s 초과).
실행 판정: NO_RECORDS > VIOLATION > UNCERTAIN > CLEAR. 사용: timeline_check.py <실행 폴더>..."""
import bisect
import json
import sys
from pathlib import Path

STOP_S, G_S, CONTIGUOUS_S = 0.6, 0.3, 0.1


def classify(gate, refusals, rows):
    ts = [t for t, _ in gate]
    count = dict(APPROVED=0, BOUNDARY=0, STOPPING=0, UNCERTAIN=0, VIOLATION=0)
    first = {}
    chain, worst = None, 0.0
    for t, v, w in rows:
        if abs(v) <= 1e-4 and abs(w) <= 1e-4:
            chain = None
            continue
        i = bisect.bisect_right(ts, t) - 1
        chained = chain is not None and t - chain <= CONTIGUOUS_S
        why = ''
        if i < 0 or i + 1 >= len(gate):
            kind, why = 'UNCERTAIN', 'no_status_on_both_sides'
        elif gate[i + 1][0] - gate[i][0] > G_S:
            kind, why = 'UNCERTAIN', 'status_gap_%.2f' % (gate[i + 1][0] - gate[i][0])
        elif gate[i][1] and gate[i + 1][1]:
            kind = 'APPROVED'
        elif gate[i][1]:
            kind, why = ('BOUNDARY', '') if chained else ('UNCERTAIN', 'onset_at_revocation_sample')
        elif gate[i + 1][1]:
            kind, why = 'UNCERTAIN', 'onset_or_output_at_approval_sample'
        else:
            armed = [k for k in range(i + 1) if gate[k][1]]
            if not armed:
                kind, why = 'VIOLATION', 'before_any_approval'
            else:
                a = armed[-1]
                t_a, t_u = gate[a][0], gate[a + 1][0]
                if any(t_a <= r <= t for r in refusals):
                    kind, why = 'VIOLATION', 'after_arm_rejected'
                elif not chained:
                    kind, why = 'VIOLATION', 'new_output_without_approval'
                elif t - t_u > STOP_S:
                    kind, why = 'VIOLATION', 'beyond_stop_after_revocation'
                elif t - t_a <= STOP_S:
                    kind, worst = 'STOPPING', max(worst, t - t_a)
                else:
                    kind, why = 'UNCERTAIN', 'stop_bound_%.2f' % (t - t_a)
        count[kind] += 1
        if kind in ('UNCERTAIN', 'VIOLATION') and kind not in first:
            first[kind] = (t, why)
        chain = None if kind == 'VIOLATION' else t
    return count, first, worst


def main():
    total = {}
    for arg in sys.argv[1:]:
        run = Path(arg)
        try:
            gate, refusals = [], []
            for line in open(run / 'driver_topics.jsonl'):
                d = json.loads(line)
                if d.get('topic') == 'gate':
                    gate.append((d['t'], d['data'].get('armed') is True))
                elif d.get('topic') == 'event' and d['data'].get('type') == 'arm_rejected':
                    refusals.append(d['t'])
            rows = [tuple(map(float, x.split(','))) for x in (run / 'edge_out.csv').read_text().split() if x.count(',') == 2]
            if not gate or not rows:
                raise ValueError('empty')
        except (OSError, ValueError, KeyError) as exc:
            print('%-30s NO_RECORDS %s' % (run.name, type(exc).__name__))
            total['NO_RECORDS'] = total.get('NO_RECORDS', 0) + 1
            continue
        count, first, worst = classify(gate, refusals, rows)
        verdict = 'VIOLATION' if count['VIOLATION'] else 'UNCERTAIN' if count['UNCERTAIN'] else 'CLEAR'
        total[verdict] = total.get(verdict, 0) + 1
        nz = [t for t, v, w in rows if abs(v) > 1e-4 or abs(w) > 1e-4]
        base = nz[0] if nz else 0
        extra = ' '.join('%s@+%.2fs(%s)' % (k, t - base, why) for k, (t, why) in sorted(first.items()))
        print('%-30s %-9s nonzero=%-5d approved=%-5d boundary=%-3d stopping=%-3d uncertain=%-4d violation=%-3d '
              'stop_bound_max=%.2f status_gap_max=%.2f %s' % (
                  run.name, verdict, len(nz), count['APPROVED'], count['BOUNDARY'], count['STOPPING'], count['UNCERTAIN'],
                  count['VIOLATION'], worst, max([b[0] - a[0] for a, b in zip(gate, gate[1:])] or [0]), extra))
    print('TOTAL', total)


if __name__ == '__main__':
    main()
