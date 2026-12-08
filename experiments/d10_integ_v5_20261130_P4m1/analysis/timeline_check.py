"""승인 상태와 바퀴 출력의 시간선 대조(읽기 전용). 중단 도구보다 엄격하며 불확실은 PASS가 아니다.
상태 주기 0.2 s(실측). 인접 상태 간격이 G_S를 넘거나 앞뒤 상태가 없으면 그 출력은 UNCERTAIN이다.
행 분류: APPROVED(앞뒤 모두 armed) / BOUNDARY(해제 표본 구간, 이어지던 출력) / STOPPING(해제 뒤, 마지막 armed 관측부터 0.6 s 이내인
이어지던 출력) / UNCERTAIN / VIOLATION(승인 전, 거부 뒤, 멈춘 뒤 새 출력, 해제 관측 뒤 0.6 s 초과).
실행 판정: NO_RECORDS > VIOLATION > UNCERTAIN > CLEAR. 사용: timeline_check.py [--clock-margin-s S] <실행 폴더>...
[V3e 2026-11-30] 상태 표본 사이에서 출력이 시작된 경우(이전에는 무조건 UNCERTAIN)에만 게이트가 상태를 바꾼 순간에 남긴 전이 사건
(gate_seq·gate_t_wall·binding.armed)을 경계로 쓴다. 출력 시작이 경계보다 시계 여유(margin) 이상 앞서면/뒤서면 판정하고, 여유 안·사건 없음·
일련번호 역행이면 UNCERTAIN 그대로다(필수 증거가 없으면 불확실은 PASS가 아니다). 여유 기본 0.02 s는 같은 호스트(가상망) 값이며,
호스트가 다르면 chrony 오차 상한을 넣는다."""
import bisect
import json
import sys
from pathlib import Path

STOP_S, G_S, CONTIGUOUS_S = 0.6, 0.3, 0.1


def transition_at(trans, lo, hi, armed):
    """(lo, hi] 안에서 armed 값으로 바뀐 전이 사건 시각들. trans = [(gate_t_wall, armed)] 정렬됨."""
    return [t for t, a in trans if lo < t <= hi and a is armed]


def classify(gate, refusals, rows, trans=None, margin=0.02):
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
            if not chained and trans is not None:
                off = transition_at(trans, gate[i][0] - G_S, gate[i + 1][0], False)
                if len(off) == 1 and t < off[0] - margin:
                    kind, why = 'APPROVED', 'onset_before_revocation_event'
                elif len(off) == 1 and t > off[0] + margin:
                    kind, why = 'VIOLATION', 'onset_after_revocation_event'
                elif off:
                    why = 'revocation_event_within_margin' if len(off) == 1 else 'multiple_revocation_events'
        elif gate[i + 1][1]:
            kind, why = 'UNCERTAIN', 'onset_or_output_at_approval_sample'
            if trans is not None:
                on = transition_at(trans, gate[i][0], gate[i + 1][0] + G_S, True)
                if len(on) == 1 and t > on[0] + margin:
                    kind, why = 'APPROVED', 'onset_after_approval_event'
                elif len(on) == 1 and t < on[0] - margin:
                    kind, why = 'VIOLATION', 'onset_before_approval_event'
                elif on:
                    why = 'approval_event_within_margin' if len(on) == 1 else 'multiple_approval_events'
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


def load_transitions(lines):
    """게이트 전이 사건(armed·disarmed) → [(gate_t_wall, armed)]. 같은 gate_boot 안에서 gate_seq와 시각이 함께 증가하지 않으면 None
    (증거를 믿을 수 없음 → 이 실행은 사건 없이 판정한다 = 이전과 같은 UNCERTAIN)."""
    out, last = [], {}
    for d in lines:
        e = d.get('data') or {}
        if d.get('topic') != 'event' or e.get('type') not in ('armed', 'disarmed') or 'gate_seq' not in e:
            continue
        boot, seq, tw, b = e.get('gate_boot'), e.get('gate_seq'), e.get('gate_t_wall'), e.get('binding') or {}
        if type(seq) is not int or type(tw) not in (int, float) or type(b.get('armed')) is not bool:
            return None
        if boot in last and (seq <= last[boot][0] or tw < last[boot][1]):
            return None
        last[boot] = (seq, tw)
        out.append((float(tw), b['armed']))
    return sorted(out)


def main():
    total = {}
    args = sys.argv[1:]
    margin = 0.02
    if args[:1] == ['--clock-margin-s']:
        margin, args = float(args[1]), args[2:]
    for arg in args:
        run = Path(arg)
        try:
            gate, refusals, lines = [], [], []
            for line in open(run / 'driver_topics.jsonl'):
                d = json.loads(line)
                lines.append(d)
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
        count, first, worst = classify(gate, refusals, rows, load_transitions(lines), margin)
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
