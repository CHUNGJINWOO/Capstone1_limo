#!/usr/bin/env python3
"""[V3e 2026-11-30] 독립 Edge 관측 대조(보고 전용 — 통과 계약은 timeline_check가 정한다. 새 판정 규칙을 만들지 않는다).
Edge 하트비트(approved·state, edge_auth.jsonl — Claude-04 관측기)와 Watchdog 상태(wd.jsonl)로 Claude-04의 edge_timeline(Edge가 실제로 승인한
표본)을 만들고, 같은 timeline_check.classify로 바퀴 출력과 대조한다. 기록이 없으면 NO_RECORDS(정상으로 바꾸지 않는다).
같은 호스트 가상망에서는 시각을 바로 비교한다. 호스트가 다르면 시계 오차를 넣어야 한다(여기서는 같은 호스트만 지원).
사용: edge_timeline_check.py <실행 폴더>... 출력: EDGE_TIMELINE run=<id> verdict=<CLEAR|UNCERTAIN|VIOLATION|NO_RECORDS> ..."""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import edge_auth_judge as E                                       # noqa: E402  Claude-04 판정 함수(무수정 사본, f2b9f931)
import timeline_check as T                                        # noqa: E402


def check(run):
    run = Path(run)
    try:
        recs = [json.loads(l) for l in (run / 'edge_auth.jsonl').read_text().splitlines() if l]
        recs += [json.loads(l) for l in (run / 'wd.jsonl').read_text().splitlines() if l and '"kind": "wd"' in l]
        recs.sort(key=lambda r: r['t'])
        rows = [tuple(map(float, x.split(','))) for x in (run / 'edge_out.csv').read_text().split() if x.count(',') == 2]
    except (OSError, ValueError, KeyError) as exc:
        return 'NO_RECORDS', {'error': type(exc).__name__}
    tl = E.edge_timeline(recs)
    if not tl or not rows:
        return 'NO_RECORDS', {'edge_samples': len(tl), 'wheel_rows': len(rows)}
    count, first, _ = T.classify([(t, a) for t, a, _, _ in tl], [], rows)
    verdict = 'VIOLATION' if count['VIOLATION'] else 'UNCERTAIN' if count['UNCERTAIN'] else 'CLEAR'
    gaps = [b[0] - a[0] for a, b in zip(tl, tl[1:])]
    return verdict, {'edge_samples': len(tl), 'max_gap_s': round(max(gaps or [0]), 3), 'counts': count,
                     'first': {k: (round(v[0], 3), v[1]) for k, v in first.items()},
                     'boots': sorted({str(b) for _, _, b, _ in tl})}


def main(args):
    worst = 0
    for a in args:
        verdict, info = check(a)
        print('EDGE_TIMELINE run=%s verdict=%s %s' % (Path(a).name, verdict, json.dumps(info, ensure_ascii=False)))
        worst = max(worst, {'CLEAR': 0, 'UNCERTAIN': 1, 'NO_RECORDS': 2, 'VIOLATION': 3}[verdict])
    return worst


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
