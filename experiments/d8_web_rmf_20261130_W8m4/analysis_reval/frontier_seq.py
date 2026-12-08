#!/usr/bin/env python3
"""[Claude-04] compare_runs.json의 frontier 최종 결과를 순서대로 묶어 보인다. S 성공 A 중단 C 취소 U UNREACHABLE N NO_SAFE_APPROACH T PATH_THROUGH_UNKNOWN.
각 묶음: 문자x개수@시작-끝 s (그동안 참값 위치 범위 m)."""
import json, math
KEY = {'UNREACHABLE': 'U', 'FRONTIER_NO_SAFE_APPROACH': 'N', 'PATH_THROUGH_UNKNOWN': 'T'}
for r in json.load(open('compare_runs.json')):
    f = r.get('frontier')
    if f is None:
        continue
    groups = []
    for x in f:
        k = {'SUCCEEDED': 'S', 'ABORTED': 'A', 'CANCELED': 'C'}.get(x['outcome']) or KEY.get(x['code'], x['outcome'] + ':' + x['code'])
        if groups and groups[-1][0] == k:
            groups[-1][1].append(x)
        else:
            groups.append([k, [x]])
    parts = []
    for k, xs in groups:
        span = max(math.dist(a['gt_xy'], b['gt_xy']) for a in xs for b in xs)
        parts.append('%sx%d@%d-%d(%.2f)' % (k, len(xs), xs[0]['s'], xs[-1]['s'], span))
    print('%-16s end=%s\n    %s' % (r['run'][:16], r.get('end_reason'), ' '.join(parts)))
