#!/usr/bin/env python3
"""[Claude-04] 가상망 실행 중 기록한 웹 API 표시 값의 상태 전이를 요약한다. 사용: analyze_views.py <run 폴더>"""
import json, sys, collections
rows = [json.loads(l) for l in open(sys.argv[1] + '/web_views.jsonl')]
good = [r for r in rows if 'view' in r]
t0 = rows[0]['t']; prev = None
def key(v):
    c, l, g = v.get('clock_gate'), v.get('edge_link'), v.get('goal_gate') or {}
    clock = 'none' if not c else 'open' if c['ok'] else ('reproving' if str(c['reason']).startswith('CLOCK_REPROVING') else 'closed') + (':latched' if c['latched'] else '')
    return (v.get('edge'), clock, None if not l else l['state'], g.get('armed'), g.get('mapping'),
            ((v.get('operating_authority') or {}).get('revoking') or {}).get('reason'))
print('samples', len(rows), 'errors', len(rows) - len(good))
for r in good:
    k = key(r['view'])
    if k != prev:
        print('%7.1f edge=%s clock=%s link=%s armed=%s mapping=%s revoking=%s inval=%s' % ((r['t'] - t0,) + k + ((r['view'].get('goal_gate') or {}).get('last_invalidation'),)))
        prev = k
bad_open = sum(1 for r in good if (r['view'].get('clock_gate') or {}).get('ok') is False and (r['view'].get('drive_authority') is True))
print('clock closed & drive_authority true:', bad_open)
print(collections.Counter(key(r['view'])[1:3] for r in good))
