"""GID 확인 판정(읽기 전용). 사용: check_gid_probe.py <sub.jsonl>. 모든 항목이 참이어야 0. 기록이 부족하면 실패다.

발행자 순서: a(처음) → b(두 번째, a와 동시) → a 종료 → a2(재시작). 태그는 본문 앞부분이다.
P1 모든 수신에 0이 아닌 GID  P2 메시지 GID 앞 16 B가 같은 태그 노드의 그래프 GID 앞 16 B와 같음  P3 한 실행 안에서 GID 고정
P4 서로 다른 실행의 GID가 다름  P5 재시작(a→a2) 때 앞 12 B도 달라짐  P6 구현 식별자 기록(rmw_fastrtps_cpp)
GID 일치는 **같은 writer라는 사실**만 보인다. 발행자 신원 인증이 아니다.
"""
import json
import sys

rows = []
for line in open(sys.argv[1]):
    try:
        rows.append(json.loads(line))
    except ValueError:
        pass
msgs = [r for r in rows if r.get('kind') == 'msg']
graph = {}
for r in rows:
    if r.get('kind') == 'graph':
        for p in r['publishers']:
            graph.setdefault(p['node'].replace('gid_probe_pub_', ''), set()).add(p['gid'])
by_tag = {}
for m in msgs:
    by_tag.setdefault(m['body'].split(':')[0], []).append(m)
results = {}
enough = all(len(by_tag.get(t, [])) >= 5 for t in ('a', 'b', 'a2'))
results['records_sufficient'] = enough
results['P1_nonzero'] = enough and all(int(m['gid'], 16) != 0 for m in msgs)
results['P2_matches_graph'] = enough and all(
    any(m['gid'][:32] == g[:32] for g in graph.get(t, ())) for t, ms in by_tag.items() for m in ms)
gids = {t: {m['gid'] for m in ms} for t, ms in by_tag.items()}
results['P3_stable_per_run'] = enough and all(len(v) == 1 for v in gids.values())
flat = [g for v in gids.values() for g in v]
results['P4_distinct_between_runs'] = enough and len(flat) == len(set(flat))
results['P5_restart_changes_prefix'] = enough and all(x[:24] != y[:24] for x in gids['a'] for y in gids['a2'])
results['P6_fastrtps'] = enough and {m['impl'] for m in msgs} == {'rmw_fastrtps_cpp'}
print(json.dumps({'messages': {t: len(v) for t, v in by_tag.items()}, 'gids': {t: sorted(v) for t, v in gids.items()},
                  'graph': {t: sorted(v) for t, v in graph.items()}, 'results': results}, indent=1))
sys.exit(0 if all(results.values()) else 1)
