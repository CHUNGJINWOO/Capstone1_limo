"""G-4 판정(읽기 전용). 사용: check_gid_g4.py <plain|sros2> <sub.jsonl>   또는   check_gid_g4.py --selftest

꼬리표 '<프로세스>-<context>-<노드>-<h|r>'에서 참가자 = '<프로세스>-<context>'. 모든 필수 항목이 참이어야 0이며 기록 부족은 실패다.
records  기대한 발행자 전부에서 5건 이상, 기대 밖 꼬리표 없음
Q0       GID 24 B, 0 아님, 뒤 8 B가 0, 구현 식별자 rmw_fastrtps_cpp          topic  꼬리표의 역할과 받은 토픽 일치
stable   발행자마다 GID 하나
Q1       같은 참가자의 발행자(같은 노드의 상태·프로브, 같은 context의 다른 노드)는 앞 12 B가 같고 GID는 서로 다름
Q2       서로 다른 참가자는 앞 12 B가 서로 다름(같은 SROS2 신원의 다른 프로세스 포함)
Q4       한 프로세스의 서로 다른 context는 앞 12 B가 다름
Q5       참가자 재시작(c1→c3, 프로세스 p2→p3) 뒤 새 앞 12 B이며, 새 참가자의 첫 수신 뒤 옛 앞부분의 수신이 없음
Q7       모든 발행자의 GID 전체가 해당 토픽의 그래프에 나타남
관측(판정 아님): 엔티티 ID, 앞부분이 같은 길이(같은 신원 / 다른 신원), 노드 이름, 재시작 뒤 그래프에 남은 옛 GID,
첫 수신과 그래프 첫 등재의 시각 차(+면 그래프가 늦음, 50 ms 해상도), 참가자 종료 뒤 그래프에서 사라지기까지의 시간.
**GID·앞부분의 일치는 인증이 아니다.** 판정은 이 환경(rmw_fastrtps_cpp)의 값 배치에 대한 것이다.
"""
import json
import sys
from pathlib import Path

TOPIC = {'h': '/gid_probe/health', 'r': '/gid_probe/probe_resp'}
BASE = ['p1-c1-n1-h', 'p1-c1-n1-r', 'p1-c1-n2-h', 'p1-c2-n1-h', 'p1-c2-n1-r', 'p1-c3-n1-h', 'p1-c3-n1-r',
        'p2-c1-n1-h', 'p2-c1-n1-r', 'p3-c1-n1-h', 'p3-c1-n1-r']
OTHER_IDENTITY = ['p4-c1-n1-h', 'p4-c1-n1-r']                    # 다른 enclave(SROS2에서만)
MIN_MESSAGES = 5


def expected(mode):
    return BASE + (OTHER_IDENTITY if mode == 'sros2' else [])


def participant(tag):
    return tag.rsplit('-', 2)[0]


def common_bytes(values):
    n = 0
    while n < 24 and len({v[2 * n:2 * n + 2] for v in values}) == 1:
        n += 1
    return n


def evaluate(mode, rows):
    msgs = [(i, r) for i, r in enumerate(rows) if r.get('kind') == 'msg']
    graphs = [(i, r) for i, r in enumerate(rows) if r.get('kind') == 'graph']
    by_tag = {}
    for i, r in msgs:
        by_tag.setdefault(r['body'].split(':')[0], []).append((i, r))
    want = expected(mode)
    res = {}
    res['records'] = sorted(by_tag) == sorted(want) and all(len(by_tag.get(t, [])) >= MIN_MESSAGES for t in want)
    ok = res['records']
    res['Q0_layout'] = ok and all(len(r['gid']) == 48 and int(r['gid'], 16) != 0 and r['gid'][32:] == '0' * 16
                                  and r['impl'] == 'rmw_fastrtps_cpp' for _, r in msgs)
    res['topic_matches_role'] = ok and all(r.get('topic') == TOPIC.get(t[-1]) for t, v in by_tag.items() for _, r in v)
    gids = {t: sorted({r['gid'] for _, r in v}) for t, v in by_tag.items()}
    res['stable_per_publisher'] = ok and all(len(v) == 1 for v in gids.values())
    gid = {t: v[0] for t, v in gids.items()}
    parts = {}
    for t, g in gid.items():
        parts.setdefault(participant(t), {})[t] = g
    prefixes = {p: sorted({g[:24] for g in m.values()}) for p, m in parts.items()}
    res['Q1_same_participant_same_prefix_distinct_gid'] = ok and all(
        len(prefixes[p]) == 1 and len(set(m.values())) == len(m) for p, m in parts.items())
    flat = [v for p in prefixes.values() for v in p]
    res['Q2_participants_distinct_prefix'] = ok and len(flat) == len(set(flat)) == len(parts)
    in_process = [prefixes[p][0] for p in ('p1-c1', 'p1-c2', 'p1-c3') if p in prefixes]
    res['Q4_contexts_in_one_process_distinct'] = ok and len(set(in_process)) == 3

    def restarted(old, new):
        if old not in prefixes or new not in prefixes:
            return False
        first_new = min(i for t, v in by_tag.items() if participant(t) == new for i, _ in v)
        late_old = [i for i, r in msgs if r['gid'][:24] in prefixes[old] and i > first_new]
        return not set(prefixes[old]) & set(prefixes[new]) and not late_old
    res['Q5_restart_new_prefix_no_late_old'] = ok and restarted('p1-c1', 'p1-c3') and restarted('p2-c1', 'p3-c1')
    res['Q7_graph_lists_each_gid_on_its_topic'] = ok and all(
        any(g.get('topic') == TOPIC[t[-1]] and any(p['gid'] == gid[t] for p in g['publishers']) for _, g in graphs) for t in gid)
    names = {}
    for _, g in graphs:
        for p in g['publishers']:
            names.setdefault(p['gid'], set()).add(p['node'])
    retired = {}
    for old, new in (('p1-c1', 'p1-c3'), ('p2-c1', 'p3-c1')):
        if res['records']:
            first_new = min(i for t, v in by_tag.items() if participant(t) == new for i, _ in v)
            retired[old] = sum(1 for i, g in graphs if i > first_new and any(p['gid'][:24] in prefixes[old] for p in g['publishers']))
    same_identity = [g for t, g in gid.items() if not t.startswith('p4-')]
    lag = {}
    for t, g in gid.items():
        first_msg = min((r.get('received_ts') for _, r in by_tag[t] if r.get('received_ts')), default=None)
        listed = min((x['t_ns'] for _, x in graphs if x.get('t_ns') and x.get('topic') == TOPIC.get(t[-1])
                      and any(p['gid'] == g for p in x['publishers'])), default=None)
        lag[t] = None if first_msg is None or listed is None else round((listed - first_msg) / 1e6, 1)
    obs = {'graph_first_listed_minus_first_message_ms': dict(sorted(lag.items())),
           'messages': {t: len(v) for t, v in sorted(by_tag.items())},
           'gid': {t: gids[t] for t in sorted(gids)},
           'entity_id': {t: gid[t][24:32] for t in sorted(gid)},
           'common_leading_bytes_same_identity': common_bytes(same_identity) if same_identity else None,
           'common_leading_bytes_all_identities': common_bytes(list(gid.values())) if gid else None,
           'graph_node_names': {t: sorted(names.get(gid[t], [])) for t in sorted(gid)},
           'graph_snapshots_listing_retired_participant_after_restart': retired}
    return res, obs


def synthetic(mode):
    """자체 점검용: 모든 필수 항목이 참이 되는 기록. 참가자마다 다른 앞 12 B, 발행자마다 다른 엔티티 ID."""
    prefix = {}
    rows, order = [], expected(mode)
    for n, tag in enumerate(order):
        p = participant(tag)
        prefix.setdefault(p, '0a0b0c0d%016x' % (len(prefix) + 1))
    gid = {t: prefix[participant(t)] + '%06x03' % (n + 1) + '0' * 16 for n, t in enumerate(order)}
    # 재시작 순서가 맞도록: 옛 참가자(p1-c1, p2-c1)의 메시지를 먼저, 새 참가자(p1-c3, p3-c1)를 나중에 둔다
    for t in sorted(order, key=lambda t: participant(t) in ('p1-c3', 'p3-c1')):
        topic = TOPIC[t[-1]]
        rows.append({'kind': 'graph', 'topic': topic, 'publishers': [{'node': 'g4_pub', 'gid': gid[t]}]})
        rows += [{'kind': 'msg', 'topic': topic, 'gid': gid[t], 'impl': 'rmw_fastrtps_cpp', 'body': '%s:%d' % (t, k)} for k in range(6)]
    return rows, gid


def selftest():
    """정상 기록은 전부 참, 결함을 하나 넣은 기록은 그 항목이 거짓이어야 한다."""
    def retag(rows, tag, new_gid):
        for r in rows:
            if r['kind'] == 'msg' and r['body'].startswith(tag + ':'):
                old = r['gid']
                r['gid'] = new_gid
        for r in rows:
            if r['kind'] == 'graph':
                for p in r['publishers']:
                    if p['gid'] == old:
                        p['gid'] = new_gid

    def case(name, key, change, mode='plain'):
        rows, gid = synthetic(mode)
        change(rows, gid)
        res, _ = evaluate(mode, rows)
        good = (all(res.values()) if key is None else res[key] is False)
        print('selftest %-34s %s' % (name, 'ok' if good else 'UNEXPECTED %s' % res))
        return good

    def late_old(rows, gid):
        rows.append(dict(next(r for r in rows if r['kind'] == 'msg' and r['body'].startswith('p2-c1-n1-h:'))))

    def drop_graph(rows, gid):
        rows[:] = [r for r in rows if not (r['kind'] == 'graph' and r['publishers'][0]['gid'] == gid['p1-c2-n1-r'])]

    def extra(rows, gid):
        rows.append(dict(next(r for r in rows if r['kind'] == 'msg'), body='p9-c1-n1-h:1'))

    def wrong_impl(rows, gid):
        next(r for r in rows if r['kind'] == 'msg')['impl'] = 'rmw_cyclonedds_cpp'

    def wrong_topic(rows, gid):
        next(r for r in rows if r['kind'] == 'msg' and r['body'].startswith('p1-c1-n1-h:'))['topic'] = TOPIC['r']

    def flap(rows, gid):
        next(r for r in rows if r['kind'] == 'msg' and r['body'].startswith('p1-c2-n1-h:'))['gid'] = gid['p1-c2-n1-r']

    results = [
        case('normal_plain', None, lambda r, g: None),
        case('normal_sros2', None, lambda r, g: None, 'sros2'),
        case('missing_publisher', 'records', lambda r, g: r.__setitem__(slice(None), [x for x in r if not (
            x['kind'] == 'msg' and x['body'].startswith('p3-c1-n1-r:'))])),
        case('unexpected_tag', 'records', extra),
        case('zero_gid', 'Q0_layout', lambda r, g: retag(r, 'p1-c2-n1-h', '0' * 48)),
        case('nonzero_tail', 'Q0_layout', lambda r, g: retag(r, 'p1-c2-n1-h', g['p1-c2-n1-h'][:32] + '1' * 16)),
        case('wrong_impl', 'Q0_layout', wrong_impl),
        case('wrong_topic', 'topic_matches_role', wrong_topic),
        case('gid_changes_within_publisher', 'stable_per_publisher', flap),
        case('same_participant_other_prefix', 'Q1_same_participant_same_prefix_distinct_gid',
             lambda r, g: retag(r, 'p1-c1-n1-r', 'ffff' + g['p1-c1-n1-r'][4:])),
        case('same_gid_for_two_publishers', 'Q1_same_participant_same_prefix_distinct_gid',
             lambda r, g: retag(r, 'p1-c1-n1-r', g['p1-c1-n1-h'])),
        case('two_participants_same_prefix', 'Q2_participants_distinct_prefix',
             lambda r, g: [retag(r, t, g['p1-c1-n1-h'][:24] + g[t][24:]) for t in ('p2-c1-n1-h', 'p2-c1-n1-r')]),
        case('contexts_share_prefix', 'Q4_contexts_in_one_process_distinct',
             lambda r, g: [retag(r, t, g['p1-c1-n1-h'][:24] + g[t][24:]) for t in ('p1-c2-n1-h', 'p1-c2-n1-r')]),
        case('restart_reuses_prefix', 'Q5_restart_new_prefix_no_late_old',
             lambda r, g: [retag(r, t, g['p2-c1-n1-h'][:24] + g[t][24:]) for t in ('p3-c1-n1-h', 'p3-c1-n1-r')]),
        case('old_participant_after_restart', 'Q5_restart_new_prefix_no_late_old', late_old),
        case('graph_missing_gid', 'Q7_graph_lists_each_gid_on_its_topic', drop_graph),
    ]
    print('selftest total %d/%d' % (sum(results), len(results)))
    return 0 if all(results) else 1


def main():
    if sys.argv[1:] == ['--selftest']:
        sys.exit(selftest())
    mode, path = sys.argv[1], sys.argv[2]
    if mode not in ('plain', 'sros2'):
        sys.exit('mode must be plain or sros2')
    rows = []
    for line in open(path):
        try:
            rows.append(json.loads(line))
        except ValueError:
            pass
    res, obs = evaluate(mode, rows)
    obs['graph_removal_after_destroy_ms'] = removal_lag(Path(path).parent, rows, obs.get('gid', {}))
    print(json.dumps({'mode': mode, 'results': res, 'observations': obs}, indent=1))
    sys.exit(0 if all(res.values()) else 1)


def removal_lag(run, rows, gids):
    """참가자 종료(발행자 로그의 'event destroyed') 뒤 그래프가 그 GID를 마지막으로 보여 준 시각까지[ms]. 기록이 없으면 None."""
    out = {}
    for part, log in (('p1-c1', 'pub_p1.log'), ('p2-c1', 'pub_p2.log')):
        try:
            t_end = next(float(x.split()[-1]) for x in (run / log).read_text().splitlines() if x.startswith('event destroyed %s ' % part))
        except (OSError, ValueError, StopIteration):
            out[part] = None
            continue
        mine = {v[0] for t, v in gids.items() if participant(t) == part}
        seen = [x['t_ns'] / 1e9 for x in rows if x.get('kind') == 'graph' and x.get('t_ns')
                and any(p['gid'] in mine for p in x['publishers'])]
        out[part] = None if not seen else round((max(seen) - t_end) * 1000, 1)
    return out


if __name__ == '__main__':
    main()
