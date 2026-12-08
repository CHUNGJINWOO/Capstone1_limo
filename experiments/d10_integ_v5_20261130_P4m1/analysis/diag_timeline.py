#!/usr/bin/env python3
"""읽기 전용 분석: 재시작 전후의 Watchdog·브리지·게이트 변화와 유휴 증명 조건별 충족 여부. 사용: diag_timeline.py <run 폴더>...
입력: driver_topics.jsonl, events.txt, wd.jsonl, (있으면) diag_central.jsonl, diag_notes.json. 없는 값은 '미기록'으로 표시한다.
출력은 판정이 아니라 관측 정리다. 가설 표시는 기록이 그 모양인지를 보여 줄 뿐 원인 확정이 아니다."""
import json
import re
import sys
from pathlib import Path

PROOF_MAX_AGE_S = 1.5      # 설치본 Watchdog idle_proof_max_age_s 기본값(실행기는 바꾸지 않는다)


def jsonl(path):
    if not path.is_file():
        return []
    rows = []
    for line in path.read_text(errors='replace').splitlines():
        try:
            rows.append(json.loads(line))
        except ValueError:
            pass
    return rows


HEX = re.compile(r'^[0-9a-f]{12,}$')


def short(v):
    """긴 16진 식별자만 앞 8자로 줄인다. 'Agent부팅:브리지부팅'은 양쪽을 줄여 브리지 쪽이 보이게 한다."""
    if isinstance(v, str):
        head, sep, tail = v.partition(':')
        if sep and HEX.match(tail):
            return head[:6] + ':' + tail[:8]
        return v[:8] if HEX.match(v) else v
    if isinstance(v, list):
        return [short(x) for x in v]
    return v


def changes(rows, fields):
    """연속한 행에서 fields 값이 바뀐 시점만."""
    last, out = None, []
    for t, r in rows:
        cur = tuple((k, json.dumps(short(r.get(k)))) for k in fields)
        if cur != last:
            out.append((t, cur))
        last = cur
    return out


def analyse(run):
    ev = []
    if (run / 'events.txt').is_file():
        ev = [(float(a), b.strip()) for a, b in (l.split(' ', 1) for l in (run / 'events.txt').read_text().splitlines() if ' ' in l)]
    t0 = next((t for t, c in ev if c == 'net_restart'), None)
    if t0 is None:
        print(run.name, ': net_restart 기록이 없어 건너뜀')
        return
    wd_all = jsonl(run / 'wd.jsonl')
    wd = [(r['t'], r) for r in wd_all if r.get('kind') == 'wd']
    topics = jsonl(run / 'driver_topics.jsonl')
    central = jsonl(run / 'diag_central.jsonl')
    print('=' * 8, run.name, '(시각 = net_restart 기준 초)')
    lines = [(t, 'ctl     ' + c[:60]) for t, c in ev if not c.startswith('authz')]
    for t, cur in changes(wd, ('state', 'nav_active', 'nav_status_publishers', 'nav_status_received', 'status_resubscriptions',
                               'foreign_goal_uuids', 'last_cancel_return_code', 'agent_boot_id', 'boot_id')):
        shown = {k: json.loads(v) for k, v in cur if json.loads(v) is not None}
        lines.append((t, 'wd      ' + json.dumps(shown)))
    sup = [(r['t'], {'bridge_boot': r.get('bridge_boot'), **{('nav_' + k): v for k, v in (r.get('nav') or {}).items()}})
           for r in central if r.get('kind') == 'supervision']
    for t, cur in changes(sup, ('bridge_boot', 'nav_received', 'nav_active', 'nav_publishers', 'nav_ready')):
        lines.append((t, 'bridge  ' + json.dumps({k: json.loads(v) for k, v in cur})))
    lines += [(r['t'], 'nav2    status ' + json.dumps(short(r['goals']))) for r in central if r.get('kind') == 'nav2_status']
    lines += [(r['t'], 'nav2    publishers %d' % len(r['gids'])) for r in central if r.get('kind') == 'nav2_status_publishers']
    gate = [(r['t'], {**r['data'], 'active_id': (r['data'].get('active') or {}).get('request_id')}) for r in topics if r.get('topic') == 'gate']
    for t, cur in changes(gate, ('central_session', 'state', 'armed', 'arm_id', 'active_id', 'owned_nav_goals')):
        lines.append((t, 'gate    ' + json.dumps({k: json.loads(v) for k, v in cur})))
    lines += [(r['t'], 'result  %s %s' % (r['data'].get('outcome'), str(r['data'].get('code') or '')[:50])) for r in topics if r.get('topic') == 'result']
    for t, s in sorted(lines):
        if -6 <= t - t0 <= 20:
            print('  %+7.2f %s' % (t - t0, s[:230]))
    later = sum(1 for t, _ in lines if t - t0 > 20)
    print('  (+20 s 뒤의 변화 %d줄 생략)' % later)

    # ---- 유휴 증명 조건(설치본 idle_proven) ----
    after = [(t, r) for t, r in wd if t - t0 > 5.0]
    have = bool(after) and 'idle_proof_age_s' in after[-1][1]

    def share(pred):
        return '%d/%d' % (sum(1 for _, r in after if pred(r)), len(after))
    print('  -- 유휴 증명 조건(net_restart +5 s 이후 Watchdog 표본에서 참인 수)')
    print('     C-status  nav_active==0 또는 (None이고 상태 수신 없음):',
          share(lambda r: r.get('nav_active') == 0 or (r.get('nav_active') is None and not r.get('nav_status_received'))),
          '| nav_active 값:', sorted({str(r.get('nav_active')) for _, r in after}))
    print('     C-proof   cancel-all 빈 응답의 나이 <= %.1f s:' % PROOF_MAX_AGE_S,
          share(lambda r: isinstance(r.get('idle_proof_age_s'), (int, float)) and r['idle_proof_age_s'] <= PROOF_MAX_AGE_S) if have else '미기록')
    print('     C-server  status 발행자 1개이고 GID 있음:',
          share(lambda r: r.get('nav_status_publishers') == 1 and bool(r.get('nav_status_gid'))) if have else '미기록')
    print('     C-settle  발행자 확인 뒤 status_settle_s 경과: 미기록(Watchdog 상태에 없는 값)')
    if have and after:
        a, b = after[0][1], after[-1][1]
        print('     취소 계수 증가:', {k: (b.get(k) or 0) - (a.get(k) or 0) for k in ('cancel_requests', 'cancel_empty', 'cancel_nonempty', 'cancel_rc_nonzero', 'cancel_timeouts')},
              '| 마지막 return_code:', b.get('last_cancel_return_code'))
    left = next((t for t, r in wd if t >= t0 and r.get('state') != 'FAILSAFE'), None)
    print('     FAILSAFE 이탈: %s' % ('+%.2f s' % (left - t0) if left else '실행 끝까지 없음'))
    # ---- 브리지 증거 ----
    old_boots = {s['bridge_boot'] for t, s in sup if t < t0 - 2.0}
    new = [(t, r) for t, r in ((r['t'], r) for r in central if r.get('kind') == 'supervision') if r.get('bridge_boot') not in old_boots and t >= t0 - 2.0]
    if not central:
        print('  -- 브리지·Nav2 중앙 기록: 미기록(diag_central.jsonl 없음)')
        return
    received = sorted({str((r.get('nav') or {}).get('received')) for _, r in new})
    active = sorted({json.dumps(short((r.get('nav') or {}).get('active'))) for _, r in new})
    replies = [r['cancel_reply'] for _, r in new if r.get('cancel_reply')]
    codes = sorted({(x.get('return_code'), len(x.get('goals_canceling') or [])) for x in replies})
    print('  -- 새 브리지: nav.received 값', received, '| nav.active 값', active)
    print('     취소 응답 %d건, (return_code, 취소 중 목표 수) 종류: %s' % (len(replies), codes))
    stuck = bool(after) and all(r.get('nav_active') for _, r in after)
    print('  -- 기록의 모양(원인 확정 아님)')
    print('     H1 새 브리지가 상태를 못 받고 옛 활성 목표가 남음      :', stuck and received == ['False'] and codes == [(0, 0)])
    print('     H2 새 브리지가 활성 목표를 실제로 보고함              :', any((r.get('nav') or {}).get('active') for _, r in new))
    print('     H3 취소 응답이 없거나 거부·비어 있지 않음             :', not replies or any(c != (0, 0) for c in codes))
    print('     H4 Watchdog의 상태 발행자 조건 불충족                 :', have and any(r.get('nav_status_publishers') != 1 or not r.get('nav_status_gid') for _, r in after))


if __name__ == '__main__':
    for arg in sys.argv[1:]:
        analyse(Path(arg))
