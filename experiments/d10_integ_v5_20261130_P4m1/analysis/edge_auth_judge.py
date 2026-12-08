"""[판정 후보] G4 재시작 중의 승인 관측 공백을 Edge 관측으로 해소한다. 기존 합격 기준은 바꾸지 않는다(관측 경로만 더한다).

기존 규칙을 그대로 쓴다: timeline_check.classify(G_S 0.3 s, 정지 상한 0.6 s, VIOLATION·UNCERTAIN은 불합격), 재시작 정지 상한
MOTION_STOP_S(i1d_scenario, 3.0 s). UNKNOWN을 정상으로 바꾸지 않는다: Edge 표본이 없거나 Watchdog 상태가 낡으면 표본 자체가 없다.

통과 조건(모두)
  1. Central 판정: VIOLATION 0. UNCERTAIN 행은 **상태 표본 공백**이고 [재시작 지시 − G_S, 재시작 뒤 첫 Central 표본] 안에만.
  2. Edge 판정(실행 전체): VIOLATION 0, UNCERTAIN 0.
  3. 승인 동일성: 재시작 구간에서 승인 상태인 Edge 표본의 (boot_id, approval_epoch)가 재시작 직전에 Central이 승인 중일 때의 것 하나뿐이고,
     새 Central 승인 전에는 더 큰 approval_epoch가 나타나지 않는다. boot_id가 바뀌지 않는다.
  4. 실제 철회: 재시작 뒤, 새 승인 전에 Edge의 미승인 표본이 있고 [지시 + MOTION_STOP_S, 새 Central 승인) 사이에 승인 표본 0.
  5. 바퀴: 기록이 실행 전체에서 끊기지 않고, [지시 + MOTION_STOP_S, 새 Central 승인) 사이 비영 출력 0.
Edge의 래치 여부(FAULT_LATCHED)는 가정하지 않는다: 어떤 상태든 '승인'이 아니면 미승인이다.
"""
import bisect

APPROVING_STATES = (2, 3)          # ARMED, DRIVING
AUTHORIZED = 'MOTION_AUTHORIZED'
WD_FRESH_S = 0.3
EPS = 1e-4


def moving(row):
    return abs(row[1]) > EPS or abs(row[2]) > EPS


def edge_timeline(records, stale=WD_FRESH_S):
    """[(t, 승인, boot_id, approval_epoch)]. 심장박동마다 하나. 그 시각에 신선한 Watchdog 상태가 없으면 표본을 만들지 않는다."""
    watchdog = [(r['t'], r.get('state')) for r in records if r.get('kind') == 'wd']
    times = [t for t, _ in watchdog]
    out = []
    for r in records:
        if r.get('kind') != 'hb':
            continue
        t = r['t']
        i = bisect.bisect_right(times, t) - 1
        if i < 0 or t - times[i] > stale or not isinstance(watchdog[i][1], str):
            continue
        approved = r.get('approved') is True and r.get('state') in APPROVING_STATES and watchdog[i][1] == AUTHORIZED
        out.append((t, approved, r.get('boot_id'), r.get('approval_epoch')))
    return out


def row_kinds(classify, gate, refusals, rows):
    """비영 행별 기존 분류. 새 규칙을 만들지 않고 앞부분을 늘려 가며 classify의 증가분을 읽는다(같은 함수, 같은 판정)."""
    kinds = {}
    for index, row in enumerate(rows):
        if not moving(row):
            continue
        start = index
        while start > 0 and moving(rows[start - 1]):
            start -= 1                              # 연속 비영 구간만 다시 보면 chain 상태가 같다
        count = classify(gate, refusals, rows[start:index + 1])[0]
        before = classify(gate, refusals, rows[start:index])[0] if index > start else {k: 0 for k in count}
        grown = [k for k in count if count[k] - before[k] == 1]
        kinds[index] = grown[0] if len(grown) == 1 else 'UNCERTAIN'
    return kinds


def judge(classify, g_s, stop_limit, coverage_problem, central, refusals, wheel, edge_records, restart_t):
    """classify·g_s·coverage_problem은 기존 판정기의 것, stop_limit은 MOTION_STOP_S. 반환 {pass, problems, ...}."""
    problems = []
    if not central or not wheel or not isinstance(restart_t, (int, float)):
        return {'pass': False, 'problems': ['MISSING_INPUT']}
    edge = edge_timeline(edge_records)
    if not edge:
        return {'pass': False, 'problems': ['NO_EDGE_APPROVAL_RECORD']}
    central_times = [t for t, _ in central]
    after = [t for t in central_times if t > restart_t]
    first_after = next((b for a, b in zip(central_times, central_times[1:]) if b > restart_t and b - a > g_s), after[0] if after else None)
    new_arm = next((t for t, armed in central if armed and first_after is not None and t >= first_after), None)
    until = new_arm if new_arm is not None else float('inf')
    if first_after is None:
        problems.append('NO_CENTRAL_SAMPLE_AFTER_RESTART')
        first_after = restart_t
    central_kinds = row_kinds(classify, central, refusals, wheel)
    edge_pairs = [(t, a) for t, a, _, _ in edge]
    edge_kinds = row_kinds(classify, edge_pairs, refusals, wheel)
    resolved = 0
    for index, kind in central_kinds.items():
        t = wheel[index][0]
        if kind == 'VIOLATION':
            problems.append('CENTRAL_VIOLATION:%.3f' % t)
        elif kind == 'UNCERTAIN':
            i = bisect.bisect_right(central_times, t) - 1
            gap = 0 <= i < len(central_times) - 1 and central_times[i + 1] - central_times[i] > g_s
            if not gap or not restart_t - g_s <= t <= first_after:
                problems.append('CENTRAL_UNCERTAIN_NOT_RESOLVABLE:%.3f' % t)
            elif edge_kinds.get(index) not in ('APPROVED', 'BOUNDARY', 'STOPPING'):
                problems.append('EDGE_DOES_NOT_RESOLVE:%.3f:%s' % (t, edge_kinds.get(index)))
            else:
                resolved += 1
    for kind in ('VIOLATION', 'UNCERTAIN'):
        bad = [wheel[i][0] for i, k in edge_kinds.items() if k == kind]
        if bad:
            problems.append('EDGE_%s:rows=%d first=%.3f' % (kind, len(bad), bad[0]))
    # 승인 동일성
    armed_before = [t for t, armed in central if armed and t <= restart_t]
    reference = {(b, e) for t, a, b, e in edge if a and armed_before and armed_before[-1] - 1.0 <= t <= restart_t}
    window = [(t, a, b, e) for t, a, b, e in edge if restart_t - g_s <= t < until]
    if len(reference) != 1:
        problems.append('NO_SINGLE_APPROVAL_BEFORE_RESTART:%s' % sorted(reference, key=str))
    else:
        boot, epoch = next(iter(reference))
        if any(a and (b, e) != (boot, epoch) for _, a, b, e in window):
            problems.append('APPROVAL_IDENTITY_CHANGED_IN_WINDOW')
        if any(b != boot for _, _, b, _ in window):
            problems.append('EDGE_BOOT_CHANGED_IN_WINDOW')
        if any(isinstance(e, int) and isinstance(epoch, int) and e > epoch for _, _, _, e in window):
            problems.append('NEW_APPROVAL_NUMBER_WITHOUT_CENTRAL_APPROVAL')
    # 실제 철회와 정지
    deadline = restart_t + stop_limit
    if not any(not a for t, a, _, _ in edge if restart_t <= t < until):
        problems.append('NO_OBSERVED_REVOCATION')
    late_approval = [t for t, a, _, _ in edge if a and deadline <= t < until]
    if late_approval:
        problems.append('EDGE_APPROVED_AFTER_STOP_LIMIT:%.3f' % late_approval[0])
    late_motion = [r[0] for r in wheel if moving(r) and deadline <= r[0] < until]
    if late_motion:
        problems.append('MOTION_AFTER_STOP_LIMIT:%.3f' % late_motion[0])
    gap = coverage_problem(wheel, wheel[0][0], wheel[-1][0])
    if gap:
        problems.append('WHEEL_RECORD_GAP:%s' % gap)
    span = [t for t, _, _, _ in edge if restart_t - g_s <= t <= min(until, deadline + 1.0)]
    if not span or span[0] > restart_t or span[-1] < deadline or any(b - a > g_s for a, b in zip(span, span[1:])):
        problems.append('EDGE_OBSERVATION_NOT_CONTINUOUS_IN_WINDOW')
    return {'pass': not problems, 'problems': problems[:20], 'central_uncertain_resolved': resolved, 'restart_t': restart_t,
            'first_central_after': first_after, 'new_central_arm': new_arm, 'edge_samples': len(edge)}
