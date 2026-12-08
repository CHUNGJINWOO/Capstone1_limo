#!/usr/bin/env python3
"""[d56] 도착 구간(E07~E15)마다: Nav2 SUCCEEDED(status 4) 시각, 그 뒤 처음 |vx|>0.02 또는 |wz|>0.05 가 되는 시각, 다음 목표 명령 시각을 계산한다.
목적: 검사기 'FAIL(끝 정지 0.0 s)'이 실제로 도착 뒤에도 움직인 것인지, 구간 끝에 다음 목표 출발이 걸린 것인지 구분. 읽기 전용. 사용: blockb_arrival_check.py <csv 폴더> <episodes.jsonl> <새 json>"""
import sys, json, numpy as np
csvd, epf, outp = sys.argv[1], sys.argv[2], sys.argv[3]
L = lambda n: np.genfromtxt(f'{csvd}/{n}', delimiter=',', names=True, dtype=None, encoding='utf-8')
od, st = L('odom.csv'), L('navigate_to_pose__action_status.csv')
eps = [json.loads(l) for l in open(epf)]
cues = sorted(c['t_limo'] for e in eps for c in e.get('commands', []) if c['type'] in ('goal', 'stop', 'hold'))
res = []
for e in eps:
    if e['behavior'] != 'goal_stop': continue
    w0, w1 = e['limo_window']; t_succ = None; seen = {}
    # 목표 id 별 상태를 추적해, 구간 안에서 어떤 id 가 새로 4(SUCCEEDED)가 되는 시각을 찾는다(이전 목표의 남은 4 는 제외)
    for r in st:
        if r['recv_t'] < w0 - 2: 
            for x in str(r['status_list']).split(';'):
                if ':' in x: seen[x.split(':')[0]] = x.split(':')[1]
            continue
        if r['recv_t'] > w1 + 5: break
        for x in str(r['status_list']).split(';'):
            if ':' not in x: continue
            i, v = x.split(':')
            if v == '4' and seen.get(i) != '4' and t_succ is None: t_succ = float(r['recv_t'])
            seen[i] = v
    nxt = [c for c in cues if c > w0 + 1]
    t_next = nxt[0] if nxt else None
    out = {'episode': e['episode'], 'checker': e['quality'], 'window_s': round(w1 - w0, 1), 'succeeded_t_rel': None, 'next_cue_rel': None, 'operator_result': e.get('operator_result')}
    if t_succ:
        out['succeeded_t_rel'] = round(t_succ - w0, 2)
        t = od['recv_t']; mov = (np.abs(od['vx']) > 0.02) | (np.abs(od['wz']) > 0.05)
        # SUCCEEDED 이후 처음으로 1 s 이상 계속 정지인 시각(t_still), 그 뒤 처음 움직이는 시각(t_move)
        idx = np.where(t >= t_succ)[0]; t_still = None
        for k in idx:
            win = (t >= t[k]) & (t < t[k] + 1.0)
            if win.sum() > 20 and not mov[win].any(): t_still = float(t[k]); break
        out['settle_after_success_s'] = round(t_still - t_succ, 2) if t_still else None
        if t_still:
            later = np.where((t > t_still) & mov)[0]; t_move = float(t[later[0]]) if len(later) else float(t[-1])
            out['still_duration_s'] = round(t_move - t_still, 2); out['moved_again_rel'] = round(t_move - w0, 2)
        if t_next: out['next_cue_rel'] = round(t_next - w0, 2)
    res.append(out)
json.dump(res, open(outp, 'w'), indent=1, ensure_ascii=False)
for r in res: print(r)
