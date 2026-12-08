#!/usr/bin/env python3
"""E2E 기록에서 PAUSE·STOP 의 '실제 정지'를 따로 확인한다: 상태 보고 시각의 시뮬 참값 속도·구동 명령·활성 goal.
사용: s0_stop_evidence.py <결과 폴더>"""
import json, sys
R = sys.argv[1]
steps = [json.loads(l) for l in open(f'{R}/steps.jsonl')]
obs = [json.loads(l) for l in open(f'{R}/observe.jsonl')]
obs = [o for o in obs if o.get('truth')]
ops = [(s['t'], s['op']) for s in steps if s.get('op') and s.get('status') == 202]
checks = {s['check']: s['t'] for s in steps if 'check' in s}
def window(a, b):
    w = [o for o in obs if a <= o['t'] <= b]
    mv = [o for o in w if abs(o['truth'][3]) > 0.005 or abs(o['truth'][4]) > 0.02]
    cmd = [o for o in w if (c := o['cmd'].get('/limo_driver/cmd_vel')) and c[0] < 0.3 and (abs(c[1]) > 1e-3 or abs(c[2]) > 1e-3)]
    goals = [o for o in w if o['active_goals']]
    return {'samples': len(w), 'moving': len(mv), 'nonzero_cmd': len(cmd), 'active_goal': len(goals), 'span_s': round(b - a, 1)}
t = {op: ts for ts, op in ops}
p_done = checks.get('PAUSE → PAUSED'); resume = t.get('RESUME'); s_done = checks.get('STOP → 종료 상태'); end = obs[-1]['t']
if resume is None:   # RESUME 이 거부된 실행: PAUSED 확인부터 STOP 요청(없으면 관측 끝)까지를 본다
    resume = t.get('STOP', end)
out = {'PAUSED 확인 ~ RESUME 요청': window(p_done, resume), 'STOP 확인 뒤 ~ 관측 끝': window(s_done, end)}
before = [o for o in obs if o['t'] <= p_done]
last_move = max((o['t'] for o in before if abs(o['truth'][3]) > 0.005 or abs(o['truth'][4]) > 0.02), default=None)
out['PAUSE 요청 → 마지막 움직임[s]'] = None if last_move is None else round(last_move - t['PAUSE'], 2)
out['마지막 움직임 → PAUSED 확인[s]'] = None if last_move is None else round(p_done - last_move, 2)
ok = all(v['moving'] == 0 and v['nonzero_cmd'] == 0 and v['active_goal'] == 0 and v['samples'] > 0 for k, v in out.items() if isinstance(v, dict))
out['pass'] = ok
print(json.dumps(out, ensure_ascii=False, indent=1)); json.dump(out, open(f'{R}/stop_evidence.json', 'w'), ensure_ascii=False, indent=1)
sys.exit(0 if ok else 1)
