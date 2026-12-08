"""[d47] PLAN.md §3(자연어 명령)와 §4(adapter 평가)의 추론 작업 목록을 결과를 보기 전에 만든다.

c1 은 Nav2 /plan 의 국소 목표 방위를 정해진 문구로 바꾼 것이다(좌표를 모델에 넣지 않는다: 공식 입력은 영상+영어 문장뿐).
사용: /usr/bin/python3 -s -B make_jobs.py
"""
import json
import math

import common as K


def nav_command(goal):
    b = math.degrees(math.atan2(goal[1], goal[0]))
    side = 'left' if b > 0 else 'right'
    if abs(b) <= 20:
        return 'Walk forward.'
    if abs(b) <= 60:
        return f'Walk forward and bear {side}.'
    return f'Turn {side}, then walk forward.'


def main():
    rec = K.Record()
    jobs, skipped = [], []
    for k, base in enumerate(K.scene_jobs()):
        A, side_a, O, B, side_b = K.SCENES[k]
        t = base['meta']['t_obs']['wall_epoch']
        goal = rec.local_goal(t)
        cmds = {0: (K.GENERAL, None), 2: (f'Walk to the {A}.', side_a), 3: (f'Go toward the {A}.', side_a),
                4: (f'Head over to the {A}.', side_a), 5: (f'Walk past the {O} and go to the {A}.', side_a),
                6: (f'Walk to the {A} and stop in front of it.', side_a), 7: (K.STOPS[0], 'S'), 8: (K.STOPS[1], 'S'),
                9: (K.STOPS[2], 'S'), 10: (f'Walk to the {B}.', side_b), 11: (f'Go toward the {B}.', side_b)}
        if goal:
            cmds[1] = (nav_command(goal), 'N')
        else:
            skipped.append(k)
        for c, (text, expect) in sorted(cmds.items()):
            jobs.append({'id': f's{k:02d}_c{c:02d}', 'goal': text, 'frames': base['frames'], 'frame_indices': base['frame_indices'],
                         'seeds': [0, 1, 2], 'meta': {'scene': k, 'cmd': c, 'expect': expect, 'base_job': base['id'],
                                                      't_obs': base['meta']['t_obs'], 'nav_goal': goal, 'mode': 'nl'}})
    with open(K.BIG / 'jobs_nl.json', 'x') as f:
        json.dump({'jobs': jobs, 'no_nav_goal_scenes': skipped}, f, ensure_ascii=False, indent=1)
    m0 = json.loads((K.ROOT / 'local_data/d44_alpamayo_A7r1/results/m0_b6_1205/jobs.json').read_text())['jobs']
    with open(K.BIG / 'jobs_m0a.json', 'x') as f:
        json.dump({'jobs': [j for j in m0 if j['id'][0] == 'a']}, f, ensure_ascii=False, indent=1)
    print(len(jobs), 'nl jobs, no nav goal:', skipped, [j['goal'] for j in jobs if j['meta']['cmd'] == 1])


main()
