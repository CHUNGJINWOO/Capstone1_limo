"""[d44] 추론 전에 장면·명령·seed를 고정해 작업 목록(jobs)을 만든다(결과를 보고 고르지 않기 위해서다).

장면 시각 t는 영상 첫 프레임부터의 초. 모델 입력은 항상 t '이전' 프레임만 쓴다.

두 가지 입력 방식
 1) single: 현재 프레임 1장(에피소드 인덱스 0). 같은 화면에 다른 명령을 넣어 명령 반응을 본다.
 2) episode: 공식 indoor 계약은 '로봇의 이동 한 단계마다 프레임 1장'이다. 15 FPS 영상 프레임 번호를 단계로 쓰지 않고,
    EKF 오도메트리(/odometry/filtered, odom 평면)에서 이동 0.25 m 또는 회전 15°가 쌓일 때마다 한 단계로 센다
    (공식 VLN-CE 평가의 기본 동작 크기를 기준으로 한 이 실험의 설계 선택). 지시가 주어진 구간 시작을 인덱스 0으로 둔다.

사용: python make_jobs.py <local_data 작업 폴더>
"""
import json
import math
import sys
from pathlib import Path

import frames as F

STEP_M, STEP_RAD = 0.25, math.radians(15)
SEEDS = [0, 1, 2, 3, 4]

DOORS = 'Walk past the white pillar on your right and go to the glass doors.'
SINGLE = [   # (장면 ID, t[s], 장면 설명, [명령...])
    ('s1_lobby', 75.0, '정지: 유리 난간 로비, 오른쪽 흰 기둥, 멀리 유리문',
     ['Walk forward toward the glass doors.', 'Turn left and stop.', 'Turn right and stop.', 'Stop.']),
    ('s2_pillar_doors', 148.0, '주행 중: 오른쪽 기둥과 정면 유리문', [DOORS]),
    ('s3_window_brick', 127.0, '주행 중: 큰 창과 벽돌 벽', ['Walk toward the window and stop in front of it.', 'Turn left at the brick wall.']),
    ('s4_window_near', 180.0, '주행 중: 창에 접근', ['Walk forward.', 'Turn around and walk back.']),
    ('s5_pillar_close', 201.0, '정체 직전: 기둥이 오른쪽 가까이', [DOORS]),
    ('s6_stall', 222.0, '실제 정체(PolygonStop 이후 정지): 기둥 모서리 앞',
     [DOORS, 'Turn left to get around the white pillar, then walk to the glass doors.', 'Turn right and stop.', 'Stop.']),
]
EPISODES = [  # (ID, 구간 시작 t, 끝 t, 설명, 명령)
    ('e1_to_doors_a', 141.0, 160.0, '회전 후 유리문 방향 직진, 기둥 접근', DOORS),
    ('e2_to_doors_stall', 188.5, 222.0, '유리문 방향 직진 후 기둥 앞 정체', DOORS),
]


def steps(ekf, t0_abs, t1_abs):
    """[t0, t1] 안의 단계 시각 목록. 첫 항목은 시작 시각(인덱스 0)."""
    inside = [r for r in ekf if t0_abs <= r[0] <= t1_abs]
    out, last = [(t0_abs, inside[0][1:4], 'start')], inside[0]
    for r in inside:
        d = math.hypot(r[1] - last[1], r[2] - last[2])
        a = abs(math.atan2(math.sin(r[3] - last[3]), math.cos(r[3] - last[3])))
        if d >= STEP_M or a >= STEP_RAD:
            out.append((r[0], r[1:4], 'move' if d >= STEP_M else 'turn'))
            last = r
    return out


def main(work):
    from alpamayo2_edge_robotics.prompt import history_frame_indices
    work = Path(work)
    bag = json.loads((work / 'limo/bag_extract2.json').read_text())
    rows = F.index()
    t0 = rows[0][0]
    fdir = work / 'limo/frames'
    fdir.mkdir(parents=True, exist_ok=True)

    def save(t_abs):
        i = F.nearest_before(rows, t_abs)
        p = fdir / f'{rows[i][1]}_{rows[i][2]:05d}.jpg'
        if not p.exists():
            p.write_bytes(F.raw_jpeg(rows[i]))                    # 카메라 JPEG 그대로
        return str(p), {'file': p.name, 'video_t': round(rows[i][0] - t0, 3), 'wall_epoch': rows[i][0]}

    single, episode = [], []
    for sid, t, desc, goals in SINGLE:
        path, info = save(t0 + t)
        for k, goal in enumerate(goals):
            single.append({'id': f'{sid}_c{k}', 'goal': goal, 'frames': [path], 'frame_indices': [0], 'seeds': SEEDS,
                           'meta': {'mode': 'single', 'scene': sid, 'desc': desc, 't_obs': info}})
    # 결정성 확인: 같은 입력·같은 seed 3회
    first = dict(single[0], id='d0_same_seed', seeds=[0, 0, 0])
    single.insert(1, first)

    for eid, a, b, desc, goal in EPISODES:
        ev = steps(bag['ekf'], t0 + a, t0 + b)
        saved = [save(e[0]) for e in ev]
        for n, (t_abs, pose, kind) in enumerate(ev):
            idx = history_frame_indices(n)
            episode.append({'id': f'{eid}_step{n:02d}', 'goal': goal, 'frames': [saved[i][0] for i in idx],
                            'frame_indices': idx, 'seeds': [0, 1, 2],
                            'meta': {'mode': 'episode', 'scene': eid, 'desc': desc, 'step': n, 'event': kind,
                                     'ekf_odom_xyyaw': [round(v, 4) for v in pose], 't_obs': saved[n][1],
                                     't_step_abs': t_abs}})
        # 정체 구간: 이동이 없어 단계가 늘지 않으므로 같은 이력에 끝 시각의 프레임만 새로 본 재예측
        if eid == 'e2_to_doors_stall':
            path, info = save(t0 + b)
            n = len(ev) - 1
            idx = history_frame_indices(n)
            episode.append({'id': f'{eid}_stall_now', 'goal': goal, 'frames': [saved[i][0] for i in idx[:-1]] + [path],
                            'frame_indices': idx, 'seeds': [0, 1, 2],
                            'meta': {'mode': 'episode', 'scene': eid, 'desc': '마지막 단계 이력 + 정체 시점 현재 프레임(재앵커)',
                                     'step': n, 'event': 'stall_reanchor',
                                     'ekf_odom_xyyaw': [round(v, 4) for v in ev[-1][1]], 't_obs': info, 't_step_abs': t0 + b}})
    for name, jobs in (('jobs_single.json', single), ('jobs_episode.json', episode),
                       ('jobs_smoke.json', [dict(single[0], id='smoke', seeds=[0])])):
        (work / 'limo' / name).write_text(json.dumps({'jobs': jobs}, ensure_ascii=False, indent=1))
        print(name, len(jobs), 'jobs', sum(len(j['seeds']) for j in jobs), 'calls')


if __name__ == '__main__':
    main(sys.argv[1])
