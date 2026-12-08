#!/usr/bin/env python3
"""V4 Gazebo 저장 기록의 위치추정 방향 오차 분해(읽기만, 2026-11-30 Claude-05).

[자료] driver_topics.jsonl의 게이트 localization.pose(map→base_footprint, 약 5 Hz, 드라이버 수신 벽시각)와 gt.csv의 참값
  (x, y, yaw, 출발점 기준, Edge 관측기 수신 벽시각). 맵핑 시작에서 두 좌표가 일치(차 0.000)한 것을 확인하고 쓴다.
  odom→base와 map→odom은 이 실행에 기록되지 않았다. 그래서 두 원인을 직접 나눌 수 없고 다음만 본다.
  (1) 시간 지연: 참값을 τ만큼 늦춰 맞췄을 때 방향 오차가 얼마나 줄어드는가.
  (2) 회전 구간: 참값 방향 변화에 대한 추정 방향 변화의 비, 구간 앞·끝·정지 3 s 뒤의 오차.
  (3) 정지 중 추정 방향이 계단처럼 바뀐 횟수(뒤늦은 보정의 흔적).
[단위] 각도 deg, 시간 s. 시계는 한 호스트의 time.time(). 표본 간격(게이트 0.2 s)과 전달 지연 때문에 회전 중에는
  각속도 0.4 rad/s에서 약 ±5°까지의 겉보기 차이가 생길 수 있다.
사용: pose_error_segments.py <runs/<id>> ...
"""
import bisect
import json
import math
import sys
from pathlib import Path

RATE_ON = 0.08        # 회전 중으로 보는 참값 각속도 [rad/s]
MERGE_S = 1.0
MIN_TURN_DEG = 20.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def load(run):
    gt = [tuple(map(float, line.split(','))) for line in (run / 'gt.csv').read_text().split()]
    t = [g[0] for g in gt]
    yaw = [gt[0][3]]
    for g in gt[1:]:
        yaw.append(yaw[-1] + wrap(g[3] - yaw[-1]))          # 연속(언랩) 방향
    est = []
    for line in (run / 'driver_topics.jsonl').read_text().splitlines():
        d = json.loads(line)
        if d.get('topic') != 'gate':
            continue
        loc = d['data'].get('localization') or {}
        if loc.get('ok') and loc.get('pose'):
            p = loc['pose']
            u = p[2] if not est else est[-1][3] + wrap(p[2] - est[-1][3])
            est.append((d['t'], p[0], p[1], u, loc.get('age_s')))
    return gt, t, yaw, est


def interp(t, v, x):
    i = bisect.bisect_left(t, x)
    if i <= 0:
        return v[0]
    if i >= len(t):
        return v[-1]
    a = (x - t[i - 1]) / (t[i] - t[i - 1]) if t[i] > t[i - 1] else 0.0
    return v[i - 1] + a * (v[i] - v[i - 1])


def analyse(run):
    gt, t, yaw, est = load(run)
    err = lambda e, tau=0.0: math.degrees(wrap(e[3] - interp(t, yaw, e[0] - tau)))
    lag = []
    for k in range(-4, 31):
        tau = k * 0.05
        vals = sorted(abs(err(e, tau)) for e in est)
        lag.append((sum(vals) / len(vals), tau, vals[int(len(vals) * 0.95)]))
    best = min(lag)
    zero = next(x for x in lag if abs(x[1]) < 1e-9)
    # 참값 회전 구간
    spans = []
    step = 0.2
    x = t[0]
    while x + step <= t[-1]:
        if abs(interp(t, yaw, x + step) - interp(t, yaw, x)) / step > RATE_ON:
            if spans and x - spans[-1][1] <= MERGE_S:
                spans[-1][1] = x + step
            else:
                spans.append([x, x + step])
        x += step
    et = [e[0] for e in est]
    eyaw = [e[3] for e in est]
    t0 = est[0][0]
    rows = []
    for a, b in spans:
        dgt = math.degrees(interp(t, yaw, b) - interp(t, yaw, a))
        if abs(dgt) < MIN_TURN_DEG:
            continue
        settle = b + 1.0
        dest = math.degrees(interp(et, eyaw, settle) - interp(et, eyaw, a))
        e_at = lambda w: round(math.degrees(wrap(interp(et, eyaw, w) - interp(t, yaw, w))), 1)
        rows.append({'start_s': round(a - t0, 1), 'dur_s': round(b - a, 1), 'gt_turn_deg': round(dgt, 1),
                     'est_turn_deg_to_end_plus1s': round(dest, 1), 'ratio': round(dest / dgt, 3),
                     'err_before': e_at(a), 'err_end': e_at(b), 'err_end_plus3s': e_at(min(b + 3.0, t[-1]))})
    # 참값이 정지한 동안의 추정 방향 도약
    jumps = []
    for p, q in zip(est, est[1:]):
        still = abs(interp(t, yaw, q[0] + 0.3) - interp(t, yaw, p[0] - 0.6)) < math.radians(0.5)
        d = math.degrees(q[3] - p[3])
        if still and abs(d) > 1.0:
            jumps.append({'at_s': round(q[0] - t0, 1), 'est_jump_deg': round(d, 1), 'err_after': round(err(q), 1)})
    last = est[-1]
    return {'run': run.name, 'est_samples': len(est), 'start_err_deg': round(err(est[0]), 3),
            'lag_fit': {'mean_abs_err_at_0': round(zero[0], 2), 'best_tau_s': round(best[1], 2), 'mean_abs_err_at_best': round(best[0], 2),
                        'p95_at_0': round(zero[2], 2), 'p95_at_best': round(best[2], 2)},
            'turns': rows, 'jumps_while_still': jumps, 'final_err_deg': round(err(last), 1)}


if __name__ == '__main__':
    print(json.dumps([analyse(Path(p)) for p in sys.argv[1:]], ensure_ascii=False, indent=1))
