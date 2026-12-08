#!/usr/bin/env python3
"""실차 rosbag 의 '정지 시간'을 원인 후보로 나눈다(원본 읽기만). 사용(ROS+limo_msgs setup):
  stopsplit.py <새 출력 json> <bag> [세션 폴더(web/timeline.jsonl, clock.jsonl)]

학습 메모
  * 정지 = 바퀴 odom 에서 |vx|≤0.03 이고 |wz|≤0.1 (speed.py 와 같은 정의). 0.1 s 표본.
  * 한 표본은 아래 순서에서 처음 걸리는 한 칸에만 들어간다. 겹치는 원인은 앞 칸이 가져가므로 '원인 확정'이 아니라
    '그 순간 기록에서 보이는 상태'다. 입력 주제가 없으면 그 칸은 판정하지 않고 not_recorded 에 적는다.
"""
import json
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from speed import hold  # noqa: E402

WANT = ['/odom', '/cmd_vel_nav', '/safety/status', '/safety/authority', '/limo_status', '/localization/status',
        '/navigate_to_pose/_action/status', '/plan', '/rosout']


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in WANT if t in types]))
    out = {t: [] for t in WANT}
    while r.has_next():
        t, d, ts = r.read_next()
        m, s = deserialize_message(d, get_message(types[t])), ts * 1e-9
        if t == '/odom':
            out[t].append((s, m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif t == '/cmd_vel_nav':
            out[t].append((s, m.linear.x, m.angular.z))
        elif t in ('/safety/status', '/localization/status'):
            out[t].append((s, json.loads(m.data)))
        elif t == '/safety/authority':
            out[t].append((s, bool(m.data)))
        elif t == '/limo_status':
            out[t].append((s, m.control_mode, m.error_code))
        elif t == '/plan':
            if m.poses:
                out[t].append((s, 0))
        elif t == '/rosout':
            out[t].append((s, m.name, m.msg))
        else:
            out[t].append((s, any(g.status in (1, 2, 3) for g in m.status_list), [(bytes(g.goal_info.goal_id.uuid).hex(), g.status) for g in m.status_list]))
    return out, [t for t in WANT if t not in types]


def latest(rows, t, max_age=None):
    """각 시각의 직전 표본 번호(-1 = 없음/너무 오래됨)."""
    x = np.array([r[0] for r in rows]) if rows else np.array([])
    if not x.size:
        return np.full(t.size, -1)
    i = np.searchsorted(x, t, 'right') - 1
    if max_age is not None:
        i = np.where((i >= 0) & (t - x[np.clip(i, 0, None)] <= max_age), i, -1)
    return i


def windows(t, marks, before=0.0, after=0.0):
    f = np.zeros(t.size, bool)
    for s in marks:
        f |= (t >= s - before) & (t <= s + after)
    return f


def analyse(bag, session=None):
    d, missing = read(bag)
    od = np.array(d['/odom'])
    t = np.arange(od[0, 0], od[-1, 0], 0.1)
    vx, wz = np.interp(t, od[:, 0], od[:, 1]), np.interp(t, od[:, 0], od[:, 2])
    stop = (np.abs(vx) <= .03) & (np.abs(wz) <= .1)
    label = np.full(t.size, '', object)

    def put(flag, name):
        label[stop & (label == '') & flag] = name
    mapping_state = None
    if session:
        s = Path(session)
        off = json.loads((s / 'clock.jsonl').read_text().splitlines()[-1])['offset_s']
        web = [json.loads(x) for x in (s / 'web/timeline.jsonl').read_text().splitlines() if x.startswith('{') and x.endswith('}')]
        rows = [(w['t'] + off, (w.get('mapping') or {}).get('state')) for w in web]
        i = latest(rows, t, 5.0)
        mapping_state = np.array([rows[k][1] if k >= 0 else None for k in i], object)
        put(np.array([m is not None and m != 'MAPPING' for m in mapping_state]), '1 운영: 맵핑 세션이 MAPPING 아님(시작 전·시작 중·일시정지·저장·종료)')
    sf = d['/safety/status']
    if sf:
        i = latest(sf, t, 1.0)
        js = [sf[k][1] if k >= 0 else None for k in i]
        reason = np.array(['' if j is None else str(j.get('reason', '')) for j in js], object)
        bad = np.array([j is not None and (j.get('state') != 'NORMAL' or bool(j.get('latched'))) for j in js])
        sensor = np.array([any(k in r.lower() for k in ('uart', 'mcu', 'odom', 'depth', 'scan', 'stale', 'sensor', 'control_mode')) for r in reason])
        put(bad & sensor, '2 UART·센서 이상(Safety Gate 사유)')
        put(bad, '3 Safety Gate 차단(그 밖의 사유)')
        put(np.array([j is None for j in js]), '2b 안전 상태 1 s 이상 끊김')
    ls = d['/limo_status']
    if ls:
        i = latest(ls, t, 2.0)
        put(np.array([k >= 0 and (ls[k][1] != 1 or ls[k][2] != 0) for k in i]), '2 UART·MCU 상태 이상(control_mode/error_code)')
    lo = d['/localization/status']
    if lo:
        i = latest(lo, t, 3.0)
        put(np.array([k >= 0 and not lo[k][1].get('ok', True) for k in i]), '4 위치 추정(EKF 관문) 불량')
    au = d['/safety/authority']
    if au:
        i = latest(au, t, 1.0)
        put(np.array([k >= 0 and not au[k][1] for k in i]), '5 주행 권한 없음(운영자·임무 대기)')
    nv = d['/navigate_to_pose/_action/status']
    ro = d['/rosout']
    mark = lambda who, key: [s for s, n, m in ro if n == who and key in m]
    if nv:
        i = latest(nv, t)
        active = np.array([k >= 0 and nv[k][1] for k in i])
    else:
        active = None
    recovery = windows(t, [], 0)
    for name in ('spin', 'wait', 'backup'):
        for s in mark('behavior_server', 'Running ' + name):
            ends = [e for e, n, m in ro if n == 'behavior_server' and e > s and (name in m.lower() and ('failed' in m or 'completed' in m))]
            recovery |= (t >= s) & (t <= (min(ends) if ends else s + 10))
    put(recovery, '6 제어기 정체: 복구 동작 중(spin/wait/backup)')
    put(windows(t, mark('controller_server', 'Failed to make progress'), before=10.0), '6 제어기 정체: 진행 실패 직전 10 s')
    changes = mark('bt_navigator', 'Begin navigating') + mark('bt_navigator', 'goal preemption')
    put(windows(t, changes, after=3.0), '7 Frontier·목표 변경 직후 3 s')
    if active is not None:
        put(~active, '8 활성 Nav2 목표 없음(탐색 선택 대기·조작 대기)')
    pl = d['/plan']
    if pl and active is not None:
        put(active & (latest(pl, t, 3.0) < 0), '9 활성 목표인데 경로가 3 s 이상 갱신 안 됨(생성 실패 후보)')
    cn = d['/cmd_vel_nav']
    if cn:
        nx, nw = hold(cn, t, 1, .5), hold(cn, t, 2, .5)
        idle = (np.abs(nx) < .005) & (np.abs(nw) < .02)
        put(idle, '10 제어기 출력 0')
        if sf:
            out0 = np.array([j is not None and abs(j.get('vx') or 0) < .005 and abs(j.get('wz') or 0) < .02 for j in js])
            put(~idle & out0, '11 제어기 명령은 있는데 최종 출력 0(Collision Monitor·회전 제한·Gate)')
            put(~idle & ~out0, '12 최종 출력은 있는데 바퀴 정지(구동·마찰·지연)')
        put(~idle, '13 명령은 있는데 안 움직임(차단 계층 미기록)')
    put(stop, '14 분류 불가(입력 부족)')
    total = int(stop.sum())
    count = {}
    for x in label[stop]:
        count[x] = count.get(x, 0) + 1
    reasons = {}
    if sf:
        for r in reason[stop & bad]:
            reasons[r] = reasons.get(r, 0) + 1
    return dict(bag=bag, web_timeline=bool(session), not_recorded=missing, duration_s=round(float(t[-1] - t[0])),
                stopped_s=round(total / 10, 1), stopped_pct=round(100 * total / t.size, 1),
                split={k: dict(s=round(v / 10, 1), pct_of_stop=round(100 * v / total, 1)) for k, v in sorted(count.items(), key=lambda x: int(x[0].split()[0].rstrip('b')))},
                safety_reasons_while_stopped_s={k: round(v / 10, 1) for k, v in reasons.items()},
                events=dict(goal_changes=len(changes), progress_fail=len(mark('controller_server', 'Failed to make progress')),
                            planner_fail_logs=len([1 for _, n, m in ro if n == 'planner_server' and 'fail' in m.lower()])))


if __name__ == '__main__':
    res = analyse(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
    with open(sys.argv[1], 'x') as f:
        json.dump(res, f, indent=1, ensure_ascii=False)
    print(json.dumps(res, indent=1, ensure_ascii=False))
