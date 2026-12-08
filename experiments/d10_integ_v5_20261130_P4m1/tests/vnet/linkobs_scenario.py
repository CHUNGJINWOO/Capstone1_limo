"""SCEN=linkobs: 시계 판정의 링크 조건 비교용 관측. 주행하지 않는다(센서·시계 트래픽은 실제 체인 그대로 흐른다).

D5_LINKOBS_S 동안(기본 60 s) 기다리면서 D5_LINKPLAN("초:제어명령;초:제어명령")을 실행한다. 지표는 실행 뒤 net_status.jsonl에서
analysis/link_report.py가 계산한다. 여기의 PASS/FAIL은 **자료가 성립하는가**만 본다(빈 로그·시계 보고 미수신을 성공으로 세지 않는다).
"""
import json
import os
import time


def run(d, out):
    dur = float(os.environ.get('D5_LINKOBS_S', '60'))
    plan = []
    for item in os.environ.get('D5_LINKPLAN', '').split(';'):
        if item.strip():
            at, cmd = item.split(':', 1)
            plan.append((float(at), cmd.strip()))
    plan.sort()
    t0 = time.time()
    done = []
    while time.time() - t0 < dur:
        while plan and time.time() - t0 >= plan[0][0]:
            at, cmd = plan.pop(0)
            d.ctl(cmd)
            done.append({'at_s': at, 'cmd': cmd, 't_wall': time.time()})
        d.spin(0.1)
    json.dump({'start_wall': t0, 'duration_s': dur, 'plan_done': done}, open(os.path.join(out, 'linkobs.json'), 'w'), indent=1)
    rows = n_clock = n_bound = 0
    try:
        for line in open(os.path.join(out, 'net_status.jsonl')):
            c = json.loads(line)['adapter'].get('clock_sync')
            rows += 1
            n_clock += c is not None
            n_bound += bool(c) and c.get('bound_lo_ns') is not None
    except (OSError, ValueError, KeyError):
        pass
    d.check('observation_has_status_rows', rows > dur * 5, {'rows': rows, 'duration_s': dur})
    d.check('clock_status_present', n_clock == rows and rows > 0, {'clock_rows': n_clock})
    d.check('probe_replies_observed', n_bound > 0, {'rows_with_bound': n_bound})     # 0이면 판정 비교가 성립하지 않는다
    d.check('plan_fully_executed', not plan, {'left': plan, 'done': len(done)})
