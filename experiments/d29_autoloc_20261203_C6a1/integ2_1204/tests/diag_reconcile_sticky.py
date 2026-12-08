"""[Claude-06 12-04 진단] e2e_a1 의 S10_new_mission_accepted 실패(RECONCILIATION_REQUIRED)를 서버만으로 순서를 고정해 재현한다.

주행 임무가 진행 중일 때 안전 문맥 변화 무효화(invalidate_movement)가 Agent 의 CANCELED 응답보다 먼저 처리되는 순서 / 반대 순서를 비교한다.
통과·실패 판정을 바꾸는 시험이 아니라 동작 기록이다. 사용: DIAG_SERVER=<server 폴더> python3 -s -B diag_reconcile_sticky.py"""
import os
import sys
import tempfile
import time
from pathlib import Path

sys.path.insert(0, os.environ['DIAG_SERVER'])
from fleet_server.__main__ import Cfg              # noqa: E402
from fleet_server.db import DB                     # noqa: E402
from fleet_server.service import Fleet             # noqa: E402


def run(order):
    d = Path(tempfile.mkdtemp())
    db = DB(str(d / 'f.db'))
    cfg = Cfg() if callable(Cfg) else Cfg
    f = Fleet(db, cfg)
    now = time.time()
    f.robots['R'] = {'robot_id': 'R', 'first_seen': now, 'last_seen': now, 'agent': {'boot_id': 'b', 'mode': 'real', 'simulated': False},
                     'state': None, 'state_ts': None, 'map_version': None, 'map_meta': None, 'online': True, 'reconciled': True, 'reconciliation_required': False}
    db.x("INSERT INTO missions(mission_id,robot_id,type,goal_json,status,created_by,created_at,updated_at) VALUES('m1','R','navigate_to_pose','{}','ACCEPTED','operator',?,?)", (now, now))
    db.x("INSERT INTO commands(command_id,robot_id,mission_id,type,payload_json,status,seq,attempts,created_at,owner_boot_id) VALUES('c1','R','m1','navigate_to_pose','{}','ACCEPTED',1,1,?,'b')", (now,))
    f.check_session = lambda *a, **k: f.robots['R']
    f.dispatch_next = lambda *a, **k: None

    def invalidate():
        with f.lock, f.state_transaction():
            f.invalidate_movement('R', 'safety context missing, stale or changed')

    def ack():
        f.ack_command('R', 'c1', 'CANCELED', 'canceled due to safety fault', agent_boot_id='b')

    for step in order:
        dict(invalidate=invalidate, ack=ack)[step]()
    return dict(order=' → '.join(order), command=db.one("SELECT status FROM commands WHERE command_id='c1'")['status'],
                mission=db.one("SELECT status FROM missions WHERE mission_id='m1'")['status'],
                robot_flag=f.robots['R']['reconciliation_required'])


for o in (('ack', 'invalidate'), ('invalidate', 'ack')):
    print(run(o))
