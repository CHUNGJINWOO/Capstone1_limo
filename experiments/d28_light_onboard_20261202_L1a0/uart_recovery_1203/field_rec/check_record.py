#!/usr/bin/env python3
"""기록 확인: 요청 토픽마다 저장된 메시지 수를 보고, 0건은 '미수신'으로 표시한다(성공으로 세지 않는다).
학습 메모: 빈 기록이나 빠진 토픽을 뒤늦게 알면 시험을 다시 해야 하므로 끝나자마자 본다.
사용: check_record.py <record_field.sh의 기록 폴더>   종료코드 0=필수 토픽 모두 수신, 1=필수 누락, 2=기록 없음"""
import pathlib
import sqlite3
import sys

REQUIRED = ['/scan', '/tf', '/odom', '/odometry/filtered', '/map', '/local_costmap/costmap', '/global_costmap/costmap',
            '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_checked', '/safety/status', '/limo_base/state', '/limo_base/cmd_diag',
            '/limo_status', '/explore/decision']
root = pathlib.Path(sys.argv[1])
dbs = sorted((root / 'bag').glob('*.db3'))
if not dbs:
    print('기록 파일 없음:', root / 'bag')
    raise SystemExit(2)
count = {}
for db in dbs:
    con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    for name, n in con.execute('select t.name, count(m.id) from topics t left join messages m on m.topic_id=t.id group by t.id'):
        count[name] = count.get(name, 0) + n
    con.close()
missing = []
for topic in (root / 'topics_requested.txt').read_text().split():
    n = count.get(topic, 0)
    mark = 'OK' if n else ('MISSING(필수)' if topic in REQUIRED else '미수신')
    if not n and topic in REQUIRED:
        missing.append(topic)
    print(f'{n:8d}  {mark:14s} {topic}')
print('파일 %d개, 필수 누락 %d개 %s' % (len(dbs), len(missing), missing))
raise SystemExit(1 if missing else 0)
