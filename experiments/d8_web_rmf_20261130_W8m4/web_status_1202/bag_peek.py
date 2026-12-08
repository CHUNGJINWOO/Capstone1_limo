#!/usr/bin/env python3
"""[Claude-04] 실차 Central rosbag(읽기 전용)의 상태 토픽 요약. 사용: bag_peek.py <bag_0.db3>"""
import json, sqlite3, sys, collections
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
db = sqlite3.connect('file:%s?mode=ro&immutable=1' % sys.argv[1], uri=True)
ids = {n: i for i, n in db.execute('select id,name from topics')}
for t in ('/d5/edge/state', '/d3/central/state', '/d5/gate/status', '/d3/central/decoder_status', '/d3/central/depth_delivery', '/d5/gate/authority'):
    rows = db.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids[t],)).fetchall()
    print('==', t, len(rows))
    if not rows: continue
    for i in (0, len(rows) // 2, len(rows) - 1):
        print(i, deserialize_message(rows[i][1], String).data[:1800])
