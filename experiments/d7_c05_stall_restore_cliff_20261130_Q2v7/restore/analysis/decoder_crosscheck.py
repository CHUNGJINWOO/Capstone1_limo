"""직접 CDR 해석기와 rclpy 역직렬화를 같은 bag에서 대조(DDS 참여자 생성 없음). 사용: python3 decoder_crosscheck.py <db3...>"""
import importlib.util
import sqlite3
import sys
from pathlib import Path
from urllib.parse import quote

from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message

spec = importlib.util.spec_from_file_location('oc', Path(__file__).with_name('origin_only_changes.py'))
oc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(oc)
bad = total = 0
for f in sys.argv[1:]:
    db = sqlite3.connect('file:%s?mode=ro&immutable=1' % quote(str(Path(f).resolve())), uri=True)
    for (blob,) in db.execute('SELECT m.data FROM messages m JOIN topics t ON m.topic_id = t.id '
                              "WHERE t.name LIKE '%/map' AND t.type = 'nav_msgs/msg/OccupancyGrid'"):
        sec, frame, res, w, h, ox, oy, data = oc.parse_grid(blob)
        m = deserialize_message(blob, OccupancyGrid)
        ref = (m.header.stamp.sec, m.header.frame_id, m.info.resolution, m.info.width, m.info.height,
               m.info.origin.position.x, m.info.origin.position.y, m.data.tobytes())
        total += 1
        bad += (sec, frame, res, w, h, ox, oy, data) != ref
    db.close()
    print('checked', f)
print('DECODER_CROSSCHECK', 'PASS' if total and not bad else 'FAIL', 'messages', total, 'mismatch', bad)
sys.exit(0 if total and not bad else 1)
