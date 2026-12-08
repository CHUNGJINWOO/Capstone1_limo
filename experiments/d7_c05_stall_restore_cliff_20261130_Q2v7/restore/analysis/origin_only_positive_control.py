"""origin_only_changes.py의 양성 대조(2026-11-30, Claude-05): '없음' 집계가 검출기 고장이 아닌지 확인한다.

합성 rosbag(sqlite3 + metadata.yaml)에 원점만 변한 쌍(모호 1개, 모호 아님 1개), 칸이 변한 쌍, 같은 쌍을 넣고
집계가 정확히 그만큼 잡는지 본다. CDR 부호화는 여기서 직접 하므로 해석기의 독립 검증은 아니다(별도 대조 필요).
사용: python3 -I origin_only_positive_control.py <빈 임시 루트> <후보 central 디렉터리>
"""
import importlib.util
import json
import sqlite3
import struct
import sys
from pathlib import Path

import yaml


def cdr(sec, w, h, ox, oy, data):
    body = bytearray()

    def put(fmt, align, *v):
        body.extend(b'\x00' * (-len(body) % align))
        body.extend(struct.pack('<' + fmt, *v))

    put('iI', 4, sec, 0); put('I', 4, 4); body.extend(b'map\x00')
    put('iI', 4, 0, 0); put('f', 4, 0.05); put('II', 4, w, h)
    put('ddd', 8, ox, oy, 0.0); put('dddd', 8, 0.0, 0.0, 0.0, 1.0)
    put('I', 4, len(data)); body.extend(data)
    return b'\x00\x01\x00\x00' + bytes(body)


def main(argv):
    root, central = Path(argv[1]), Path(argv[2])
    here = Path(__file__).with_name('origin_only_changes.py')
    spec = importlib.util.spec_from_file_location('oc', here)
    oc = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(oc)
    bag = root / 'experiments/pc/bag'
    a, b = bytes([0, 100, 0, 0, 0, 0]), bytes([100, 100, 0, 0, 0, 0])
    msgs = [(0.0, -16.470, -3.0, a), (0.2, -16.530, -3.0, a),   # 원점만(반올림 -16.5로 겹침 → 모호)
            (5.0, -16.530, -3.0, b),                             # 칸 변화
            (10.0, -16.530, -3.0, b),                            # 완전히 같음(GridHistory에서는 하나)
            (15.0, -2.000, -3.0, b),                             # 원점만(반올림 겹침 없음 → 모호 아님)
            (20.0, -2.000, -3.0, a)]
    db = sqlite3.connect(bag / 'rosbag_0.db3')
    db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT)')
    db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB)')
    db.execute("INSERT INTO topics VALUES(1, '/map', 'nav_msgs/msg/OccupancyGrid')")
    for t, ox, oy, data in msgs:
        db.execute('INSERT INTO messages(topic_id, timestamp, data) VALUES(1, ?, ?)',
                   (int((1000 + t) * 1e9), cdr(100, 3, 2, ox, oy, data)))
    db.commit(); db.close()
    (bag / 'metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
        'relative_file_paths': ['rosbag_0.db3'], 'compression_format': '',
        'topics_with_message_count': [{'topic_metadata': {'name': '/map'}, 'message_count': len(msgs)}]}}))
    out = root / 'out'
    oc.main(['x', str(root), str(central), str(out)])
    r = json.loads((out / 'origin_only.json').read_text())['bags'][0]
    got = {'pairs': r['pairs'], 'ambiguous': [p['ambiguous_if_saved_new'] for p in r['origin_only_pairs']],
           'window_amb': r['virtual_windows']['0.32']['ambiguous_if_any_version'], 'clock': r['clock'],
           'v3e': r['v3e_rule_unconfirmable_messages']}
    want_pairs = {'same_all': 1, 'origin_only': 2, 'content_changed': 2}
    ok = (got['pairs'] == want_pairs and got['ambiguous'] == [True, False] and got['clock'] == 'SIM_TIME'
          and got['v3e'] == 4)
    print('POSITIVE_CONTROL', 'PASS' if ok else 'FAIL', json.dumps(got))
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main(sys.argv))
