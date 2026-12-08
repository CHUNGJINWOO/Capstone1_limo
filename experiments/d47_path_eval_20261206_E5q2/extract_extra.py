"""[d47] 17:32 bag 에서 깊이 장애물 점(base_footprint, 수평 보정본)과 저장 지도만 추가로 뽑는다(읽기 전용).

ROS 메시지 해석만 하고 노드를 만들지 않는다. 사용: (source ROS) python3 -s -B extract_extra.py <bag.db3> <out.npz>
"""
import sqlite3
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main(db, out):
    con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)

    def messages(name):
        i, t = con.execute('select id,type from topics where name=?', (name,)).fetchone()
        cls = get_message(t)
        for ts, data in con.execute('select timestamp,data from messages where topic_id=? order by timestamp', (i,)):
            yield ts * 1e-9, deserialize_message(data, cls)

    times, stamps, ptr, chunks = [], [], [0], []
    for t, m in messages('/depth_obstacles/points_leveled'):
        assert m.header.frame_id == 'base_footprint' and [f.name for f in m.fields][:3] == ['x', 'y', 'z']
        a = np.frombuffer(bytes(m.data), np.float32).reshape(-1, m.point_step // 4)[:, :2]
        a = a[np.isfinite(a).all(1)]
        times.append(t); stamps.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        chunks.append(a.copy()); ptr.append(ptr[-1] + len(a))
    _, m = next(messages('/map'))
    grid = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
    q = m.info.origin.orientation
    assert abs(q.z) < 1e-6
    np.savez_compressed(out, depth_t=times, depth_stamp=stamps, depth_ptr=ptr, depth_xy=np.concatenate(chunks),
                        map=grid, map_info=[m.info.resolution, m.info.origin.position.x, m.info.origin.position.y])
    print(len(times), 'depth msgs', ptr[-1], 'points', grid.shape)


main(sys.argv[1], sys.argv[2])
