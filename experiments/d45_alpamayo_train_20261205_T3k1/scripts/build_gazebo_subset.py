"""[d45] 기존 Gazebo(LIMO 모델, office world) 기록 d37 sim_office_rec1/2에서 소형 LeRobot v3 subset을 만든다.

- 자료: /rec/rgb/compressed(영상)와 /odometry/filtered(EKF). 둘 다 헤더 stamp(시뮬레이션 시각)를 쓴다.
- 영상 시각에서 EKF 자세를 선형 보간한다(앞뒤 표본 간격 0.2 s 이내일 때만, 외삽 없음).
- 키프레임·구간 분류·라벨 규칙은 TartanGround subset과 동일(0.15 m / 15°, 16키프레임 구간, 행 6개).
  ROS 좌표는 이미 z 위·반시계 yaw라서 부호 변환이 없다.
- rec1은 약 105 s에 정체가 시작되므로 첫 영상 뒤 100 s까지만 학습에 쓴다. rec2는 검증용.
- 한계: 같은 world의 다른 실행이라 '환경 독립' 검증이 아니다. 성공 도착이 입증된 주행이 아니며,
  명령은 이동 형태에서 만든 motion_derived 약라벨이다. EKF는 참값이 아니다.

CDR 메시지는 ROS 설치 없이 필요한 필드만 직접 해석한다(읽기 전용 sqlite).
사용: python build_gazebo_subset.py <출력 폴더>
"""
import bisect
import hashlib
import io
import json
import math
import sqlite3
import struct
import sys
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from a2e_robotics_rendering.conventions import planar_to_world
from a2e_robotics_rendering.labels import waypoints_from_poses
from PIL import Image

from build_tartan_subset import GOALS, ROWS, WINDOW, classify, keyframes

BASE = Path(__file__).resolve().parents[3] / 'local_data' / 'd37_rtab_runs'
SPLITS = {'train': ('sim_office_rec1', 100.0), 'val': ('sim_office_rec2', None)}


def align(offset, n):          # CDR 정렬은 4바이트 encapsulation 헤더 뒤를 기준으로 한다
    return 4 + (offset - 4 + n - 1) // n * n


def string(d, o):
    o = align(o, 4)
    n = struct.unpack_from('<I', d, o)[0]
    return d[o + 4:o + 4 + n - 1].decode(), o + 4 + n


def stamp(d):
    sec, nsec = struct.unpack_from('<iI', d, 4)
    return sec + nsec * 1e-9


def odometry(d):
    _, o = string(d, 12)
    _, o = string(d, o)
    return stamp(d), struct.unpack_from('<7d', d, align(o, 8))


def compressed(d):
    _, o = string(d, 12)
    _, o = string(d, o)
    o = align(o, 4)
    n = struct.unpack_from('<I', d, o)[0]
    return stamp(d), d[o + 4:o + 4 + n]


def read(rec, limit_s):
    c = sqlite3.connect(f'file:{BASE / rec / "bag" / "bag_0.db3"}?mode=ro', uri=True)
    topics = {n: i for i, n in c.execute('select id,name from topics')}
    q = 'select data from messages where topic_id=? order by timestamp'
    odo = sorted(odometry(d) for (d,) in c.execute(q, (topics['/odometry/filtered'],)))
    times = [t for t, _ in odo]
    frames, poses = [], []
    images = sorted(compressed(d) for (d,) in c.execute(q, (topics['/rec/rgb/compressed'],)))
    for t, blob in images:
        if limit_s and t - images[0][0] > limit_s:
            break
        i = bisect.bisect_right(times, t)
        if i == 0 or i == len(times) or times[i] - times[i - 1] > 0.2:
            continue
        a, b = odo[i - 1][1], odo[i][1]
        w = (t - times[i - 1]) / (times[i] - times[i - 1])
        ya, yb = (math.atan2(2 * (p[6] * p[5] + p[3] * p[4]), 1 - 2 * (p[4] ** 2 + p[5] ** 2)) for p in (a, b))
        poses.append((a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]), 0.0, ya + w * math.remainder(yb - ya, 2 * math.pi)))
        frames.append((t, blob))
    p = np.array(poses)
    return frames, p[:, 0], p[:, 1], p[:, 2], p[:, 3]


def main(out):
    out = Path(out)
    if out.exists():
        sys.exit('출력 폴더가 이미 있음')
    log = {}
    tasks = list(GOALS.values())
    for split, (rec, limit) in SPLITS.items():
        frames, x, y, z, yaw = read(rec, limit)
        keys = keyframes(x, y, yaw)
        chosen, s = [], 0
        while s + WINDOW <= len(keys):           # 자료가 적으므로 4키프레임씩 밀며 겹치지 않는 '행' 구간을 찾는다
            kind = classify(x, y, z, yaw, keys[s:s + WINDOW])
            if kind:
                chosen.append((kind, keys[s:s + WINDOW]))
                s += ROWS                        # 에피소드의 행(앞 6키프레임)은 서로 겹치지 않는다
            else:
                s += 2
        folder = out / split
        (folder / 'meta' / 'episodes' / 'chunk-000').mkdir(parents=True)
        (folder / 'data' / 'chunk-000').mkdir(parents=True)
        rows = {k: [] for k in ('episode_index', 'frame_index', 'task_index', 'timestamp', 'action', 'observation.images.front')}
        episodes, manifest = [], []
        size = None
        for number, (kind, seg) in enumerate(chosen):
            idx = np.array(seg)
            pos, rot = planar_to_world(x[idx], y[idx], yaw[idx], np.zeros(len(idx)))
            for row in range(ROWS):
                label = waypoints_from_poses(pos, rot, np.zeros(len(idx), bool), row)
                blob = frames[seg[row]][1]
                size = Image.open(io.BytesIO(blob)).size
                rows['episode_index'].append(number); rows['frame_index'].append(row)
                rows['task_index'].append(tasks.index(GOALS[kind])); rows['timestamp'].append(row / 2.0)
                rows['action'].append(label.astype(np.float32).reshape(-1).tolist())
                rows['observation.images.front'].append({'bytes': blob, 'path': f'{rec}_{seg[row]:05d}.jpg'})
            episodes.append({'episode_index': number, 'length': ROWS, 'tasks': [GOALS[kind]]})
            manifest.append({'episode_id': f'{rec}_{seg[0]:05d}', 'kind': kind, 'goal': GOALS[kind], 'goal_source': 'motion_derived',
                             'window_image_rows': seg, 'sim_time_s': frames[seg[0]][0]})
        pq.write_table(pa.table({
            'episode_index': pa.array(rows['episode_index'], pa.int64()), 'frame_index': pa.array(rows['frame_index'], pa.int64()),
            'task_index': pa.array(rows['task_index'], pa.int64()), 'timestamp': pa.array(rows['timestamp'], pa.float32()),
            'action': pa.array(rows['action'], pa.list_(pa.float32(), 24)),
            'observation.images.front': pa.array(rows['observation.images.front'], pa.struct([('bytes', pa.binary()), ('path', pa.string())])),
        }), folder / 'data' / 'chunk-000' / 'file-000.parquet')
        pq.write_table(pa.Table.from_pylist(episodes), folder / 'meta' / 'episodes' / 'chunk-000' / 'file-000.parquet')
        pq.write_table(pa.table({'task_index': pa.array(range(3), pa.int64()), 'task': tasks}), folder / 'meta' / 'tasks.parquet')
        pq.write_table(pa.table({'episode_index': pa.array(range(len(manifest)), pa.int64()), 'episode_id': [m['episode_id'] for m in manifest]}),
                       folder / 'meta' / 'source_episodes.parquet')
        names = [f'waypoint{k}_{v}' for k in range(8) for v in ('forward_m', 'left_m', 'yaw_rad')]
        (folder / 'meta' / 'info.json').write_text(json.dumps({'codebase_version': 'v3.0', 'fps': 2, 'features': {
            'observation.images.front': {'dtype': 'image', 'shape': [size[1], size[0], 3], 'names': ['height', 'width', 'channel']},
            'action': {'dtype': 'float32', 'shape': [24], 'names': names}}}, indent=1))
        bag = BASE / rec / 'bag' / 'bag_0.db3'
        log[split] = {'recording': rec, 'bag_sha256': hashlib.sha256(bag.read_bytes()).hexdigest(), 'image_size': size, 'rgb_used': len(frames),
                      'keyframes': len(keys), 'episodes': manifest, 'kinds': {k: sum(m['kind'] == k for m in manifest) for k in GOALS}}
        print(split, len(manifest), 'episodes', log[split]['kinds'], size)
    (out / 'provenance.json').write_text(json.dumps(log, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
