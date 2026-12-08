"""[d45/12-05] 12-05 실차 성공 주행(영상 + EKF)에서 LeRobot v3 subset을 만든다(오프라인, 원본 읽기만).

- 사용 구간: field1205_b7/tour.jsonl 에서 goal_sent → goal_done SUCCEEDED 인 시간 구간만. 취소·실패 구간은 정답으로 쓰지 않는다.
- 영상: (1) UVC 발표 녹화 seg*.mjpeg 1280x720(시각 = frames.csv 의 wall_epoch), (2) 19시 압축 RGB-D 기록의 /rec/rgb/compressed 640x400.
- 자세: rosbag 의 /odometry/filtered(EKF). 영상 시각에서 선형 보간하며 앞뒤 표본 간격이 0.2 s 를 넘으면 버린다(외삽 없음).
- 키프레임·분류·라벨 규칙은 d45 의 TartanGround/Gazebo subset 과 같다(0.15 m / 15°, 16 키프레임 구간, 행 6개).
- 분할: 17:32 녹화(field1205_b9_172733)의 성공 구간은 검증 전용(val_uvc). 나머지는 학습.
- 한계: 한 방·하루 자료, 명령 문구는 이동 형태에서 만든 약라벨(motion_derived), EKF 는 참값이 아니다.
  UVC 1280x720 과 RGB-D 640x400 은 화각이 같은지 확인하지 않았다. 정지 라벨은 만들지 않는다(d45 규칙 그대로).

사용: python build_limo1205_subset.py <새 출력 폴더>
"""
import bisect
import csv
import glob
import io
import json
import math
import sqlite3
import sys
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from a2e_robotics_rendering.conventions import planar_to_world
from a2e_robotics_rendering.labels import waypoints_from_poses
from PIL import Image

import build_gazebo_subset as G
from build_tartan_subset import GOALS, ROWS, WINDOW, classify, keyframes

FIELD = Path(__file__).resolve().parents[3] / 'local_data' / 'field_video'
VAL_RECORDING = 'field1205_b9_172733'


def bag_messages(db, topic):
    # 복사 중이거나 깨진 bag 은 건너뛰고 그 사실을 출력한다(조용히 빠지지 않게).
    try:
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
        row = c.execute('select id from topics where name=?', (topic,)).fetchone()
        return [d for (d,) in c.execute('select data from messages where topic_id=?', (row[0],))] if row else []
    except sqlite3.DatabaseError as error:
        print('bag 읽기 실패(제외):', db, error)
        return []


def successful_intervals():
    rows = [json.loads(line) for line in open(FIELD / 'field1205_b7' / 'tour.jsonl', encoding='utf-8')]
    sent, out = None, []
    for r in rows:
        if r['event'] == 'goal_sent':
            sent = r
        elif r['event'] == 'goal_done' and sent:
            if r['status'] == 'SUCCEEDED':
                out.append((sent['t'], r['t'], f"{sent['clock'].replace(':', '')}_{sent.get('name')}"))
            sent = None
    return out


def ekf_samples():
    seen = {}
    for db in sorted(glob.glob(str(FIELD / 'field1205_*' / '**' / '*.db3'), recursive=True)):
        if 'bag' not in db:
            continue
        for d in bag_messages(db, '/odometry/filtered'):
            t, pose = G.odometry(d)
            seen[round(t, 4)] = (t, pose)          # 같은 bag 의 사본이 여러 곳에 있어도 한 번만
    out = sorted(seen.values())
    return [t for t, _ in out], out


def uvc_frames():
    """(시각, 녹화 이름, 파일, offset, 길이). 같은 조각의 사본이 여럿이면 가장 큰 것 하나."""
    best = {}
    for index in glob.glob(str(FIELD / 'field1205_*' / '**' / 'seg*.frames.csv'), recursive=True):
        path = Path(index)
        data = path.with_name(path.name.replace('.frames.csv', '.mjpeg'))
        if not data.exists():
            continue
        key = (path.parent.name, path.name)
        if key not in best or data.stat().st_size > best[key][1].stat().st_size:
            best[key] = (path, data)
    frames = []
    for (recording, _), (index, data) in best.items():
        size = data.stat().st_size
        for r in csv.DictReader(open(index, encoding='utf-8')):
            if r.get('bytes') and int(r['offset']) + int(r['bytes']) <= size:
                frames.append((float(r['wall_epoch']), recording, data, int(r['offset']), int(r['bytes'])))
    return sorted(frames)


def rgbd_frames():
    frames = []
    for db in sorted(glob.glob(str(FIELD / 'field1205_b10' / 'rtab' / 'field1205_rtab_west2' / 'bag' / '*.db3'))):
        frames += [G.compressed(d) for d in bag_messages(db, '/rec/rgb/compressed')]
    return [(t, 'field1205_rtab_west2', blob) for t, blob in sorted(frames)]


def pose_at(times, odo, t):
    i = bisect.bisect_right(times, t)
    if i == 0 or i == len(times) or times[i] - times[i - 1] > 0.2:
        return None
    a, b = odo[i - 1][1], odo[i][1]
    w = (t - times[i - 1]) / (times[i] - times[i - 1])
    ya, yb = (math.atan2(2 * (p[6] * p[5] + p[3] * p[4]), 1 - 2 * (p[4] ** 2 + p[5] ** 2)) for p in (a, b))
    return a[0] + w * (b[0] - a[0]), a[1] + w * (b[1] - a[1]), ya + w * math.remainder(yb - ya, 2 * math.pi)


def episodes_of(frames, times, odo, intervals, read_blob):
    """성공 구간 하나 안에서만 키프레임 창을 만든다(구간을 넘는 정답은 없다)."""
    stamps = [f[0] for f in frames]
    chosen, notes = [], []
    for start, end, name in intervals:
        sel = frames[bisect.bisect_left(stamps, start):bisect.bisect_right(stamps, end)]
        posed = [(f, p) for f in sel for p in [pose_at(times, odo, f[0])] if p]
        note = {'interval': name, 'frames': len(sel), 'posed': len(posed), 'episodes': 0}
        notes.append(note)
        if len(posed) < WINDOW:
            continue
        p = np.array([q for _, q in posed])
        x, y, yaw = p[:, 0], p[:, 1], p[:, 2]
        keys = keyframes(x, y, yaw)
        note['keyframes'] = len(keys)
        s = 0
        while s + WINDOW <= len(keys):
            kind = classify(x, y, np.zeros(len(x)), yaw, keys[s:s + WINDOW])
            if kind:
                seg = np.array(keys[s:s + WINDOW])
                pos, rot = planar_to_world(x[seg], y[seg], yaw[seg], np.zeros(len(seg)))
                rows = [(waypoints_from_poses(pos, rot, np.zeros(len(seg), bool), r).astype(np.float32).reshape(-1).tolist(),
                         read_blob(posed[seg[r]][0])) for r in range(ROWS)]
                chosen.append({'episode_id': f'{name}_{int(seg[0]):05d}', 'kind': kind, 'rows': rows})
                note['episodes'] += 1
                s += ROWS
            else:
                s += 2
    return chosen, notes


def write(folder, chosen):
    (folder / 'meta' / 'episodes' / 'chunk-000').mkdir(parents=True)
    (folder / 'data' / 'chunk-000').mkdir(parents=True)
    tasks = list(GOALS.values())
    cols = {k: [] for k in ('episode_index', 'frame_index', 'task_index', 'timestamp', 'action', 'observation.images.front')}
    size = None
    for number, ep in enumerate(chosen):
        for row, (label, blob) in enumerate(ep['rows']):
            size = Image.open(io.BytesIO(blob)).size
            cols['episode_index'].append(number); cols['frame_index'].append(row)
            cols['task_index'].append(tasks.index(GOALS[ep['kind']])); cols['timestamp'].append(row / 2.0)
            cols['action'].append(label)
            cols['observation.images.front'].append({'bytes': blob, 'path': f"{ep['episode_id']}_{row}.jpg"})
    pq.write_table(pa.table({
        'episode_index': pa.array(cols['episode_index'], pa.int64()), 'frame_index': pa.array(cols['frame_index'], pa.int64()),
        'task_index': pa.array(cols['task_index'], pa.int64()), 'timestamp': pa.array(cols['timestamp'], pa.float32()),
        'action': pa.array(cols['action'], pa.list_(pa.float32(), 24)),
        'observation.images.front': pa.array(cols['observation.images.front'], pa.struct([('bytes', pa.binary()), ('path', pa.string())])),
    }), folder / 'data' / 'chunk-000' / 'file-000.parquet')
    pq.write_table(pa.Table.from_pylist([{'episode_index': i, 'length': ROWS, 'tasks': [GOALS[e['kind']]]} for i, e in enumerate(chosen)]),
                   folder / 'meta' / 'episodes' / 'chunk-000' / 'file-000.parquet')
    pq.write_table(pa.table({'task_index': pa.array(range(3), pa.int64()), 'task': tasks}), folder / 'meta' / 'tasks.parquet')
    pq.write_table(pa.table({'episode_index': pa.array(range(len(chosen)), pa.int64()), 'episode_id': [e['episode_id'] for e in chosen]}),
                   folder / 'meta' / 'source_episodes.parquet')
    names = [f'waypoint{k}_{v}' for k in range(8) for v in ('forward_m', 'left_m', 'yaw_rad')]
    (folder / 'meta' / 'info.json').write_text(json.dumps({'codebase_version': 'v3.0', 'fps': 2, 'features': {
        'observation.images.front': {'dtype': 'image', 'shape': [size[1], size[0], 3], 'names': ['height', 'width', 'channel']},
        'action': {'dtype': 'float32', 'shape': [24], 'names': names}}}, indent=1))


def main(out):
    out = Path(out)
    if out.exists():
        sys.exit('출력 폴더가 이미 있음: 덮어쓰지 않는다')
    intervals = successful_intervals()
    times, odo = ekf_samples()
    print('성공 구간', len(intervals), 'EKF 표본', len(times))
    uvc = uvc_frames()

    def read_uvc(f):
        with open(f[2], 'rb') as handle:
            handle.seek(f[3])
            return handle.read(f[4])

    val_frames = [f for f in uvc if f[1] == VAL_RECORDING]
    train_frames = [f for f in uvc if f[1] != VAL_RECORDING]
    # 검증 녹화 시간과 겹치는 구간은 학습에서 완전히 뺀다.
    lo, hi = val_frames[0][0], val_frames[-1][0]
    val_iv = [i for i in intervals if lo <= i[0] <= hi]
    train_iv = [i for i in intervals if i not in val_iv]
    log = {}
    for split, frames, iv, reader in (('train_uvc', train_frames, train_iv, read_uvc),
                                      ('train_rgbd', rgbd_frames(), train_iv, lambda f: f[2]),
                                      ('val_uvc', val_frames, val_iv, read_uvc)):
        chosen, notes = episodes_of(frames, times, odo, iv, reader)
        kinds = {k: sum(e['kind'] == k for e in chosen) for k in GOALS}
        log[split] = {'episodes': len(chosen), 'samples': len(chosen) * ROWS, 'kinds': kinds, 'intervals': notes,
                      'episode_ids': [e['episode_id'] for e in chosen]}
        if chosen:
            write(out / split, chosen)
        print(split, 'episodes', len(chosen), kinds)
        for n in notes:
            if n['frames']:
                print('   ', n)
    (out / 'provenance.json').write_text(json.dumps(log, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
