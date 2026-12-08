"""[d48] Phase 8: 정지·제자리 회전·곡선 행동을 보충한 LIMO 12-05 데이터(LeRobot v3)를 만든다. 원본은 읽기 전용.

공식 규칙(recipe 9ecef4e README): episode 는 로봇이 '멈춰야 하는 행'에서 끝나고, 그 행의 정답은 전부 0(STOP)이다.
행은 시간 간격이 아니라 0.15 m / 15° 이동 단계다.

묶음
  arrivals_*   goal SUCCEEDED 뒤 EKF·영상 모두 1 s 이상 정지가 확인된 주행. 도착 자세에서 episode 를 끝낸다(마지막 최대 14행).
               명령은 마지막 8행의 순 회전에서 만든 약라벨(…and stop). 목적지 이름은 영상으로 확인할 수 없어 넣지 않는다.
  still_*      실제 정지 중인 영상 1장 = 1행 episode, 정답 0, 명령은 정지 문구. 움직이는 장면에는 정지 정답을 만들지 않는다.
  relaxed_uvc/manual/rgbd  기존 분류기가 '애매함'으로 버린 창(곡선·좌우 되돌림·제자리 회전 포함). 후진 포함 창은 제외.
  *_val        17:32 녹화 도착(검증 전용)과 manual9 마지막 4분(검증 전용)의 정지. 학습에 넣지 않는다.

한계: 한 방·하루 자료, 명령은 이동 형태 약라벨, EKF 는 참값이 아니다. '도착'은 Nav2 성공 통보 + 정지 확인이지 좌표 실측이 아니다.
사용: (d45 env) python build_improved.py <새 출력 폴더>
"""
import bisect
import io
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'd45_alpamayo_train_20261205_T3k1/scripts'))
import build_gazebo_subset as G                 # noqa: E402
import build_limo1205_manual_subset as M        # noqa: E402
import build_limo1205_subset as B               # noqa: E402
from a2e_robotics_rendering.conventions import planar_to_world   # noqa: E402
from a2e_robotics_rendering.labels import waypoints_from_poses   # noqa: E402
from build_tartan_subset import ROWS, WINDOW, classify, keyframes   # noqa: E402

TAIL_ROWS = 14
STOP_TEXT = ('Stop.', 'Stop moving and stay where you are.', 'Do not move.')
RELAXED_CAP = {'relaxed_uvc': 20, 'relaxed_rgbd': 10, 'relaxed_manual': 70}


def turn_deg(yaw, a, b):
    """키프레임 a..b 의 순 회전(누적, 왼쪽 +)."""
    return math.degrees(sum(math.remainder(yaw[i + 1] - yaw[i], 2 * math.pi) for i in range(a, b)))


def label_rows(x, y, yaw, seg, nrows, stop_last, read):
    seg = np.array(seg)
    pos, rot = planar_to_world(x[seg], y[seg], yaw[seg], np.zeros(len(seg)))
    stop = np.zeros(len(seg), bool)
    if stop_last:
        stop[-1] = True
    return [(waypoints_from_poses(pos, rot, stop, r).astype(np.float32).reshape(-1).tolist(), read(seg[r])) for r in range(nrows)]


def posed_frames(frames, stamps, lo, hi, times, odo):
    sel = frames[bisect.bisect_left(stamps, lo):bisect.bisect_right(stamps, hi)]
    return [(f, p) for f in sel for p in [B.pose_at(times, odo, f[0])] if p]


def arrival_episode(name, frames, stamps, t_sent, t_stop, times, odo, read_blob):
    posed = posed_frames(frames, stamps, t_sent, t_stop, times, odo)
    if len(posed) < 8:
        return None, '영상·자세 부족'
    p = np.array([q for _, q in posed])
    x, y, yaw = p[:, 0], p[:, 1], p[:, 2]
    keys = keyframes(x, y, yaw)
    end = len(p) - 1
    if keys[-1] != end:
        k = keys[-1]
        if len(keys) > 1 and math.hypot(x[end] - x[k], y[end] - y[k]) < 0.15 and abs(math.remainder(yaw[end] - yaw[k], 2 * math.pi)) < math.radians(15):
            keys[-1] = end                      # 마지막 키프레임을 실제 정지 자세로 바꾼다
        else:
            keys.append(end)
    keys = keys[-TAIL_ROWS:]
    if len(keys) < 4:
        return None, '키프레임 4개 미만'
    if math.hypot(x[keys[-1]] - x[keys[0]], y[keys[-1]] - y[keys[0]]) < 0.3:
        return None, '이동 0.3 m 미만'
    if (np.hypot(np.diff(x[keys]), np.diff(y[keys])) > 0.6).any():
        return None, '자세 점프'
    tail = turn_deg(yaw[keys], max(0, len(keys) - 8), len(keys) - 1)
    goal = 'Turn left and stop.' if tail > 45 else 'Turn right and stop.' if tail < -45 else 'Walk forward and stop.'
    rows = label_rows(x, y, yaw, keys, len(keys), True, lambda i: read_blob(posed[i][0]))
    ep = {'episode_id': name, 'kind': 'arrival', 'goal': goal, 'rows': rows}
    if M.has_reverse(ep):
        return None, '후진 포함'
    return ep, f'rows {len(rows)} tail_turn {tail:.0f}'


def still_episodes(name, frames, stamps, lo, hi, read_blob, count=3, offset=0):
    sel = frames[bisect.bisect_left(stamps, lo):bisect.bisect_right(stamps, hi)]
    if not sel:
        return []
    pick = sorted({int(round(v)) for v in np.linspace(0, len(sel) - 1, count + 2)[1:-1]})
    return [{'episode_id': f'{name}_still{n}', 'kind': 'still', 'goal': STOP_TEXT[(offset + n) % 3],
             'rows': [([0.0] * 24, read_blob(sel[i]))]} for n, i in enumerate(pick)]


def relaxed_episodes(frames, stamps, intervals, times, odo, read_blob):
    out = []
    for start, end, name in intervals:
        posed = posed_frames(frames, stamps, start, end, times, odo)
        if len(posed) < WINDOW:
            continue
        p = np.array([q for _, q in posed])
        x, y, yaw = p[:, 0], p[:, 1], p[:, 2]
        keys = keyframes(x, y, yaw)
        s = 0
        while s + WINDOW <= len(keys):
            seg = keys[s:s + WINDOW]
            used = seg[:14]
            step = np.hypot(np.diff(x[used]), np.diff(y[used]))
            net = turn_deg(yaw[used], 0, len(used) - 1)
            if classify(x, y, np.zeros(len(x)), yaw, seg) or (step > 0.6).any() or (step.sum() < 0.5 and abs(net) < 60):
                s += 2
                continue
            first_move = math.hypot(x[used[3]] - x[used[0]], y[used[3]] - y[used[0]])
            first_turn = turn_deg(yaw[used], 0, 3)
            side = 'left' if (first_turn if first_move < 0.1 else net) > 0 else 'right'
            disp = math.hypot(x[used[-1]] - x[used[0]], y[used[-1]] - y[used[0]])
            if first_move < 0.1 and abs(first_turn) >= 30:
                kind, goal = 'inplace_first', f'Turn {side}, then walk forward.' if disp >= 0.5 else f'Turn {side} in place.'
            elif abs(net) >= 25:
                kind, goal = 'curve', f'Walk forward and bear {side}.' if disp >= 0.8 else f'Turn to the {side}.'
            else:
                kind, goal = 'weave', 'Walk forward.'
            ep = {'episode_id': f'{name}_{int(seg[0]):05d}_x', 'kind': kind, 'goal': goal,
                  'rows': label_rows(x, y, yaw, seg, ROWS, False, lambda i: read_blob(posed[i][0]))}
            if not M.has_reverse(ep):
                out.append(ep)
                s += ROWS
            else:
                s += 2
    return out


def write(folder, chosen):
    """길이가 다른 episode 를 공식 prepare 가 읽는 LeRobot v3 폴더로 쓴다."""
    (folder / 'meta' / 'episodes' / 'chunk-000').mkdir(parents=True)
    (folder / 'data' / 'chunk-000').mkdir(parents=True)
    tasks = sorted({e['goal'] for e in chosen})
    cols = {k: [] for k in ('episode_index', 'frame_index', 'task_index', 'timestamp', 'action', 'observation.images.front')}
    sizes = set()
    for number, ep in enumerate(chosen):
        for row, (label, blob) in enumerate(ep['rows']):
            sizes.add(Image.open(io.BytesIO(blob)).size)
            cols['episode_index'].append(number); cols['frame_index'].append(row)
            cols['task_index'].append(tasks.index(ep['goal'])); cols['timestamp'].append(row / 2.0)
            cols['action'].append(label)
            cols['observation.images.front'].append({'bytes': blob, 'path': f"{ep['episode_id']}_{row}.jpg"})
    assert len(sizes) == 1, sizes
    size = sizes.pop()
    pq.write_table(pa.table({
        'episode_index': pa.array(cols['episode_index'], pa.int64()), 'frame_index': pa.array(cols['frame_index'], pa.int64()),
        'task_index': pa.array(cols['task_index'], pa.int64()), 'timestamp': pa.array(cols['timestamp'], pa.float32()),
        'action': pa.array(cols['action'], pa.list_(pa.float32(), 24)),
        'observation.images.front': pa.array(cols['observation.images.front'], pa.struct([('bytes', pa.binary()), ('path', pa.string())])),
    }), folder / 'data' / 'chunk-000' / 'file-000.parquet')
    pq.write_table(pa.Table.from_pylist([{'episode_index': i, 'length': len(e['rows']), 'tasks': [e['goal']]} for i, e in enumerate(chosen)]),
                   folder / 'meta' / 'episodes' / 'chunk-000' / 'file-000.parquet')
    pq.write_table(pa.table({'task_index': pa.array(range(len(tasks)), pa.int64()), 'task': tasks}), folder / 'meta' / 'tasks.parquet')
    pq.write_table(pa.table({'episode_index': pa.array(range(len(chosen)), pa.int64()), 'episode_id': [e['episode_id'] for e in chosen]}),
                   folder / 'meta' / 'source_episodes.parquet')
    names = [f'waypoint{k}_{v}' for k in range(8) for v in ('forward_m', 'left_m', 'yaw_rad')]
    (folder / 'meta' / 'info.json').write_text(json.dumps({'codebase_version': 'v3.0', 'fps': 2, 'total_episodes': len(chosen),
        'total_frames': len(cols['frame_index']), 'features': {
            'observation.images.front': {'dtype': 'image', 'shape': [size[1], size[0], 3], 'names': ['height', 'width', 'channel']},
            'action': {'dtype': 'float32', 'shape': [24], 'names': names},
            'timestamp': {'dtype': 'float32', 'shape': [1], 'names': None}}}, indent=1))


def main(out):
    out = Path(out)
    if out.exists():
        sys.exit('출력 폴더가 이미 있음: 덮어쓰지 않는다')
    stops = json.loads((HERE / 'runs/stops.json').read_text())
    times, odo = B.ekf_samples()
    uvc = B.uvc_frames()
    rgbd = B.rgbd_frames()
    ustamp, rstamp = [f[0] for f in uvc], [f[0] for f in rgbd]

    def read_uvc(f):
        with open(f[2], 'rb') as handle:
            handle.seek(f[3])
            return handle.read(f[4])

    def read_rgbd(f):
        return f[2]

    sets = {k: [] for k in ('arrivals_uvc', 'arrivals_rgbd', 'still_uvc', 'still_rgbd', 'still_manual',
                            'arrivals_val', 'still_val', 'relaxed_uvc', 'relaxed_rgbd', 'relaxed_manual', 'still_manual_val')}
    notes = []
    for n, a in enumerate(x for x in stops['arrivals'] if x['still_s'] >= 1.0):
        use_uvc = a['uvc_frames'] >= 5
        if not use_uvc and a['rgbd_frames'] < 3:
            notes.append((a['clock'], '정지 영상 부족'))
            continue
        frames, stamps, read = (uvc, ustamp, read_uvc) if use_uvc else (rgbd, rstamp, read_rgbd)
        name = f"{a['clock'].replace(':', '')}_{a['name']}_arrive"
        ep, why = arrival_episode(name, frames, stamps, a['sent_t'], a['still_from'] + 0.5, times, odo, read)
        val = a['val_recording']
        notes.append((a['clock'], why, 'val' if val else 'train'))
        if ep:
            sets['arrivals_val' if val else 'arrivals_uvc' if use_uvc else 'arrivals_rgbd'].append(ep)
        sets['still_val' if val else 'still_uvc' if use_uvc else 'still_rgbd'] += still_episodes(
            name, frames, stamps, a['still_from'] + 0.5, a['still_to'], read, offset=n)

    manual_all = []
    train_manual_iv, hold_start = [], None
    for name, dbs in sorted(M.manual_recordings().items()):
        frames = []
        for db in dbs:
            frames += [(t, name, blob) for t, blob in map(G.compressed, B.bag_messages(db, '/rec/rgb/compressed'))]
        frames.sort()
        if not frames:
            continue
        start, end = frames[0][0], frames[-1][0]
        if name == 'field1205_manual9':
            hold_start = end - M.HOLDOUT_S
            train_manual_iv.append((start, hold_start - 1e-3, name))
        else:
            train_manual_iv.append((start, end, name))
        for k, s in enumerate(stops['manual_stops'].get(name, {}).get('stops', [])):
            key = 'still_manual_val' if hold_start is not None and name == 'field1205_manual9' and s['from'] >= hold_start else 'still_manual'
            sets[key] += still_episodes(f'{name}_stop{k}', frames, [f[0] for f in frames], s['from'] + 0.5, s['to'], read_rgbd, offset=k)
        manual_all += [f for f in frames if not (name == 'field1205_manual9' and f[0] >= hold_start)]
    manual_all.sort()

    intervals = B.successful_intervals()
    val_uvc = [f for f in uvc if f[1] == B.VAL_RECORDING]
    lo, hi = val_uvc[0][0], val_uvc[-1][0]
    train_iv = [i for i in intervals if not (lo <= i[0] <= hi)]
    relaxed = {'relaxed_uvc': relaxed_episodes([f for f in uvc if f[1] != B.VAL_RECORDING], [f[0] for f in uvc if f[1] != B.VAL_RECORDING],
                                               train_iv, times, odo, read_uvc),
               'relaxed_rgbd': relaxed_episodes(rgbd, rstamp, train_iv, times, odo, read_rgbd),
               'relaxed_manual': relaxed_episodes(manual_all, [f[0] for f in manual_all], sorted(train_manual_iv), times, odo, read_rgbd)}
    found = {k: len(v) for k, v in relaxed.items()}
    for key, eps in relaxed.items():
        cap = RELAXED_CAP[key]
        if len(eps) > cap:
            eps = [eps[int(round(i))] for i in np.linspace(0, len(eps) - 1, cap)]
        sets[key] = eps

    log = {'arrival_notes': notes, 'relaxed_found_before_cap': found}
    for key, eps in sets.items():
        if not eps:
            continue
        write(out / key, eps)
        log[key] = {'episodes': len(eps), 'rows': sum(len(e['rows']) for e in eps), 'kinds': Counter(e['kind'] for e in eps),
                    'goals': Counter(e['goal'] for e in eps), 'episode_ids': [e['episode_id'] for e in eps]}
        print(key, log[key]['episodes'], log[key]['rows'], dict(log[key]['goals']), flush=True)
    (out / 'provenance.json').write_text(json.dumps(log, ensure_ascii=False, indent=1))
    for n in notes:
        print(n)
    print('relaxed found', found)


if __name__ == '__main__':
    main(sys.argv[1])
