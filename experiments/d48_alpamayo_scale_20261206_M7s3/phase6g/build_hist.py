"""[d48/6g] 이력 선택 간격 비교용 추론 작업 목록을 원본 녹화에서 다시 만든다(CPU, 원본 읽기만). PLAN_HIST.md §2.

원리
  - 모델이 받는 것은 '고른 과거 영상 몇 장 + 현재 영상 + 문장'이다. 간격은 모델의 설정이 아니라 우리가 과거 영상을
    고를 때 쓰는 규칙이므로, 같은 녹화에서 현재 프레임을 고정하고 과거만 다시 고르면 간격의 영향만 바꿔 볼 수 있다.
  - 역방향 선택: 현재에서 과거로 가며 '직전에 고른 표본'과 s m 이상 또는 15° 이상 달라진 첫 표본을 고른다.
    현재 프레임이 항상 고정되고 두 간격이 똑같은 규칙을 쓴다.
  - frame_indices 는 공식 history_frame_indices(현재 번호) 그대로이며 B15/B25 에서 같은 값이다.
좌표: EKF 자세 (x, y, yaw), odom 좌표계. 거리·yaw 차이만 쓰므로 좌표 원점은 결과에 영향이 없다.
사용: (d45 env) python build_hist.py
"""
import bisect
import hashlib
import io
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
D45 = ROOT / 'experiments/d45_alpamayo_train_20261205_T3k1/scripts'
sys.path.insert(0, str(D45))
sys.path.insert(0, str(ROOT / 'experiments/d44_alpamayo_20261205_A7r1/runs/shadow_b9_1732'))
import build_gazebo_subset as G                    # noqa: E402
import build_limo1205_manual_subset as Man         # noqa: E402
import build_limo1205_subset as B                  # noqa: E402
from alpamayo2_edge_robotics.prompt import history_frame_indices      # noqa: E402
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes       # noqa: E402
from build_tartan_subset import keyframes          # noqa: E402

BIG = ROOT / 'local_data/d48_alpamayo_scale_M7s3/phase6g'
PREPARED = ROOT / 'local_data/d45_alpamayo_T3k1/limo1205_v2/prepared'
TURN = math.radians(15)


def apart(a, b, step_m):
    """두 자세 (x, y, yaw) 가 '한 단계' 이상 떨어졌는가."""
    return math.hypot(a[0] - b[0], a[1] - b[1]) >= step_m or abs(math.remainder(a[2] - b[2], 2 * math.pi)) >= TURN


def backward(poses, current, count, step_m, low=0):
    """poses[current] 에서 과거로 count 단계를 골라 [오래된 것 … 현재] 번호 목록을 준다. 모자라면 None."""
    picked = [current]
    j = current - 1
    while len(picked) <= count and j >= low:
        if apart(poses[j], poses[picked[-1]], step_m):
            picked.append(j)
        j -= 1
    return picked[::-1] if len(picked) == count + 1 else None


class Store:
    """원본 JPEG 바이트를 내용 해시 이름으로 한 번만 저장한다."""

    def __init__(self, folder):
        self.folder = folder
        folder.mkdir()

    def put(self, blob):
        path = self.folder / (hashlib.sha256(blob).hexdigest()[:24] + '.jpg')
        if not path.exists():
            path.write_bytes(blob)
        return str(path)


def history_info(times, poses):
    """선택한 이력의 연속 두 장 사이 이동/회전/시간. 정지·제자리 회전이 어떻게 들어가는지 보는 자료."""
    out = []
    for i in range(1, len(times)):
        out.append({'d_m': round(math.hypot(poses[i][0] - poses[i - 1][0], poses[i][1] - poses[i - 1][1]), 4),
                    'dyaw_deg': round(math.degrees(math.remainder(poses[i][2] - poses[i - 1][2], 2 * math.pi)), 2),
                    'dt_s': round(times[i] - times[i - 1], 3)})
    return out


# ---------------------------------------------------------------- 정답 있는 집합
def gt_sources():
    """split -> {interval 이름: (posed 프레임 목록 [(frame, pose)], 바이트 읽기)}. d45 builder 와 같은 입력."""
    times, odo = B.ekf_samples()
    intervals = B.successful_intervals()
    uvc = B.uvc_frames()

    def read_uvc(f):
        with open(f[2], 'rb') as handle:
            handle.seek(f[3])
            return handle.read(f[4])

    val = [f for f in uvc if f[1] == B.VAL_RECORDING]
    val_iv = [i for i in intervals if val[0][0] <= i[0] <= val[-1][0]]
    manual = []
    for db in Man.manual_recordings()['field1205_manual9']:
        manual += [(t, 'field1205_manual9', blob) for t, blob in map(G.compressed, B.bag_messages(db, '/rec/rgb/compressed'))]
    manual.sort()
    end = manual[-1][0]
    cut = end - Man.HOLDOUT_S
    plan = {'val_uvc': (val, val_iv, read_uvc),
            'val_manual': ([f for f in manual if f[0] >= cut], [(cut, end, 'field1205_manual9_hold')], lambda f: f[2])}
    out = {}
    for split, (frames, iv, reader) in plan.items():
        stamps = [f[0] for f in frames]
        out[split] = {}
        for start, stop, name in iv:
            sel = frames[bisect.bisect_left(stamps, start):bisect.bisect_right(stamps, stop)]
            posed = [(f, p) for f in sel for p in [B.pose_at(times, odo, f[0])] if p]
            out[split][name] = (posed, reader)
    return out


def build_gt(store, jobs, report):
    for split, intervals in gt_sources().items():
        ds = PreparedEpisodes(PREPARED / split, last_row_extra_copies=0)
        keys_of = {}
        count = {'rows': len(ds), 'single_frame_rows': 0, 'unfillable_rows': [], 'used_rows': 0, 'reconstructed_frames_checked': 0}
        for i in range(len(ds)):
            episode, row = (int(v) for v in ds.samples[i])
            sample = ds[i]
            eid = ds.episodes[episode]['episode_id']
            name, seg0 = eid.rsplit('_', 1)
            posed, reader = intervals[name]
            poses = [p for _, p in posed]
            if name not in keys_of:
                xyz = np.array(poses)
                keys_of[name] = keyframes(xyz[:, 0], xyz[:, 1], xyz[:, 2])
            keys = keys_of[name]
            s = keys.index(int(seg0))
            original = [keys[s + k] for k in sample['frame_indices']]
            for n, frame in zip(original, sample['frames']):          # G0: 원본 녹화에서 같은 영상이 나오는가
                again = np.asarray(Image.open(io.BytesIO(reader(posed[n][0]))).convert('RGB'))
                if not np.array_equal(again, np.asarray(frame)):
                    raise SystemExit(f'G0 실패 {split} {eid} r{row} frame {n}')
                count['reconstructed_frames_checked'] += 1
            if row == 0:
                count['single_frame_rows'] += 1
                continue
            current = keys[s + row]
            if sample['frame_indices'] != history_frame_indices(row):
                raise SystemExit('frame_indices 규칙 불일치')
            arms = {'A0': original}
            for arm, step in (('B15', 0.15), ('B25', 0.25)):
                steps = backward(poses, current, row, step)
                arms[arm] = None if steps is None else [steps[k] for k in sample['frame_indices']]
            sid = f'{eid}_r{row}'
            if arms['B15'] is None or arms['B25'] is None:
                count['unfillable_rows'].append({'id': sid, 'B15': arms['B15'] is not None, 'B25': arms['B25'] is not None})
                continue
            count['used_rows'] += 1
            for arm, chosen in arms.items():
                assert chosen[-1] == current
                jobs.append({'id': f'{split}|{sid}|{arm}', 'set': split, 'base': sid, 'arm': arm, 'goal': sample['goal'],
                             'frames': [store.put(reader(posed[n][0])) for n in chosen], 'frame_indices': sample['frame_indices'],
                             'seeds': [0, 1, 2],
                             'meta': {'episode': eid, 'row': row, 't_current': posed[current][0][0],
                                      'history': history_info([posed[n][0][0] for n in chosen], [poses[n] for n in chosen])}})
        report[split] = count
        print(split, {k: (len(v) if isinstance(v, list) else v) for k, v in count.items()}, flush=True)


# ---------------------------------------------------------------- 장면 집합(17:32, 정답 없음)
def forward(ekf, t0, t1, step_m):
    """d44 make_jobs.steps 와 같은 규칙(간격만 인자). 반환: EKF 행 번호 목록, 첫 항목은 창 첫 표본."""
    inside = [k for k, r in enumerate(ekf) if t0 <= r[0] <= t1]
    out = [inside[0]]
    for k in inside:
        if apart(ekf[k][1:4], ekf[out[-1]][1:4], step_m):
            out.append(k)
    return out, inside[0]


def build_scenes(store, jobs, report):
    import shadow_demo as S                       # d44 shadow 의 녹화 경로·시간창 설정을 그대로 쓴다
    import make_jobs as M
    C = S.C
    ekf = json.loads((C.BIG / 'bag_extract.json').read_text())['ekf']
    rows = C.index()
    stamps = [r[0] for r in ekf]
    base_jobs = {j['id']: j for j in json.loads((C.BIG / 'jobs.json').read_text())['jobs']}
    nl = json.loads((ROOT / 'local_data/d47_path_eval_E5q2/jobs_nl.json').read_text())['jobs']
    cache = {}
    count = {'jobs_in': len(nl), 'single_frame_scenes': [], 'unfillable_scenes': [], 'scenes': {}}

    def frame(k_time):
        i, data, _ = C.good_before(rows, k_time)
        return data, rows[i][0]

    for job in nl:
        scene = job['meta']['scene']
        if scene not in cache:
            base = base_jobs[job['meta']['base_job']]
            w, n = (int(v) for v in (base['meta']['scene'][1:], base['meta']['step']))
            a, b = C.T0 + w * C.WINDOW_S, min(C.T1, C.T0 + (w + 1) * C.WINDOW_S)
            events = M.steps(ekf, a, b)
            idx = base['frame_indices']
            files = [frame(events[k][0]) for k in idx]
            for (data, _), path in zip(files, base['frames']):       # G0
                if data != Path(path).read_bytes() or data != Path(job['frames'][base['frames'].index(path)]).read_bytes():
                    raise SystemExit(f'G0 실패 장면 {scene}')
            mine, _ = forward(ekf, a, b, 0.25)
            if [ekf[k][0] for k in mine][1:] != [e[0] for e in events][1:] or len(mine) != len(events):
                raise SystemExit(f'forward(0.25) 가 d44 steps 와 다름 {scene}')
            t_now = events[n][0]
            current = bisect.bisect_left(stamps, t_now)
            current_data = files[-1][0]
            arms = {}
            if n == 0:
                count['single_frame_scenes'].append(scene)
            else:
                f25 = {'frames': [d for d, _ in files], 'indices': idx, 'ekf': [mine[k] for k in idx], 'steps': n}
                arms['F25'] = f25
                for arm, step in (('B15', 0.15), ('B25', 0.25)):
                    steps = backward([r[1:4] for r in ekf], current, n, step)
                    if steps is not None and ekf[steps[0]][0] < rows[0][0]:
                        steps = None
                    if steps is not None:
                        chosen = [steps[k] for k in idx]
                        data = [frame(ekf[k][0])[0] for k in chosen[:-1]] + [current_data]
                        arms[arm] = {'frames': data, 'indices': idx, 'ekf': chosen, 'steps': n}
                if 'B15' not in arms or 'B25' not in arms:
                    count['unfillable_scenes'].append({'scene': scene, 'B15': 'B15' in arms, 'B25': 'B25' in arms, 'steps': n})
                    arms = {'F25': f25}
                ev15, _ = forward(ekf, a, t_now, 0.15)
                if ev15[-1] != current:
                    ev15.append(current)                          # 현재 프레임은 항상 마지막 단계(PLAN §2)
                m = len(ev15) - 1
                idx15 = history_frame_indices(m)
                chosen = [ev15[k] for k in idx15]
                data = [frame(ekf[k][0] if k != ev15[0] else a)[0] for k in chosen[:-1]] + [current_data]
                arms['W15'] = {'frames': data, 'indices': idx15, 'ekf': chosen, 'steps': m}
            for arm in arms.values():
                arm['paths'] = [store.put(d) for d in arm['frames']]
                arm['history'] = history_info([ekf[k][0] for k in arm['ekf']], [ekf[k][1:4] for k in arm['ekf']])
                assert arm['frames'][-1] == current_data
            cache[scene] = arms
            count['scenes'][scene] = {k: {'steps': v['steps'], 'images': len(v['paths'])} for k, v in arms.items()}
        for arm, v in cache[scene].items():
            jobs.append({'id': f"nl|{job['id']}|{arm}", 'set': 'nl', 'base': job['id'], 'arm': arm, 'goal': job['goal'],
                         'frames': v['paths'], 'frame_indices': v['indices'], 'seeds': job['seeds'],
                         'meta': {**{k: job['meta'][k] for k in ('scene', 'cmd', 'expect', 't_obs')}, 'history': v['history']}})
    report['nl'] = count
    print('nl', count['single_frame_scenes'], count['unfillable_scenes'], count['scenes'], flush=True)


def main():
    BIG.mkdir(parents=True)                     # 있으면 실패: 덮어쓰지 않는다
    store = Store(BIG / 'frames')
    jobs, report = [], {}
    build_gt(store, jobs, report)
    build_scenes(store, jobs, report)
    with open(BIG / 'jobs_hist.json', 'x') as f:
        json.dump({'jobs': jobs}, f, ensure_ascii=False)
    with open(HERE / 'runs/build_report.json', 'x') as f:
        json.dump(report, f, ensure_ascii=False, indent=1)
    from collections import Counter
    print(len(jobs), 'jobs', Counter((j['set'], j['arm']) for j in jobs))


main()
