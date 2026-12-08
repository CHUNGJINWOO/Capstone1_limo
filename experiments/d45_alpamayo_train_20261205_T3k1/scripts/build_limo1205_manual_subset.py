"""[d45/12-05] 자율주행 성공 구간(build_limo1205_subset) + 저녁 수동(조종기) 주행을 합친 LeRobot v3 subset.

- 수동 영상: field1205_eod/manual*/ 의 /rec/rgb/compressed, 자세: 같은 bag 의 /odometry/filtered(EKF).
- 사람이 조종한 주행을 시연 정답으로 쓴다. 후진이 섞인 에피소드는 제외한다(후진 금지 정책).
- 분할: manual9 의 마지막 4분은 val_manual(학습 제외). 같은 방·같은 날이므로 '환경 독립' 검증이 아니다.
- 한계: EKF 는 참값이 아니고, 명령 문구는 이동 형태에서 만든 약라벨이다. 조종 실수도 정답으로 들어갈 수 있다.

사용: python build_limo1205_manual_subset.py <새 출력 폴더>
"""
import glob
import json
import math
import sys
from pathlib import Path

import build_gazebo_subset as G
import build_limo1205_subset as B

HOLDOUT_S = 240.0
REVERSE_M = 0.05


def has_reverse(episode):
    """정답 waypoint 열 안에서, 직전 자세의 진행 방향 반대로 REVERSE_M 넘게 간 구간이 있으면 후진."""
    for label, _ in episode['rows']:
        pf, pl, pyaw = 0.0, 0.0, 0.0
        for k in range(8):
            f, l, yaw = label[3 * k:3 * k + 3]
            if (f - pf) * math.cos(pyaw) + (l - pl) * math.sin(pyaw) < -REVERSE_M:
                return True
            pf, pl, pyaw = f, l, yaw
    return False


def manual_recordings():
    out = {}
    for db in glob.glob(str(B.FIELD / 'field1205_eod' / 'manual*' / '**' / 'field1205_manual*' / 'bag' / '*.db3'), recursive=True):
        out.setdefault(Path(db).parents[1].name, []).append(db)
    return {k: sorted(v) for k, v in out.items()}


def main(out):
    out = Path(out)
    if out.exists():
        sys.exit('출력 폴더가 이미 있음: 덮어쓰지 않는다')
    times, odo = B.ekf_samples()
    intervals = B.successful_intervals()
    uvc = B.uvc_frames()

    def read_uvc(f):
        with open(f[2], 'rb') as handle:
            handle.seek(f[3])
            return handle.read(f[4])

    val_frames = [f for f in uvc if f[1] == B.VAL_RECORDING]
    lo, hi = val_frames[0][0], val_frames[-1][0]
    val_iv = [i for i in intervals if lo <= i[0] <= hi]
    train_iv = [i for i in intervals if i not in val_iv]
    jobs = [('train_uvc', [f for f in uvc if f[1] != B.VAL_RECORDING], train_iv, read_uvc),
            ('train_rgbd', B.rgbd_frames(), train_iv, lambda f: f[2]),
            ('val_uvc', val_frames, val_iv, read_uvc)]

    train_frames, train_manual_iv, hold_frames, hold_iv = [], [], [], []
    for name, dbs in sorted(manual_recordings().items()):
        frames = []
        for db in dbs:
            frames += [(t, name, blob) for t, blob in map(G.compressed, B.bag_messages(db, '/rec/rgb/compressed'))]
        frames.sort()
        if not frames:
            print(name, '영상 없음(제외)')
            continue
        start, end = frames[0][0], frames[-1][0]
        if name == 'field1205_manual9':
            cut = end - HOLDOUT_S
            train_manual_iv.append((start, cut - 1e-3, name))
            hold_iv.append((cut, end, name + '_hold'))
            train_frames += [f for f in frames if f[0] < cut]
            hold_frames += [f for f in frames if f[0] >= cut]
        else:
            train_manual_iv.append((start, end, name))
            train_frames += frames
    train_frames.sort()
    jobs += [('train_manual', train_frames, sorted(train_manual_iv), lambda f: f[2]),
             ('val_manual', hold_frames, hold_iv, lambda f: f[2])]

    log = {}
    for split, frames, iv, reader in jobs:
        chosen, notes = B.episodes_of(frames, times, odo, iv, reader)
        kept = [e for e in chosen if not has_reverse(e)]
        kinds = {k: sum(e['kind'] == k for e in kept) for k in B.GOALS}
        log[split] = {'episodes': len(kept), 'samples': len(kept) * B.ROWS, 'kinds': kinds, 'dropped_reverse': len(chosen) - len(kept),
                      'intervals': notes, 'episode_ids': [e['episode_id'] for e in kept]}
        if kept:
            B.write(out / split, kept)
        print(split, 'episodes', len(kept), 'reverse_dropped', len(chosen) - len(kept), kinds, flush=True)
    for n in log['train_manual']['intervals']:
        print('   ', n)
    (out / 'provenance.json').write_text(json.dumps(log, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(sys.argv[1])
