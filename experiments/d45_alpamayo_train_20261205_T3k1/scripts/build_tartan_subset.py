"""[d45] TartanGround(차동구동 합성 로봇, CC BY 4.0)에서 소형 LeRobot v3 subset을 만든다.

원리
  1. 궤적의 자세 파일(pose_lcam_front.txt)만 먼저 받는다(수 MB).
  2. 공식 G1 규칙처럼 '직전 키프레임에서 0.15 m 이동 또는 15° 회전'할 때마다 키프레임을 고른다.
     즉 한 행(row)의 간격은 시간이 아니라 이동 단계다(indoor embodiment: action_interval=0).
  3. 키프레임 16개짜리 겹치지 않는 구간 중 직진/좌회전/우회전이 뚜렷한 것만 에피소드로 뽑는다.
     에피소드의 행은 앞 6개이고, 행 i의 정답은 키프레임 i+1..i+8의 자세다(i+8 <= 13).
     따라서 모든 정답이 분류에 쓴 구간 안에 있고, 가짜 정지(끝점 반복)가 생기지 않는다.
  4. 영상은 ZIP 전체(1.6 GB)를 받지 않고, 필요한 PNG 멤버만 HTTP Range로 받는다.

좌표계
  TartanGround 자세는 NED(x 전방, y 오른쪽, z 아래) 세계 좌표 + 쿼터니언(xyzw)이다.
  평면(z 위) 좌표로는 x = x_ned, y = -y_ned, yaw = -yaw_ned(위에서 볼 때 반시계 양수)이다.
  정답은 공식 helper(planar_to_world -> waypoints_from_poses)로 계산한다:
  [전방 m, 왼쪽 m, yaw rad(왼쪽 양수)], 모두 '현재 행의 몸체 좌표' 기준.

명령(task)
  데이터셋에는 자연어가 없다. 구간 전체 yaw 변화로 만든 'motion_derived 약라벨'이다.
  명령이 미래 방향을 이미 담고 있으므로, 이 자료의 평가는 '명령 추종'일 뿐 목적지 이해가 아니다.

한계: 카메라 높이·화각(90°, 640x640)·합성 영상이 LIMO와 다르다.

사용: python build_tartan_subset.py <출력 폴더>
"""
import hashlib
import io
import json
import math
import pickle
import sys
import time
from concurrent.futures import ThreadPoolExecutor
import zipfile
import zlib
from pathlib import Path

import httpx
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from a2e_robotics_rendering.conventions import planar_to_world
from a2e_robotics_rendering.labels import waypoints_from_poses
from huggingface_hub import HfApi, HfFileSystem, hf_hub_download

REPO = 'theairlabcmu/TartanGround'
REV = '388faf9c800568cfc6828fa47e063f8369397eb3'
LICENSE = 'CC BY 4.0 (Hugging Face dataset card)'
KEY_DIST_M, KEY_YAW = 0.15, math.radians(15)
WINDOW, ROWS = 16, 6          # 구간 키프레임 수, 에피소드 행 수
LAST_USED = ROWS - 1 + 8      # 마지막 행의 마지막 정답이 가리키는 키프레임(=13)
MAX_DZ_M = 0.15               # 계단·경사 구간 제외
GOALS = {'straight': 'Go straight ahead', 'left': 'Turn left', 'right': 'Turn right'}
# split -> [(환경, 궤적)], 클래스별 에피소드 수. 학습 환경과 평가 환경은 겹치지 않는다.
SPLITS = {
    'train': ([('Hospital', 'P1000'), ('Hospital', 'P1001'), ('OldScandinavia', 'P1000'), ('OldScandinavia', 'P1001')], 12),
    'val': ([('Supermarket', 'P1000')], 3),
    'test': ([('Supermarket', 'P1001')], 4),
}
BUDGET_BYTES = 2 * 1024**3    # 이 스크립트의 다운로드 상한


_CLIENT = httpx.Client(follow_redirects=True, timeout=60, limits=httpx.Limits(max_connections=16))
_SIGNED = {}     # resolve URL -> 서명된 CDN URL(만료되면 다시 해석)


def http_range(url, start, end):
    """[start, end] 바이트를 받는다. 서버가 Range를 무시하고 전체를 보내면 즉시 실패시킨다."""
    for target in ([_SIGNED[url]] if url in _SIGNED else []) + [url]:
        with _CLIENT.stream('GET', target, headers={'Range': f'bytes={start}-{end}'}) as r:
            if r.status_code == 206:
                _SIGNED[url] = str(r.url)
                return r.read()
            if target == url:
                raise OSError(f'Range 요청 실패: HTTP {r.status_code}')
        _SIGNED.pop(url, None)


def fetch_member(remote, info, cache):
    """ZIP 멤버 하나만 Range 요청으로 받아 CRC를 확인하고 캐시에 원자적으로 저장한다(중단 후 재개 가능).
    반환: (내용, 이번에 네트워크로 받은 바이트 수)."""
    path = cache / info.filename.replace('/', '__')
    if path.is_file():
        blob = path.read_bytes()
        if len(blob) == info.file_size and zlib.crc32(blob) == info.CRC:
            return blob, 0
    for attempt in range(4):                       # 네트워크 단절은 제한 횟수만 재시도
        try:
            # ZIP local header(30바이트 + 이름 + extra)와 멤버 데이터를 한 번의 Range 요청으로 받는다.
            end = info.header_offset + 30 + len(info.filename) + 256 + info.compress_size
            raw = http_range(remote, info.header_offset, end)
            skip = 30 + int.from_bytes(raw[26:28], 'little') + int.from_bytes(raw[28:30], 'little')
            blob, got = raw[skip:skip + info.compress_size], len(raw)
            if info.compress_type == zipfile.ZIP_DEFLATED:
                blob = zlib.decompress(blob, -15)
            if zlib.crc32(blob) != info.CRC or len(blob) != info.file_size:
                raise OSError(f'CRC/크기 불일치: {info.filename}')
            tmp = path.with_suffix('.part')
            tmp.write_bytes(blob)
            tmp.rename(path)
            return blob, got
        except Exception as error:
            if attempt == 3:
                raise
            print('재시도', info.filename, type(error).__name__, flush=True)
            time.sleep(5 * (attempt + 1))


def planar_poses(txt):
    d = np.loadtxt(io.BytesIO(txt))
    qx, qy, qz, qw = d[:, 3], d[:, 4], d[:, 5], d[:, 6]
    yaw_ned = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return d[:, 0], -d[:, 1], -d[:, 2], -yaw_ned


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def keyframes(x, y, yaw):
    keys = [0]
    for i in range(1, len(x)):
        k = keys[-1]
        if math.hypot(x[i] - x[k], y[i] - y[k]) >= KEY_DIST_M or abs(wrap(yaw[i] - yaw[k])) >= KEY_YAW:
            keys.append(i)
    return keys


def classify(x, y, z, yaw, seg):
    """구간(키프레임 0..LAST_USED)의 이동 형태. 애매하면 None."""
    used = seg[:LAST_USED + 1]
    if np.ptp(z[used]) > MAX_DZ_M:
        return None
    turn = np.array([wrap(yaw[i] - yaw[used[0]]) for i in used])
    step = np.hypot(np.diff(x[used]), np.diff(y[used]))
    if (step > 0.6).any():                      # 자세 점프
        return None
    if np.abs(turn).max() < math.radians(12) and step.sum() > 1.2:
        return 'straight'
    if turn[-1] > math.radians(45) and turn.min() > -math.radians(10):
        return 'left'
    if turn[-1] < -math.radians(45) and turn.max() < math.radians(10):
        return 'right'
    return None


def main(out):
    out = Path(out)
    if out.exists():
        sys.exit('출력 폴더가 이미 있음: 덮어쓰지 않는다')
    raw = out.parent / 'tartanground'
    api, fs = HfApi(), HfFileSystem()
    spent = 0
    log = []
    for split, (trajs, per_class) in SPLITS.items():
        candidates = {name: [] for name in GOALS}
        sources = {}
        for env, traj in trajs:
            base = f'{env}/Data_diff/{traj}'
            meta_path = Path(hf_hub_download(REPO, f'{base}/metadata.zip', repo_type='dataset', revision=REV, local_dir=str(raw)))
            spent += meta_path.stat().st_size
            x, y, z, yaw = planar_poses(zipfile.ZipFile(meta_path).read('pose_lcam_front.txt'))
            keys = keyframes(x, y, yaw)
            sizes = {e.path.rsplit('/', 1)[-1]: e for e in api.list_repo_tree(REPO, base, repo_type='dataset', revision=REV)}
            image = sizes['image_lcam_front.zip']
            remote = f'datasets/{REPO}@{REV}/{base}/image_lcam_front.zip'
            listing = raw / f'central_{env}_{traj}.pkl'     # 중앙 디렉터리는 한 번만 읽는다
            if listing.is_file():
                infos = pickle.loads(listing.read_bytes())
            else:
                with fs.open(remote, 'rb', block_size=2**20) as f:
                    infos = zipfile.ZipFile(f).infolist()
                listing.write_bytes(pickle.dumps(infos))
            print(base, 'members', len(infos), time.strftime('%T'), flush=True)
            members = sorted((i for i in infos if i.filename.endswith('.png')), key=lambda i: i.filename)
            if len(members) != len(x):
                sys.exit(f'{base}: 영상 {len(members)}장과 자세 {len(x)}행이 다름')
            sources[(env, traj)] = dict(x=x, y=y, z=z, yaw=yaw, members=members, url=f'https://huggingface.co/datasets/{REPO}/resolve/{REV}/{base}/image_lcam_front.zip',
                                        zip_size=image.size, zip_sha256=image.lfs.sha256,
                                        metadata_sha256=hashlib.sha256(meta_path.read_bytes()).hexdigest(),
                                        poses=len(x), keyframes=len(keys))
            for s in range(0, len(keys) - WINDOW + 1, WINDOW):
                seg = keys[s:s + WINDOW]
                kind = classify(x, y, z, yaw, seg)
                if kind:
                    candidates[kind].append((env, traj, seg))
        chosen = []
        for kind, items in candidates.items():
            if len(items) < per_class:
                print(f'경고: {split}/{kind} 후보 {len(items)} < {per_class}')
            take = np.linspace(0, len(items) - 1, min(per_class, len(items))).round().astype(int) if items else []
            chosen += [(kind, *items[i]) for i in take]
        # 클래스를 번갈아 배치한다(앞 N개만 prepare 해도 균형이 유지되도록).
        by = {k: [c for c in chosen if c[0] == k] for k in GOALS}
        chosen = [by[k][i] for i in range(per_class) for k in GOALS if i < len(by[k])]

        folder = out / split
        (folder / 'meta' / 'episodes' / 'chunk-000').mkdir(parents=True)
        (folder / 'data' / 'chunk-000').mkdir(parents=True)
        rows = {'episode_index': [], 'frame_index': [], 'task_index': [], 'timestamp': [], 'action': [], 'observation.images.front': []}
        episodes, manifest = [], []
        tasks = list(GOALS.values())
        for number, (kind, env, traj, seg) in enumerate(chosen):
            src = sources[(env, traj)]
            idx = np.array(seg)
            cache = raw / 'members' / f'{env}_{traj}'
            cache.mkdir(parents=True, exist_ok=True)
            with ThreadPoolExecutor(8) as pool:
                fetched = list(pool.map(lambda r: fetch_member(src['url'], src['members'][seg[r]], cache), range(ROWS)))
            spent += sum(g for _, g in fetched)
            if spent > BUDGET_BYTES:
                sys.exit('다운로드 상한 초과')
            pos, rot = planar_to_world(src['x'][idx], src['y'][idx], src['yaw'][idx], np.zeros(len(idx)))
            frames_meta = []
            for row in range(ROWS):
                # stop을 모두 False로 두고 구간 전체(16행)를 넘기므로 끝점 반복이 일어나지 않는다.
                label = waypoints_from_poses(pos, rot, np.zeros(len(idx), bool), row)
                info, blob = src['members'][seg[row]], fetched[row][0]
                rows['episode_index'].append(number); rows['frame_index'].append(row)
                rows['task_index'].append(tasks.index(GOALS[kind])); rows['timestamp'].append(row / 2.0)
                rows['action'].append(label.astype(np.float32).reshape(-1).tolist())
                rows['observation.images.front'].append({'bytes': blob, 'path': f'{env}_{traj}_{seg[row]:06d}.png'})
                frames_meta.append({'pose_row': seg[row], 'member': info.filename, 'sha256': hashlib.sha256(blob).hexdigest()})
            episodes.append({'episode_index': number, 'length': ROWS, 'tasks': [GOALS[kind]]})
            manifest.append({'episode_id': f'{env}_{traj}_{seg[0]:06d}', 'kind': kind, 'goal': GOALS[kind], 'goal_source': 'motion_derived',
                             'env': env, 'trajectory': traj, 'window_pose_rows': seg, 'frames': frames_meta})
            if (number + 1) % 6 == 0:
                print(split, number + 1, '/', len(chosen), f'{spent / 1e6:.0f} MB', flush=True)

        pq.write_table(pa.table({
            'episode_index': pa.array(rows['episode_index'], pa.int64()), 'frame_index': pa.array(rows['frame_index'], pa.int64()),
            'task_index': pa.array(rows['task_index'], pa.int64()), 'timestamp': pa.array(rows['timestamp'], pa.float32()),
            'action': pa.array(rows['action'], pa.list_(pa.float32(), 24)),
            'observation.images.front': pa.array(rows['observation.images.front'], pa.struct([('bytes', pa.binary()), ('path', pa.string())])),
        }), folder / 'data' / 'chunk-000' / 'file-000.parquet')
        pq.write_table(pa.Table.from_pylist(episodes), folder / 'meta' / 'episodes' / 'chunk-000' / 'file-000.parquet')
        pq.write_table(pa.table({'task_index': pa.array(range(len(tasks)), pa.int64()), 'task': tasks}), folder / 'meta' / 'tasks.parquet')
        pq.write_table(pa.table({'episode_index': pa.array(range(len(manifest)), pa.int64()), 'episode_id': [m['episode_id'] for m in manifest]}),
                       folder / 'meta' / 'source_episodes.parquet')
        names = [f'waypoint{k}_{v}' for k in range(8) for v in ('forward_m', 'left_m', 'yaw_rad')]
        (folder / 'meta' / 'info.json').write_text(json.dumps({
            'codebase_version': 'v3.0', 'fps': 2, 'total_episodes': len(episodes), 'total_frames': len(rows['frame_index']),
            'features': {'observation.images.front': {'dtype': 'image', 'shape': [640, 640, 3], 'names': ['height', 'width', 'channel']},
                         'action': {'dtype': 'float32', 'shape': [24], 'names': names},
                         'timestamp': {'dtype': 'float32', 'shape': [1], 'names': None}}}, indent=1))
        log.append({'split': split, 'episodes': manifest, 'candidates': {k: len(v) for k, v in candidates.items()},
                    'sources': {f'{e}/{t}': {k: s[k] for k in ('zip_size', 'zip_sha256', 'metadata_sha256', 'poses', 'keyframes')}
                                for (e, t), s in sources.items()}})
        print(split, 'episodes', len(episodes), 'rows', len(rows['frame_index']), log[-1]['candidates'], flush=True)
    (out / 'provenance.json').write_text(json.dumps({
        'repo': REPO, 'revision': REV, 'license': LICENSE, 'created_epoch': time.time(), 'downloaded_bytes_payload': spent,
        'keyframe_rule': {'dist_m': KEY_DIST_M, 'yaw_deg': 15}, 'window': WINDOW, 'rows_per_episode': ROWS, 'splits': log}, indent=1))
    print('payload MB', round(spent / 1e6, 1))


if __name__ == '__main__':
    main(sys.argv[1])
