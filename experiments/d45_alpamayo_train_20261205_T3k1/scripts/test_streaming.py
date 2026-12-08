"""[d45] 스트리밍 로더 시험: 동치성, 중복·누락, 에피소드 경계, 캐시 상한, 단절·중단·손상, 재개, HF IterableDataset.

로컬 HTTP 서버(127.0.0.1)가 shard를 제공하며 고장을 주입한다(외부 네트워크 사용 없음).
사용: python test_streaming.py <prepared/train> <lerobot/train> <새 작업 폴더> <출력.json>
"""
import hashlib
import io
import json
import shutil
import sys
import threading
from collections import Counter
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from a2e_robotics_rendering.labels import history_frame_indices
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes
from PIL import Image

import streaming as S

FAULTS = {}      # 파일 이름 -> 남은 고장 목록
REQUESTS = []


class Handler(BaseHTTPRequestHandler):
    root = None

    def log_message(self, *args):
        pass

    def do_GET(self):
        name = self.path.lstrip('/')
        data = (self.root / name).read_bytes()
        start = int(self.headers['Range'].split('=')[1].split('-')[0]) if 'Range' in self.headers else 0
        fault = FAULTS.get(name, []).pop(0) if FAULTS.get(name) else None
        REQUESTS.append((name, start, fault))
        if fault == 'unavailable':
            self.send_error(503)
            return
        body = data[start:]
        if fault == 'corrupt':
            body = bytearray(body)
            body[len(body) // 2] ^= 0xFF
            body = bytes(body)
        self.send_response(206 if start else 200)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        if fault == 'cut':                       # 절반만 보내고 연결을 끊는다
            self.wfile.write(body[:len(body) // 2])
            self.close_connection = True
            return
        self.wfile.write(body)


def digest(sample):
    h = hashlib.sha256()
    h.update(sample['goal'].encode())
    h.update(np.asarray(sample['frame_indices']).tobytes())
    h.update(np.asarray(sample['waypoints'], np.float32).tobytes())
    for f in sample['frames']:
        h.update(f.tobytes())
    return h.hexdigest()


def main(prepared, lerobot, work, out):
    work = Path(work)
    work.mkdir(parents=True)
    result = {}
    shards = S.write_shards(prepared, work / 'shards', 3)
    result['shards'] = {'count': len(shards), 'total_bytes': sum(s['bytes'] for s in shards)}
    Handler.root = work / 'shards'
    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    url = f'http://127.0.0.1:{server.server_address[1]}'
    cap = int(max(s['bytes'] for s in shards) * 2.5)

    official = PreparedEpisodes(prepared, last_row_extra_copies=0)
    reference = {}
    for i in range(len(official)):
        e, r = (int(v) for v in official.samples[i])
        reference[f"{official.episodes[e]['episode_id']}_r{r}"] = digest(official[i])

    # 1) 고장 주입 상태로 한 epoch: 동치성·중복·누락·캐시 상한
    names = [s['name'] for s in shards]
    FAULTS.update({names[1]: ['cut'], names[2]: ['unavailable', 'unavailable'], names[3]: ['corrupt']})
    cache = S.ShardCache(url, work / 'cache1', cap)
    stream = S.EpisodeStream(cache, seed=43, window=2)
    seen, mismatch, boundary = [], [], 0
    for sample in stream:
        seen.append(sample['id'])
        if digest(sample) != reference[sample['id']]:
            mismatch.append(sample['id'])
        boundary += sample['frame_indices'] != history_frame_indices(int(sample['id'].rsplit('_r', 1)[1]))
    count = Counter(seen)
    result['epoch0_with_faults'] = {'samples': len(seen), 'reference': len(reference), 'duplicates': sum(v > 1 for v in count.values()),
                                    'missing': len(set(reference) - set(count)), 'mismatch_vs_official': len(mismatch), 'history_rule_violations': boundary,
                                    'cache_cap_bytes': cap, 'cache': cache.stats, 'faults_left': {k: v for k, v in FAULTS.items() if v}}
    # 2) 섞기: epoch마다 순서가 다르고 seed로 재현
    flat = lambda s, e: [i for _, ids in s.order(e) for i in ids]
    result['shuffle'] = {'epoch0_vs_epoch1_differs': flat(stream, 0) != flat(stream, 1), 'matches_emitted': flat(stream, 0) == seen,
                         'same_seed_reproduces': flat(S.EpisodeStream(cache, seed=43, window=2), 1) == flat(stream, 1),
                         'epoch_advanced': stream.state_dict()['epoch']}
    # 3) 중간 checkpoint에서 재개
    cache2 = S.ShardCache(url, work / 'cache2', cap)
    first = S.EpisodeStream(cache2, seed=43, window=2)
    head = []
    for sample in first:
        head.append(sample['id'])
        if len(head) == 77:
            break
    state = json.loads(json.dumps(first.state_dict()))
    resumed = S.EpisodeStream(S.ShardCache(url, work / 'cache3', cap), seed=43, window=2)
    resumed.load_state_dict(state)
    tail = [s['id'] for s in resumed]
    result['resume'] = {'stopped_at': 77, 'resumed_count': len(tail), 'equals_uninterrupted': head + tail == seen}
    try:
        S.EpisodeStream(cache2, seed=44, window=2).load_state_dict(state)
        result['resume']['rejects_other_seed'] = False
    except ValueError:
        result['resume']['rejects_other_seed'] = True
    # 4) 다운로드 중단 후 재시작: .part를 남긴 채 실패 -> 새 프로세스가 이어 받음
    FAULTS[names[0]] = ['cut']
    broken = S.ShardCache(url, work / 'cache4', cap, retries=1)
    try:
        broken.get(shards[0])
        interrupted = False
    except OSError:
        interrupted = True
    partial = (work / 'cache4' / names[0]).with_suffix('.part').stat().st_size
    again = S.ShardCache(url, work / 'cache4', cap)
    path = again.get(shards[0])
    result['interrupted_download'] = {'first_attempt_failed': interrupted, 'partial_bytes': partial, 'total_bytes': shards[0]['bytes'],
                                      'second_downloaded': again.stats['downloaded_bytes'], 'resumed': again.stats['resumed'],
                                      'sha_ok': S.sha256_file(path) == shards[0]['sha256']}
    # 5) 계속 손상된 원본·서버 중단은 실패해야 한다
    FAULTS[names[0]] = ['corrupt'] * 10
    try:
        S.ShardCache(url, work / 'cache5', cap, retries=3, backoff=0.05).get(shards[0])
        result['persistent_corruption_rejected'] = False
    except OSError as error:
        result['persistent_corruption_rejected'] = True
        result['persistent_corruption_message'] = str(error)[:160]
    FAULTS.clear()
    # 캐시 안에서 파일이 변조된 경우
    tampered = S.ShardCache(url, work / 'cache1', cap)
    victim = next((work / 'cache1').glob('*.tar'))
    raw = bytearray(victim.read_bytes())
    raw[1000] ^= 1
    victim.write_bytes(bytes(raw))
    meta = next(s for s in shards if s['name'] == victim.name)
    tampered.get(meta)
    result['tampered_cache_refetched'] = tampered.stats['corrupt'] == 1 and S.sha256_file(victim) == meta['sha256']
    server.shutdown()
    server.server_close()
    try:
        S.ShardCache(url, work / 'cache6', cap, retries=2, backoff=0.05, timeout=2).get(shards[0])
        result['server_down_fails_bounded'] = False
    except OSError:
        result['server_down_fails_bounded'] = True
    # 6) HF datasets IterableDataset(로컬 parquet, streaming=True): 에피소드 경계를 지키며 같은 정답·영상이 나오는가
    from datasets import load_dataset
    table = load_dataset('parquet', data_files=str(Path(lerobot) / 'data/chunk-000/file-000.parquet'), split='train', streaming=True)
    ids = {int(e): n for e, n in zip(*[__import__('pyarrow.parquet', fromlist=['x']).read_table(Path(lerobot) / 'meta/source_episodes.parquet')[c].to_pylist()
                                       for c in ('episode_index', 'episode_id')])}
    buffer, current, checked, bad = {}, None, 0, 0
    for row in table:
        if row['episode_index'] != current:
            current, buffer = row['episode_index'], {}
        image = row['observation.images.front']
        buffer[row['frame_index']] = np.array((image if isinstance(image, Image.Image) else Image.open(io.BytesIO(image['bytes']))).convert('RGB'))
        sid = f"{ids[current]}_r{row['frame_index']}"
        e = next(k for k, v in enumerate(official.episodes) if v['episode_id'] == ids[current])
        index = history_frame_indices(row['frame_index'])
        sample = {'goal': official.episodes[e]['goal'], 'frame_indices': index, 'frames': [buffer[i] for i in index],
                  'waypoints': np.array(row['action'], np.float32).reshape(8, 3)}
        checked += 1
        bad += digest(sample) != reference[sid]
    result['hf_iterable'] = {'checked': checked, 'mismatch_vs_official': bad, 'note': '명령 문구는 tasks.parquet에서 따로 조인해야 함(여기서는 공식 prepared 값 사용)'}
    Path(out).write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:5])
