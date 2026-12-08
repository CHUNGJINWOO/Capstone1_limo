"""[d45] 에피소드 단위 shard + 용량 제한 로컬 캐시 스트리밍 로더(Phase 7).

원칙
  - shard(TAR, WebDataset 형식)는 '완결된 에피소드'만 담는다. 과거 영상 이력은 항상 같은 에피소드 안에서
    공식 history_frame_indices(row)로 고른다. 따라서 최근 8장 FIFO 같은 다른 입력이 생기지 않는다.
  - 반환 표본은 공식 PreparedEpisodes.__getitem__과 같은 dict(goal, frames, frame_indices, waypoints)이다.
    그대로 공식 WaypointCollator에 넣을 수 있다.
  - 네트워크: .part에 받고 Range로 이어 받기 -> SHA-256·크기 확인 -> 원자적 rename. 재시도 횟수는 제한한다.
    손상 파일은 조용히 건너뛰지 않고 실패시킨다.
  - 캐시: 바이트 상한을 넘으면 현재 window 밖의 오래된 shard부터 지운다(이 캐시 폴더 안의 파일만).
  - 섞기와 재개: epoch마다 seed로 shard 순열을 만들고, 연속 W개 shard(window) 안의 표본을 seed로 섞는다.
    순서가 (seed, epoch, 위치)만으로 결정되므로 shuffle buffer를 저장하지 않아도 정확히 재개된다.

자체 구현: 다운로드·검증·캐시·순서. 재사용: webdataset(TAR 해석), 공식 history 규칙.
"""
import hashlib
import io
import json
import tarfile
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import webdataset as wds
from a2e_robotics_rendering.labels import history_frame_indices
from PIL import Image


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def write_shards(prepared, out, episodes_per_shard):
    """공식 prepared 폴더를 에피소드 단위 TAR shard로 바꾼다. 이미지 바이트는 그대로 복사한다."""
    prepared, out = Path(prepared), Path(out)
    out.mkdir(parents=True)
    episodes = [json.loads(x) for x in (prepared / 'episodes.jsonl').read_text().splitlines() if x.strip()]
    waypoints = np.load(prepared / 'waypoints.npy')
    spans = np.load(prepared / 'frame_spans.npy')
    first = np.cumsum([0] + [e['rows'] for e in episodes])
    shards = []
    for s in range(0, len(episodes), episodes_per_shard):
        path = out / f'shard-{s // episodes_per_shard:05d}.tar'
        ids = []
        with tarfile.open(path, 'w') as tar:
            def add(name, data):
                info = tarfile.TarInfo(name)
                info.size = len(data)
                tar.addfile(info, io.BytesIO(data))
            for e in range(s, min(s + episodes_per_shard, len(episodes))):
                entry, key = episodes[e], episodes[e]['episode_id']
                rows = slice(first[e], first[e + 1])
                add(f'{key}.json', json.dumps({'episode_id': key, 'goal': entry['goal'], 'rows': entry['rows']}).encode())
                buffer = io.BytesIO()
                np.save(buffer, waypoints[rows])
                add(f'{key}.waypoints.npy', buffer.getvalue())
                blob = (prepared / 'frames' / f'{key}.jpegs').read_bytes()
                for r, (a, b) in enumerate(spans[rows]):
                    add(f'{key}.f{r:05d}.img', blob[a:b])
                ids += [f'{key}_r{r}' for r in range(entry['rows'])]
        shards.append({'name': path.name, 'bytes': path.stat().st_size, 'sha256': sha256_file(path), 'sample_ids': ids})
    (out / 'manifest.json').write_text(json.dumps({'format': 'd45-episode-shards-1', 'shards': shards}, indent=1))
    return shards


class ShardCache:
    def __init__(self, base_url, folder, cap_bytes, retries=4, timeout=10, backoff=0.2):
        self.base, self.folder, self.cap = base_url.rstrip('/'), Path(folder), cap_bytes
        self.retries, self.timeout, self.backoff = retries, timeout, backoff
        self.folder.mkdir(parents=True, exist_ok=True)
        self.stats = {'downloaded_bytes': 0, 'hits': 0, 'misses': 0, 'retries': 0, 'resumed': 0, 'corrupt': 0, 'evicted': 0, 'max_cache_bytes': 0}
        self.verified = set()

    def manifest(self):
        with urllib.request.urlopen(f'{self.base}/manifest.json', timeout=self.timeout) as r:
            return json.loads(r.read())

    def _used(self):
        return sum(p.stat().st_size for p in self.folder.iterdir() if p.suffix in ('.tar', '.part'))

    def _make_room(self, need, keep):
        files = sorted((p for p in self.folder.glob('*.tar') if p.name not in keep), key=lambda p: p.stat().st_mtime)
        while self._used() + need > self.cap and files:
            files.pop(0).unlink()                 # 재생성 가능한 전용 캐시 파일만 회수
            self.stats['evicted'] += 1
        if self._used() + need > self.cap:
            raise OSError(f'캐시 상한 {self.cap}B로는 window를 담을 수 없음')

    def get(self, shard, keep=()):
        path = self.folder / shard['name']
        if path.is_file():
            if shard['name'] in self.verified or (path.stat().st_size == shard['bytes'] and sha256_file(path) == shard['sha256']):
                self.verified.add(shard['name'])
                self.stats['hits'] += 1
                path.touch()
                return path
            self.stats['corrupt'] += 1
            path.unlink()                         # 캐시 안의 손상본은 다시 받는다
        self.stats['misses'] += 1
        part = path.with_suffix('.part')
        last = None
        for attempt in range(self.retries):
            try:
                have = part.stat().st_size if part.exists() else 0
                if have > shard['bytes']:
                    part.unlink()
                    have = 0
                self._make_room(shard['bytes'] - have, set(keep) | {shard['name']})
                if have < shard['bytes']:
                    request = urllib.request.Request(f"{self.base}/{shard['name']}", headers={'Range': f'bytes={have}-'} if have else {})
                    with urllib.request.urlopen(request, timeout=self.timeout) as r, part.open('ab' if have and r.status == 206 else 'wb') as f:
                        if have and r.status == 206:
                            self.stats['resumed'] += 1
                        while block := r.read(1 << 16):
                            f.write(block)
                            self.stats['downloaded_bytes'] += len(block)
                if part.stat().st_size < shard['bytes']:
                    raise OSError(f"잘린 응답 {part.stat().st_size}/{shard['bytes']}")
                if sha256_file(part) != shard['sha256']:
                    self.stats['corrupt'] += 1
                    part.unlink()
                    raise OSError('SHA-256 불일치(손상)')
                part.rename(path)
                self.verified.add(shard['name'])
                self.stats['max_cache_bytes'] = max(self.stats['max_cache_bytes'], self._used())
                return path
            except (OSError, urllib.error.URLError, ConnectionError) as error:
                last = error
                self.stats['retries'] += 1
                time.sleep(self.backoff * (attempt + 1))
        raise OSError(f"{shard['name']}: {self.retries}회 실패, 마지막 오류: {last}")


class EpisodeStream:
    """state = (epoch, position). position은 그 epoch에서 이미 내보낸 표본 수."""

    def __init__(self, cache, seed=43, window=2):
        self.cache, self.seed, self.window = cache, seed, window
        self.shards = cache.manifest()['shards']
        self.epoch, self.position = 0, 0

    def state_dict(self):
        return {'epoch': self.epoch, 'position': self.position, 'seed': self.seed, 'window': self.window,
                'shards': [s['sha256'] for s in self.shards]}

    def load_state_dict(self, state):
        if (state['seed'], state['window'], state['shards']) != (self.seed, self.window, [s['sha256'] for s in self.shards]):
            raise ValueError('shard 목록·seed·window가 checkpoint와 다름')
        self.epoch, self.position = state['epoch'], state['position']

    def order(self, epoch):
        """epoch의 (window의 shard 번호들, 표본 id 순서) 목록. 데이터를 받지 않고 manifest만으로 계산된다."""
        rng = np.random.default_rng([self.seed, epoch])
        shard_order = rng.permutation(len(self.shards)).tolist()
        plan = []
        for w in range(0, len(shard_order), self.window):
            group = shard_order[w:w + self.window]
            ids = [i for g in group for i in self.shards[g]['sample_ids']]
            plan.append((group, [ids[k] for k in rng.permutation(len(ids))]))
        return plan

    @staticmethod
    def _episodes(path):
        for sample in wds.WebDataset(str(path), shardshuffle=False, empty_check=False):
            yield sample

    def __iter__(self):
        """현재 epoch의 남은 표본을 내보내고, 끝나면 다음 epoch 상태로 넘어간다."""
        done = 0
        for group, ids in self.order(self.epoch):
            if done + len(ids) <= self.position:
                done += len(ids)
                continue
            keep = [self.shards[g]['name'] for g in group]
            episodes = {}
            for g in group:
                for item in self._episodes(self.cache.get(self.shards[g], keep=keep)):
                    # 키 규칙: <episode_id>.json / .waypoints.npy / .fNNNNN.img
                    episodes.setdefault(item['__key__'], {}).update(item)
            for k, sample_id in enumerate(ids):
                if done + k < self.position:
                    continue
                episode_id, row = sample_id.rsplit('_r', 1)
                row, item = int(row), episodes[episode_id]
                meta = json.loads(item['json'])
                indices = history_frame_indices(row)
                frames = [np.array(Image.open(io.BytesIO(item[f'f{i:05d}.img'])).convert('RGB')) for i in indices]
                waypoints = np.load(io.BytesIO(item['waypoints.npy']))[row].astype(np.float32)
                self.position += 1
                yield {'id': sample_id, 'goal': meta['goal'], 'frames': frames, 'frame_indices': indices, 'waypoints': waypoints}
            done += len(ids)
        self.epoch, self.position = self.epoch + 1, 0
