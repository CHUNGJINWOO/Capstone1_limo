"""[d45] 관측 prefix K/V 사전 계산(Phase 3-B).

입력: 공식 prepare가 만든 폴더(학습·검증·평가) 또는 d44의 LIMO 추론 job(JSON).
공식 PreparedEpisodes + WaypointCollator(학습) / WaypointPolicy.pack(LIMO)로 입력을 만들고,
공식 _encode_observation의 결과를 샘플당 safetensors 1개로 저장한다.

사용: python precompute.py <캐시 폴더> [--prepared 이름=폴더 ...] [--limo 이름=jobs.json ...] [--cap-gib 40]
"""
import argparse
import hashlib
import json
import time
from pathlib import Path

import numpy as np
import torch
from alpamayo2_edge_robotics.policy import WaypointPolicy
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes, WaypointCollator
from PIL import Image

import d45lib as L
import guard


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--prepared', action='append', default=[])
    ap.add_argument('--limo', action='append', default=[])
    ap.add_argument('--cap-gib', type=float, default=40)
    a = ap.parse_args()
    import os
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    out = Path(a.out)
    t0 = time.monotonic()
    policy = WaypointPolicy(checkpoint, device='cuda', attn_implementation=L.ATTN)
    load_s = time.monotonic() - t0
    collator = WaypointCollator(checkpoint, policy.config, 'indoor')

    sets = []
    for spec in a.prepared:
        name, folder = spec.split('=', 1)
        ds = PreparedEpisodes(folder, last_row_extra_copies=0)     # 구간 끝은 실제 정지가 아니므로 복제하지 않음
        def gen(ds=ds):
            for i in range(len(ds)):
                episode, row = (int(v) for v in ds.samples[i])
                sample = ds[i]
                frames_sha = [hashlib.sha256(f.tobytes()).hexdigest() for f in sample['frames']]
                yield (f"{ds.episodes[episode]['episode_id']}_r{row}", collator([sample]),
                       {'goal': sample['goal'], 'frame_indices': sample['frame_indices'], 'rgb_sha256': frames_sha,
                        'episode_id': ds.episodes[episode]['episode_id'], 'row': row})
        sets.append((name, len(ds), gen))
    for spec in a.limo:
        name, path = spec.split('=', 1)
        jobs = json.loads(Path(path).read_text())['jobs']
        def gen(jobs=jobs):
            for job in jobs:
                frames = [np.asarray(Image.open(p).convert('RGB')) for p in job['frames']]
                packed = policy.pack(job['goal'], frames, job['frame_indices'], embodiment='indoor')
                batch = dict(packed['inputs'])
                batch.update(vars(packed['action_inputs']))
                yield (job['id'], batch, {'goal': job['goal'], 'frame_indices': job['frame_indices'], 'seeds': job['seeds'],
                                          'frame_files': job['frames'], 'job_meta': job.get('meta')})
        sets.append((name, len(jobs), gen))

    total_bytes = 0
    for name, count, gen in sets:
        folder = out / name
        folder.mkdir(parents=True, exist_ok=True)
        index = folder / 'index.jsonl'
        done = {json.loads(x)['id'] for x in index.read_text().splitlines()} if index.exists() else set()
        torch.cuda.reset_peak_memory_stats()
        for number, (sid, batch, extra) in enumerate(gen()):
            if sid in done:
                total_bytes += (folder / f'{sid}.safetensors').stat().st_size
                continue
            if number % 20 == 0:
                state = guard.check()
                print(name, number, '/', count, round(total_bytes / 1024**3, 1), 'GiB', state['gpu_temp_c'], 'C', state['mem_available_gib'], flush=True)
            t = time.monotonic()
            item, meta = L.encode_to_item(policy.model, batch)
            encode_s = time.monotonic() - t
            meta.update(extra)
            path = folder / f'{sid}.safetensors'
            L.save_item(path, item, meta)
            size = path.stat().st_size
            total_bytes += size
            with index.open('a') as f:
                f.write(json.dumps({'id': sid, 'file': path.name, 'tokens': meta['tokens'], 'bytes': size, 'encode_s': round(encode_s, 4),
                                    'total_s': round(time.monotonic() - t, 4), 'goal': extra['goal']}, ensure_ascii=False) + '\n')
            if total_bytes > a.cap_gib * 1024**3:
                raise SystemExit('캐시 용량 상한 초과')
        print(name, 'done', count, 'peak_alloc_gib', round(torch.cuda.max_memory_allocated() / 1024**3, 3), flush=True)
    print('load_s', round(load_s, 2), 'cache_gib', round(total_bytes / 1024**3, 2), 'elapsed_s', round(time.monotonic() - t0, 1))


if __name__ == '__main__':
    main()
