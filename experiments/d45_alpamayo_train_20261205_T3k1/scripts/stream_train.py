"""[d45] 사전 계산한 관측 조건(prefix)을 shard로 순차 스트리밍하며 학습하고, 로컬 직접 읽기와 같은 결과인지 확인한다.

shard = 에피소드 1개의 캐시 파일들(TAR). 127.0.0.1 HTTP로 제공하며 한 번은 전송을 끊는다.
캐시 상한은 shard 1.5개 크기라서 학습 중에 회수·재수신이 일어난다. 두 경로를 같은 순서·같은 난수·
결정적 커널로 N update 학습해 손실 열과 LoRA 최종값이 비트 단위로 같은지 비교한다.

사용(CUBLAS_WORKSPACE_CONFIG=:4096:8): python stream_train.py CACHE_DIR 새작업폴더 OUT.json [updates]
"""
import io
import json
import os
import sys
import tarfile
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path

import torch
from safetensors.torch import load as load_bytes

import d45lib as L
import guard
import streaming as S
import test_streaming as T
from train import read_index


def pack(cache, out):
    out.mkdir(parents=True)
    rows = read_index(cache)
    groups = {}
    for r in rows:
        groups.setdefault(r['id'].rsplit('_r', 1)[0], []).append(r)
    shards = []
    for n, (episode, items) in enumerate(groups.items()):
        path = out / f'prefix-{n:05d}.tar'
        with tarfile.open(path, 'w') as tar:
            for r in items:
                tar.add((cache / r['file']).resolve(), arcname=r['file'])
        shards.append({'name': path.name, 'bytes': path.stat().st_size, 'sha256': S.sha256_file(path), 'sample_ids': [r['id'] for r in items]})
    (out / 'manifest.json').write_text(json.dumps({'format': 'd45-prefix-shards-1', 'shards': shards}))
    return shards


def items_from_stream(stream):
    """EpisodeStream의 순서 규칙을 그대로 쓰되, shard 안의 항목은 safetensors 캐시다."""
    while True:
        for group, ids in stream.order(stream.epoch):
            loaded = {}
            for g in group:
                with tarfile.open(stream.cache.get(stream.shards[g], keep=[stream.shards[k]['name'] for k in group])) as tar:
                    for member in tar.getmembers():
                        loaded[member.name.removesuffix('.safetensors')] = load_bytes(tar.extractfile(member).read())
            for sid in ids:
                yield sid, loaded[sid]
        stream.epoch += 1


def run(source, updates):
    expert = L.CachedExpert(os.environ['EDGE_ROBOTICS_MODEL'])
    L.add_lora(expert.expert, rank=8, alpha=8, seed=43)
    expert.expert.cuda()
    params = [p for p in expert.parameters() if p.requires_grad]
    optimizer = torch.optim.AdamW(params, lr=3e-4, betas=(0.9, 0.95), weight_decay=0.01)
    generator = torch.Generator().manual_seed(43)
    losses, ids, waits = [], [], []
    for step in range(updates):
        if step % 10 == 0:
            guard.check()
        t0 = time.monotonic()
        sid, item = next(source)
        waits.append(time.monotonic() - t0)
        prefix, next_position, action_inputs, waypoints = L.collate_items([item], 'cuda')
        t, noise = L.draw_flow(waypoints.cpu(), generator)
        loss = expert.loss(prefix, next_position, action_inputs, waypoints, t.cuda(), noise.cuda()).mean()
        optimizer.zero_grad(set_to_none=True)
        loss.backward()
        torch.nn.utils.clip_grad_norm_(params, 1.0)
        optimizer.step()
        losses.append(loss.item())
        ids.append(sid)
    return losses, ids, L.lora_state(expert.expert), sum(waits) / len(waits), max(waits)


def main(cache, work, out, updates=40):
    torch.use_deterministic_algorithms(True)
    torch.backends.cuda.enable_flash_sdp(False)
    torch.backends.cuda.enable_mem_efficient_sdp(False)
    cache, work, updates = Path(cache), Path(work), int(updates)
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    shards = pack(cache, work / 'shards')
    T.Handler.root = work / 'shards'
    T.FAULTS.clear()
    T.FAULTS[shards[1]['name']] = ['cut']
    server = ThreadingHTTPServer(('127.0.0.1', 0), T.Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    cap = int(max(s['bytes'] for s in shards) * 1.5)
    shard_cache = S.ShardCache(f'http://127.0.0.1:{server.server_address[1]}', work / 'cache', cap, timeout=60)
    streamed = run(items_from_stream(S.EpisodeStream(shard_cache, seed=43, window=1)), updates)
    server.shutdown()

    def local():
        for sid in streamed[1]:
            yield sid, L.load_item(cache / f'{sid}.safetensors')[0]
    direct = run(local(), updates)
    result = {'updates': updates, 'shards': len(shards), 'shard_bytes_total': sum(s['bytes'] for s in shards), 'cache_cap_bytes': cap,
              'cache_stats': shard_cache.stats, 'losses_bitwise_equal': streamed[0] == direct[0],
              'lora_bitwise_equal': all(torch.equal(streamed[2][k], direct[2][k]) for k in direct[2]),
              'unique_ids': len(set(streamed[1])), 'wait_mean_s_stream': round(streamed[3], 4), 'wait_max_s_stream': round(streamed[4], 3),
              'wait_mean_s_local': round(direct[3], 4), 'first_losses': streamed[0][:5], 'last_losses': streamed[0][-5:]}
    Path(out).write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
