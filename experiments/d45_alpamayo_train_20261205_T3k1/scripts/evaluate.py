"""[d45] 원본(B0)과 adapter들을 같은 캐시 입력·같은 seed로 비교한다.

각 모델에 대해 샘플마다
  - 정답이 있으면 고정 (t, noise) flow loss
  - seed별 Euler 10 step 경로와 지표(정답 대비 이동 단계별 위치 오차, 방향 분류)
  - LIMO 12-04 입력이면 d44에서 미리 고정한 규칙(STOP/BACKWARD/JUMP/NEAR_LIDAR 0.22 m)
를 JSONL로 남긴다. 낮은 손실·오차는 실제 주행 성공이나 충돌 회피를 뜻하지 않는다.

사용: python evaluate.py OUT.jsonl --set val=CACHE/val --set limo=CACHE/limo [--adapter 이름=경로 ...] [--bag bag_extract2.json]
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import torch
from safetensors import safe_open

import d45lib as L
import guard
from train import fixed_loss, read_index

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'd44_alpamayo_20261205_A7r1' / 'scripts'))
import analyze as A44  # noqa: E402  (d44에서 쓰던 표시 규칙 재사용)


def run_model(name, expert, sets, seeds, bag, f):
    for set_name, folder in sets:
        for row in read_index(folder):
            guard.check()
            item, meta = L.load_item(Path(folder) / f"{row['id']}.safetensors")
            prefix, next_position, action_inputs, waypoints = L.collate_items([item], 'cuda')
            label = None if waypoints is None else waypoints[0].tolist()
            if label is not None:
                f.write(json.dumps({'kind': 'loss', 'model': name, 'set': set_name, 'id': row['id'],
                                    'loss': fixed_loss(expert, folder, [row['id']])}) + '\n')
            scan = None
            job_meta = meta.get('job_meta')
            if bag and job_meta:
                scan, _ = bag.scan_points(job_meta['t_obs']['wall_epoch'])
            for seed in (meta.get('seeds') or seeds):
                t = time.monotonic()
                w = expert.sample(prefix, next_position, action_inputs, seed=seed)[0].float().cpu()
                dt = time.monotonic() - t
                finite = bool(torch.isfinite(w).all())
                w = w.tolist()
                record = {'kind': 'predict', 'model': name, 'set': set_name, 'id': row['id'], 'goal': meta['goal'], 'seed': seed, 'finite': finite,
                          'waypoints': [[round(v, 5) for v in p] for p in w], 'sample_s': round(dt, 4), 'tokens': meta['tokens'],
                          'direction': L.direction_of(w), 'metrics': L.path_metrics(w, label)}
                if job_meta:
                    d = A44.describe(w, scan)
                    record['flags'], record['min_lidar_dist_m'] = d['flags'], d.get('min_lidar_dist_m')
                    record['scene'] = job_meta['scene']
                if label is not None:
                    record['label'] = [[round(v, 5) for v in p] for p in label]
                f.write(json.dumps(record, ensure_ascii=False) + '\n')
            f.flush()
        print(name, set_name, 'done', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--set', action='append', required=True)
    ap.add_argument('--adapter', action='append', default=[])
    ap.add_argument('--bag')
    ap.add_argument('--seeds', type=int, nargs='+', default=[0, 1, 2])
    ap.add_argument('--no-base', action='store_true')
    a = ap.parse_args()
    sets = [s.split('=', 1) for s in a.set]
    bag = A44.Bag(a.bag) if a.bag else None
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    with open(a.out, 'x') as f:
        expert = L.CachedExpert(checkpoint)
        f.write(json.dumps({'kind': 'env', 'torch': torch.__version__, 'gpu': torch.cuda.get_device_name(), 'resources': guard.snapshot()}) + '\n')
        if not a.no_base:
            run_model('B0', expert, sets, a.seeds, bag, f)
        wrapped_rank = None
        for spec in a.adapter:
            name, path = spec.split('=', 1)
            with safe_open(path, framework='pt') as s:
                info = json.loads(s.metadata()['info'])
            if wrapped_rank != info['rank']:
                expert = L.CachedExpert(checkpoint)
                L.add_lora(expert.expert, rank=info['rank'], alpha=info['alpha'])
                expert.expert.cuda()
                expert.requires_grad_(False)
                wrapped_rank = info['rank']
            L.load_adapter(expert.expert, path)
            f.write(json.dumps({'kind': 'adapter', 'model': name, 'path': path, 'info': info}) + '\n')
            run_model(name, expert, sets, a.seeds, bag, f)
        f.write(json.dumps({'kind': 'end', 'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3), 'resources': guard.snapshot()}) + '\n')


if __name__ == '__main__':
    main()
