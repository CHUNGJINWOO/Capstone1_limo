"""[d48] PLAN.md §3 평가: B0 와 학습 run 들을 같은 cache·같은 seed 0/1/2 로 표본 추출한다(GPU).

LoRA 구성은 구성(A/D/E)마다 모듈 1개를 두고 가중치를 바꿔 끼운다. F 는 run 마다 BF16 Expert 1개(약 0.4 GiB)를 올린다.
run 마다 마지막 step(주 결과)과 val_merged flow loss 최소 step(다르면 보조)을 평가한다.
사용: (d45 env) python eval48.py <새 출력.jsonl> <run 이름>...
"""
import json
import os
import sys
import time
from pathlib import Path

import torch
from safetensors import safe_open
from safetensors.torch import load_file

import d48lib as K
from d48lib import L, guard

HERE = Path(__file__).resolve().parent
D45 = K.ROOT / 'local_data/d45_alpamayo_T3k1'
SETS = {'V1_val_manual': D45 / 'limo1205_v2/cache/val_manual', 'V2_val_uvc': D45 / 'limo1205_v2/cache/val_uvc',
        'V3_tartan_test': D45 / 'cache/test', 'V4_arrivals_val': K.BIG / 'cache/arrivals_val',
        'V5_still_val': K.BIG / 'cache/still_val', 'V5_still_manual_val': K.BIG / 'cache/still_manual_val',
        'm0a': K.ROOT / 'local_data/d47_path_eval_E5q2/cache/m0a', 'nl': K.ROOT / 'local_data/d47_path_eval_E5q2/cache/nl'}


def checkpoints(run):
    log = [json.loads(x) for x in (HERE / 'runs/train' / run / 'log.jsonl').read_text().splitlines()]
    end = [r for r in log if r['kind'] == 'end'][-1]
    saved = {r['step']: r['path'] for r in log if r['kind'] == 'checkpoint'}
    losses = {r['step']: r['loss_val_merged'] for r in log if r['kind'] == 'eval' and r['step'] in saved}
    config = log[0]['args']['config']
    out = [(run, config, saved[end['step']])]
    best = min(losses, key=losses.get)
    if best != end['step']:
        out.append((f'{run}@best{best}', config, saved[best]))
    return out


def main(out, *runs):
    guard.DEADLINE = 1796511600.0
    plan = [('B0', None, None)] + [c for run in runs for c in checkpoints(run)]
    items = []
    for name, folder in SETS.items():
        items += [(name, folder, json.loads(x)['id']) for x in (folder / 'index.jsonl').read_text().splitlines()]
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    models, loras = {}, {}
    for name, config, path in plan:
        if config is None:
            models[name] = (L.CachedExpert(checkpoint), None)
        elif K.CONFIGS[config]['kind'] == 'full':
            expert = L.CachedExpert(checkpoint)
            state = load_file(path)
            params = dict(expert.expert.named_parameters())
            assert set(params) == set(state)
            with torch.no_grad():
                for n, p in params.items():
                    p.copy_(state[n].to(p.dtype))
            models[name] = (expert, None)
        else:
            if config not in loras:
                expert, named = K.build(config)
                expert.requires_grad_(False)
                loras[config] = (expert, dict(named))
            expert, params = loras[config]
            state = load_file(path)
            assert set(state) == set(params)
            models[name] = (expert, {n: v.cuda() for n, v in state.items()})
        print('loaded', name, round(torch.cuda.memory_allocated() / 1024**3, 2), 'GiB', flush=True)
    with open(out, 'x') as f:
        f.write(json.dumps({'kind': 'models', 'plan': plan}) + '\n')
        start = time.monotonic()
        for k, (set_name, folder, sid) in enumerate(items):
            if k % 20 == 0:
                state = guard.check()
                print(k, '/', len(items), round(time.monotonic() - start, 1), 's', state['gpu_temp_c'], 'C', flush=True)
            item, meta = L.load_item(folder / f'{sid}.safetensors')
            prefix, nxt, inputs, way = L.collate_items([item], 'cuda')
            label = None if way is None else [[round(v, 5) for v in p] for p in way[0].tolist()]
            for name, config, _ in plan:
                expert, weights = models[name]
                if weights is not None:
                    params = loras[config][1]
                    with torch.no_grad():
                        for n, p in params.items():
                            p.copy_(weights[n])
                for seed in (0, 1, 2):
                    w = expert.sample(prefix, nxt, inputs, seed=seed)[0].float().cpu()
                    f.write(json.dumps({'model': name, 'set': set_name, 'id': sid, 'goal': meta['goal'], 'seed': seed,
                                        'finite': bool(torch.isfinite(w).all()), 'label': label,
                                        'waypoints': [[round(v, 5) for v in p] for p in w.tolist()]}) + '\n')
            f.flush()
            del item, prefix
        f.write(json.dumps({'kind': 'end', 'wall_s': round(time.monotonic() - start, 1),
                            'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3)}) + '\n')


main(*sys.argv[1:])
