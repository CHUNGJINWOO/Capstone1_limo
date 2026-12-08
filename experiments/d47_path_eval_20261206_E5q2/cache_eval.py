"""[d47] 기존 adapter·checkpoint 를 재학습 없이 같은 캐시 입력·같은 seed 로 평가한다(PLAN.md §4).

원리: 백본(영상+문장)은 모든 변형에서 같으므로 prefix 를 한 번만 계산해 두고(d45 precompute), Action Expert 에
LoRA 를 얹어 바꿔 가며 샘플링한다. LoRA 출력 = 배율 × B·A·x 이므로 lora_B 에 배율을 곱하면 세기가 조절된다.
d45 guard 의 12-05 06:30 마감 시각은 지난 작업용이라 이 실행의 마감(+3시간)으로 바꾼다. 다른 감시는 그대로다.
사용: (d45 env) python cache_eval.py <cache 폴더> <out.jsonl>
"""
import json
import os
import sys
import time
from pathlib import Path

import torch

D45 = Path(__file__).resolve().parents[1] / 'd45_alpamayo_train_20261205_T3k1/scripts'
sys.path.insert(0, str(D45))
import d45lib as L      # noqa: E402
import guard            # noqa: E402

ADAPTERS = Path(__file__).resolve().parents[2] / 'local_data/d45_alpamayo_T3k1/adapters'
FINAL = {'P': ('pilot_lr3e-4', 300), 'S': ('arm_gz', 600), 'PS': ('arm_ps', 600), 'L': ('limo1205_v2', 1000)}
SCALES = (0.0, 0.1, 0.25, 0.5, 0.75, 1.0)
MIDDLE = {'P': (100, 200), 'S': (200, 400, 800), 'PS': (200, 400, 800), 'L': (200, 400, 600, 800)}


def variants():
    yield 'B0', None, 0.0
    for name, (run, step) in FINAL.items():
        for s in SCALES:
            yield f'{name}@{step}x{s}', ADAPTERS / run / f'adapter_step{step:05d}.safetensors', s
    for name, steps in MIDDLE.items():
        for step in steps:
            yield f'{name}@{step}x1.0', ADAPTERS / FINAL[name][0] / f'adapter_step{step:05d}.safetensors', 1.0


def main(cache, out):
    guard.DEADLINE = time.time() + 3 * 3600
    plan = list(variants())
    missing = [str(p) for _, p, _ in plan if p and not p.is_file()]
    if missing:
        sys.exit(f'없는 adapter: {missing}')
    items = []
    for set_name in ('m0a', 'nl'):
        for row in map(json.loads, (Path(cache) / set_name / 'index.jsonl').read_text().splitlines()):
            items.append((set_name, row['id']))
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    plain = L.CachedExpert(checkpoint)
    lora = L.CachedExpert(checkpoint)
    L.add_lora(lora.expert, rank=8, alpha=8)
    lora.expert.cuda()
    lora.requires_grad_(False)
    params = {n: p for n, p in lora.expert.named_parameters() if 'lora_' in n}
    weights = {}                                       # 변형별 LoRA 가중치(배율 적용)를 GPU 에 미리 둔다
    for name, path, scale in plan:
        if path is None:
            continue
        info = L.load_adapter(lora.expert, path)
        assert info['rank'] == 8 and info['alpha'] == 8
        weights[name] = {n: (p.detach() * scale if 'lora_B' in n else p.detach().clone()) for n, p in params.items()}
    with open(out, 'x') as f:
        start = time.monotonic()
        for k, (set_name, sid) in enumerate(items):      # 큰 prefix 는 한 번에 하나만 올린다(RAM 보호)
            if k % 10 == 0:
                state = guard.check()
                print(k, '/', len(items), round(time.monotonic() - start, 1), 's', state['gpu_temp_c'], 'C', state['mem_available_gib'], flush=True)
            item, meta = L.load_item(Path(cache) / set_name / f'{sid}.safetensors')
            prefix, next_position, action_inputs, _ = L.collate_items([item], 'cuda')
            for name, path, scale in plan:
                expert = plain
                if path is not None:
                    with torch.no_grad():
                        for n, p in params.items():
                            p.copy_(weights[name][n])
                    expert = lora
                for seed in meta['seeds']:
                    w = expert.sample(prefix, next_position, action_inputs, seed=seed)[0].float().cpu()
                    f.write(json.dumps({'model': name, 'set': set_name, 'id': sid, 'goal': meta['goal'], 'seed': seed,
                                        'finite': bool(torch.isfinite(w).all()), 'waypoints': [[round(v, 5) for v in p] for p in w.tolist()]}) + '\n')
            f.flush()
            del item, prefix
        f.write(json.dumps({'kind': 'end', 'wall_s': round(time.monotonic() - start, 1), 'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3)}) + '\n')


main(*sys.argv[1:3])
