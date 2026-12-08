"""[d48/6g] jobs_hist.json 을 B0 와 L adapter 로 추론한다(학습 없음). PLAN_HIST.md §3·§4.

원리
  - 영상+문장은 백본을 한 번 통과해 층별 K/V(prefix)가 되고, Action Expert 만 그 위에서 경로를 만든다. adapter(LoRA)는
    Expert 에만 있으므로 prefix 한 번으로 B0 와 L 을 모두 샘플링한다. LoRA 의 B 행렬을 0 으로 두면 B0 와 같은 식이 된다.
  - prefix 는 GPU 메모리에서만 쓰고 저장하지 않는다.
  - 수치: BF16 백본/Expert, LoRA FP32, SDPA, Euler 10 step, 초기 잡음은 seed 로 고정.
검증 문: G1(A0 입력 SHA·출력 = d45 기록), G2(F25 출력 = d47 기록). 문 집합을 먼저 돌리고 어긋나면 멈춘다.
사용: (d45 env) python run_hist.py <새 출력.jsonl>
"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from safetensors import safe_open

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'experiments/d45_alpamayo_train_20261205_T3k1/scripts'))
import d45lib as L      # noqa: E402
import guard            # noqa: E402
from alpamayo2_edge_robotics.policy import WaypointPolicy      # noqa: E402

BIG = ROOT / 'local_data/d48_alpamayo_scale_M7s3/phase6g'
CACHE = ROOT / 'local_data/d45_alpamayo_T3k1/limo1205_v2/cache'
ADAPTER = ROOT / 'local_data/d45_alpamayo_T3k1/adapters/limo1205_v2/adapter_step01000.safetensors'
REF_GT = ROOT / 'experiments/d45_alpamayo_train_20261205_T3k1/runs/limo_1205_v2/eval.jsonl'
REF_NL = ROOT / 'experiments/d47_path_eval_20261206_E5q2/runs/adapter_eval.jsonl'
TOLERANCE = 1e-4


def references():
    out = {}
    for line in open(REF_GT):
        r = json.loads(line)
        if r.get('kind') == 'predict' and r['set'] in ('val_uvc', 'val_manual'):
            out[(r['set'], r['id'], r['model'], r['seed'])] = r['waypoints']
    for line in open(REF_NL):
        r = json.loads(line)
        if r.get('set') == 'nl' and r['model'] in ('B0', 'L@1000x1.0'):
            out[('nl', r['id'], r['model'].split('@')[0], r['seed'])] = r['waypoints']
    return out


def main(out):
    guard.DEADLINE = time.time() + 3600
    guard.check()
    jobs = json.loads((BIG / 'jobs_hist.json').read_text())['jobs']
    jobs.sort(key=lambda j: j['arm'] not in ('A0', 'F25'))      # 검증 문 대상(기존 입력)을 먼저
    ref = references()
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    began = time.monotonic()
    policy = WaypointPolicy(checkpoint, device='cuda', attn_implementation=L.ATTN)
    model = policy.model.eval().requires_grad_(False)
    L.add_lora(model.expert, rank=8, alpha=8)
    model.expert.cuda()
    model.requires_grad_(False)
    info = L.load_adapter(model.expert, ADAPTER)
    assert info['rank'] == 8 and info['alpha'] == 8
    params = {n: p for n, p in model.expert.named_parameters() if 'lora_' in n}
    trained = {n: p.detach().clone() for n, p in params.items()}
    zero = {n: (torch.zeros_like(p) if 'lora_B' in n else p.detach().clone()) for n, p in params.items()}
    worst = {'G1': 0.0, 'G2': 0.0}
    checked = {'G1': 0, 'G2': 0, 'G1_input_sha': 0}
    torch.cuda.reset_peak_memory_stats()
    with open(out, 'x') as f:
        def emit(r):
            f.write(json.dumps(r, ensure_ascii=False) + '\n')

        emit({'kind': 'start', 'epoch': time.time(), 'load_s': round(time.monotonic() - began, 1), 'gpu': torch.cuda.get_device_name(),
              'torch': torch.__version__, 'jobs': len(jobs), 'adapter': str(ADAPTER.relative_to(ROOT)), 'resources': guard.snapshot()})
        for k, job in enumerate(jobs):
            if k % 20 == 0:
                state = guard.check()
                print(k, '/', len(jobs), round(time.monotonic() - began, 1), 's', state['gpu_temp_c'], 'C', state['mem_available_gib'], flush=True)
            frames = [np.asarray(Image.open(p).convert('RGB')) for p in job['frames']]
            packed = policy.pack(job['goal'], frames, job['frame_indices'], embodiment='indoor')
            batch = dict(packed['inputs'])
            batch.update(vars(packed['action_inputs']))
            if job['arm'] == 'A0':                                # G1 입력: 학습 평가 때의 collator 입력과 같은가
                with safe_open(str(CACHE / job['set'] / f"{job['base']}.safetensors"), framework='pt') as c:
                    meta = json.loads(c.metadata()['meta'])
                if (meta['input_ids_sha256'], meta['pixel_values_sha256']) != (L.tensor_sha(batch['input_ids']), L.tensor_sha(batch['pixel_values'])):
                    raise SystemExit(f"G1 입력 SHA 불일치 {job['id']}")
                checked['G1_input_sha'] += 1
            torch.cuda.synchronize()
            t0 = time.perf_counter()
            item, meta = L.encode_to_item(model, batch)
            encode_s = time.perf_counter() - t0
            prefix, next_position, action_inputs, _ = L.collate_items([item], 'cuda')
            for name, weights in (('B0', zero), ('L', trained)):
                with torch.no_grad():
                    for n, p in params.items():
                        p.copy_(weights[n])
                for seed in job['seeds']:
                    torch.cuda.synchronize()
                    t0 = time.perf_counter()
                    w = L.CachedExpert.sample(model, prefix, next_position, action_inputs, seed=seed)[0].float().cpu()
                    torch.cuda.synchronize()
                    sample_s = time.perf_counter() - t0
                    way = [[round(v, 5) for v in p] for p in w.tolist()]
                    gate = {'A0': 'G1', 'F25': 'G2'}.get(job['arm'])
                    if gate:
                        diff = float(np.abs(np.array(way) - np.array(ref[(job['set'], job['base'], name, seed)])).max())
                        worst[gate] = max(worst[gate], diff)
                        checked[gate] += 1
                        if diff > TOLERANCE:
                            emit({'kind': 'gate_fail', 'gate': gate, 'id': job['id'], 'model': name, 'seed': seed, 'max_abs': diff})
                            raise SystemExit(f"{gate} 실패 {job['id']} {name} seed {seed}: {diff}")
                    emit({'kind': 'predict', 'model': name, 'set': job['set'], 'id': job['id'], 'base': job['base'], 'arm': job['arm'],
                          'goal': job['goal'], 'seed': seed, 'finite': bool(torch.isfinite(w).all()), 'tokens': meta['tokens'],
                          'encode_s': round(encode_s, 4), 'sample_s': round(sample_s, 4), 'waypoints': way})
            f.flush()
            del item, prefix, batch, packed
        emit({'kind': 'end', 'wall_s': round(time.monotonic() - began, 1), 'checked': checked, 'worst_abs_diff': worst,
              'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3),
              'peak_reserved_gib': round(torch.cuda.max_memory_reserved() / 1024**3, 3), 'resources': guard.snapshot()})
    print('done', checked, worst)


main(sys.argv[1])
