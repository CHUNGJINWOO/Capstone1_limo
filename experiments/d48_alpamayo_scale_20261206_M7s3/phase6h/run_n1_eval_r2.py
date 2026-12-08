"""[d48/6h] N1 평가 추론: 새 adapter(seed 44·45)를 기존 조건 A0·F25·M0 와 6g 의 B15 에서 샘플한다(PLAN_N1.md §4).

원리
  - Action Expert 의 LoRA 가중치만 바꾸면 되므로 관측 prefix(K/V)는 adapter 들이 함께 쓴다.
    A0·F25·M0 는 기존 prefix cache 를 읽고, B15 는 cache 가 없어 영상+문장을 백본에 다시 통과시킨다.
  - B0 와 원래 L(seed 43)의 출력은 기존 기록을 재사용한다. 장치가 같은지 보려고 먼저 L43 일부를 다시 샘플해
    기록과 비교한다(관문 G3, 최대 차 1e-4).
  - 수치: BF16 Expert, LoRA FP32, SDPA, Euler 10 step, 초기 잡음은 seed 로 고정. 좌표 [전방 m, 왼쪽 m, yaw rad].
r2: 첫 판은 관문 입력 41개를 한꺼번에 GPU 에 올려 CUDA OOM 으로 실패했다(runs/infer_n1.jsonl 보존). 계산은 같다.
사용: (d45 env) python run_n1_eval_r2.py <새 출력.jsonl>
"""
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'experiments/d45_alpamayo_train_20261205_T3k1/scripts'))
import d45lib as L      # noqa: E402
import guard            # noqa: E402
from alpamayo2_edge_robotics.policy import WaypointPolicy      # noqa: E402

D45 = ROOT / 'local_data/d45_alpamayo_T3k1'
ADAPTERS = {'L43': D45 / 'adapters/limo1205_v2/adapter_step01000.safetensors',
            **{f'L{s}': ROOT / f'local_data/d48_alpamayo_scale_M7s3/phase6h/adapters/seed{s}/adapter_step01000.safetensors' for s in (44, 45)}}
CACHES = {'val_uvc': D45 / 'limo1205_v2/cache/val_uvc', 'val_manual': D45 / 'limo1205_v2/cache/val_manual',
          'm0a': ROOT / 'local_data/d47_path_eval_E5q2/cache/m0a', 'nl': ROOT / 'local_data/d47_path_eval_E5q2/cache/nl'}
ARM = {'val_uvc': 'A0', 'val_manual': 'A0', 'm0a': 'M0', 'nl': 'F25'}
JOBS = ROOT / 'local_data/d48_alpamayo_scale_M7s3/phase6g/jobs_hist.json'
TOLERANCE = 1e-4


def references():
    out = {}
    for line in open(ROOT / 'experiments/d45_alpamayo_train_20261205_T3k1/runs/limo_1205_v2/eval.jsonl'):
        r = json.loads(line)
        if r.get('kind') == 'predict' and r['model'] == 'L' and r['set'] in ('val_uvc', 'val_manual'):
            out[(r['set'], 'A0', r['id'], r['seed'])] = r['waypoints']
    for line in open(ROOT / 'experiments/d47_path_eval_20261206_E5q2/runs/adapter_eval.jsonl'):
        r = json.loads(line)
        if r.get('model') == 'L@1000x1.0':
            out[(r['set'], ARM[r['set']], r['id'], r['seed'])] = r['waypoints']
    for line in open(HERE.parent / 'phase6g/runs/infer_hist.jsonl'):
        r = json.loads(line)
        if r.get('kind') == 'predict' and r['model'] == 'L' and r['arm'] == 'B15':
            out[(r['set'], 'B15', r['base'], r['seed'])] = r['waypoints']
    return out


def main(out):
    guard.DEADLINE = time.time() + 3600
    guard.check()
    missing = [str(p) for p in ADAPTERS.values() if not p.is_file()]
    if missing:
        sys.exit(f'없는 adapter: {missing}')
    jobs = [j for j in json.loads(JOBS.read_text())['jobs'] if j['arm'] == 'B15']
    items = [(s, json.loads(x)['id']) for s, d in CACHES.items() for x in (d / 'index.jsonl').read_text().splitlines()]
    ref = references()
    began = time.monotonic()
    policy = WaypointPolicy(os.environ['EDGE_ROBOTICS_MODEL'], device='cuda', attn_implementation=L.ATTN)
    model = policy.model.eval().requires_grad_(False)
    L.add_lora(model.expert, rank=8, alpha=8)
    model.expert.cuda()
    model.requires_grad_(False)
    params = {n: p for n, p in model.expert.named_parameters() if 'lora_' in n}
    weights, infos = {}, {}
    for name, path in ADAPTERS.items():
        infos[name] = L.load_adapter(model.expert, path)
        assert infos[name]['rank'] == 8 and infos[name]['step'] == 1000
        weights[name] = {n: p.detach().clone() for n, p in params.items()}
    torch.cuda.reset_peak_memory_stats()

    def from_cache(set_name, sid):
        item, meta = L.load_item(CACHES[set_name] / f'{sid}.safetensors')
        return L.collate_items([item], 'cuda')[:3], meta['goal'], meta.get('seeds') or [0, 1, 2], None

    def from_job(job):
        frames = [np.asarray(Image.open(p).convert('RGB')) for p in job['frames']]
        packed = policy.pack(job['goal'], frames, job['frame_indices'], embodiment='indoor')
        batch = dict(packed['inputs'])
        batch.update(vars(packed['action_inputs']))
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        item, _ = L.encode_to_item(model, batch)
        return L.collate_items([item], 'cuda')[:3], job['goal'], job['seeds'], round(time.perf_counter() - t0, 4)

    def sample(name, inputs, seed):
        with torch.no_grad():
            for n, p in params.items():
                p.copy_(weights[name][n])
        torch.cuda.synchronize()
        t0 = time.perf_counter()
        w = L.CachedExpert.sample(model, *inputs, seed=seed)[0].float().cpu()
        torch.cuda.synchronize()
        return w, time.perf_counter() - t0

    with open(out, 'x') as f:
        def emit(r):
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
            f.flush()

        emit({'kind': 'start', 'epoch': time.time(), 'load_s': round(time.monotonic() - began, 1), 'torch': torch.__version__,
              'cache_items': len(items), 'b15_jobs': len(jobs), 'adapters': {k: str(v.relative_to(ROOT)) for k, v in ADAPTERS.items()},
              'adapter_info': infos, 'resources': guard.snapshot()})
        # ---- 관문 G3: 조건마다 앞의 몇 개를 L43 으로
        gate, worst = [], 0.0
        for s, n in (('val_uvc', 8), ('val_manual', 8), ('m0a', 5), ('nl', 8)):
            gate += [(s, ARM[s], sid, lambda s=s, sid=sid: from_cache(s, sid)) for sid in [i for t, i in items if t == s][:n]]
        for s in ('nl', 'val_uvc', 'val_manual'):
            gate += [(s, 'B15', j['base'], lambda j=j: from_job(j)) for j in [j for j in jobs if j['set'] == s][:4]]
        checked = 0
        for s, arm, sid, load in gate:                       # prefix(약 0.1 GB/개)는 하나씩만 GPU 에 올린다
            inputs, _, seeds, _ = load()
            for seed in seeds:
                w, _ = sample('L43', inputs, seed)
                diff = float(np.abs(w.numpy() - np.array(ref[(s, arm, sid, seed)])).max())
                worst, checked = max(worst, diff), checked + 1
                if diff > TOLERANCE:
                    emit({'kind': 'gate_fail', 'set': s, 'arm': arm, 'id': sid, 'seed': seed, 'max_abs': diff})
                    sys.exit(f'G3 실패 {s} {arm} {sid} seed {seed}: {diff}')
        emit({'kind': 'gate', 'G3_outputs': checked, 'worst_abs_diff': worst})
        print('G3', checked, worst, flush=True)
        del gate, inputs
        # ---- 본 평가
        work = [(s, ARM[s], sid, lambda s=s, sid=sid: from_cache(s, sid)) for s, sid in items]
        work += [(j['set'], 'B15', j['base'], lambda j=j: from_job(j)) for j in jobs]
        for k, (s, arm, sid, load) in enumerate(work):
            if k % 20 == 0:
                state = guard.check()
                print(k, '/', len(work), round(time.monotonic() - began, 1), 's', state['gpu_temp_c'], 'C', state['mem_available_gib'], flush=True)
                emit({'kind': 'resource', **state})
            inputs, goal, seeds, encode_s = load()
            for name in ('L44', 'L45'):
                for seed in seeds:
                    w, sample_s = sample(name, inputs, seed)
                    emit({'kind': 'predict', 'model': name, 'set': s, 'arm': arm, 'id': sid, 'goal': goal, 'seed': seed,
                          'finite': bool(torch.isfinite(w).all()), 'encode_s': encode_s, 'sample_s': round(sample_s, 4),
                          'waypoints': [[round(v, 5) for v in p] for p in w.tolist()]})
            del inputs
        emit({'kind': 'end', 'wall_s': round(time.monotonic() - began, 1), 'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3),
              'peak_reserved_gib': round(torch.cuda.max_memory_reserved() / 1024**3, 3), 'resources': guard.snapshot()})
    print('done', flush=True)


main(sys.argv[1])
