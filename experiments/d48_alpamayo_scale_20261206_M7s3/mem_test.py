"""[d48] Phase 7: 학습 구성 1개의 GPU 메모리·시간 시험. 실제 학습 표본(가장 긴 prefix 포함)으로 update 3회.

성공은 '이 노트북에서 몇 번의 update 가 됐다'는 뜻일 뿐 장시간 학습 성공이 아니다.
다른 GPU 프로세스가 있으면 nvidia-smi 전체 사용량에 섞이므로 이 프로세스 값(per-process)을 따로 적는다.
사용: (d45 env) python mem_test.py <A..F> <out.json>
"""
import json
import math
import os
import resource
import subprocess
import sys
import time
from pathlib import Path

import torch
from safetensors.torch import save_file

import d48lib as K
from d48lib import L, guard

CACHE = K.ROOT / 'local_data/d45_alpamayo_T3k1/limo1205_v2/cache/train_merged'


def vmstat():
    d = dict(x.split() for x in open('/proc/vmstat'))
    return int(d['pswpin']), int(d['pswpout'])


def smi():
    q = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,used_memory', '--format=csv,noheader,nounits'], capture_output=True, text=True).stdout
    apps = {int(a.split(',')[0]): float(a.split(',')[1]) for a in q.split('\n') if a.strip()}
    total, temp = subprocess.run(['nvidia-smi', '--query-gpu=memory.used,temperature.gpu', '--format=csv,noheader,nounits'],
                                 capture_output=True, text=True).stdout.split(',')
    return {'this_process_mib': apps.get(os.getpid()), 'others_mib': sum(v for k, v in apps.items() if k != os.getpid()),
            'total_mib': float(total), 'temp_c': float(temp)}


def main(name, out):
    guard.DEADLINE = time.time() + 1800
    rec = {'config': name, 'spec': {k: v for k, v in K.CONFIGS[name].items()}, 'ok': False}
    swap0 = vmstat()
    try:
        guard.check()
        index = [json.loads(x) for x in (CACHE / 'index.jsonl').read_text().splitlines()]
        order = sorted(index, key=lambda r: r['tokens'])
        picks = [order[-1], order[-2], order[len(order) // 2], order[len(order) // 4]]      # 최악(긴 prefix) 포함
        rec['sample_tokens'] = [r['tokens'] for r in picks]
        t0 = time.monotonic()
        expert, named = K.build(name)
        params = [p for _, p in named]
        rec['params_total'] = sum(p.numel() for p in expert.parameters())
        rec['params_trainable'] = sum(p.numel() for p in params)
        rec['build_s'] = round(time.monotonic() - t0, 2)
        rec['after_load_alloc_gib'] = round(torch.cuda.memory_allocated() / 1024**3, 3)
        frozen = K.L.state_digest(expert) if K.CONFIGS[name]['kind'] == 'lora' else None
        item, _ = L.load_item(CACHE / f"{picks[0]['id']}.safetensors")
        prefix, nxt, inputs, way = L.collate_items([item], 'cuda')
        gen = torch.Generator().manual_seed(0)
        t, noise = L.draw_flow(way.cpu(), gen)
        with torch.no_grad(), K.velocity_ctx(expert):
            rec['loss_before_fixed_draw'] = round(expert.loss(prefix, nxt, inputs, way, t.cuda(), noise.cuda()).item(), 6)
        optimizer = torch.optim.AdamW(params, lr=1e-5 if K.CONFIGS[name]['kind'] == 'full' else 3e-4, betas=(0.9, 0.95), weight_decay=0.01)
        first = {n: p.detach().cpu().clone() for n, p in named[:4]}
        torch.cuda.reset_peak_memory_stats()
        steps = []
        for step in range(3):
            guard.check()
            start = time.monotonic()
            optimizer.zero_grad(set_to_none=True)
            total = 0.0
            for r in picks:
                item, _ = L.load_item(CACHE / f"{r['id']}.safetensors")
                prefix, nxt, inputs, way = L.collate_items([item], 'cuda')
                t, noise = L.draw_flow(way.cpu(), gen)
                with K.velocity_ctx(expert):
                    loss = expert.loss(prefix, nxt, inputs, way, t.cuda(), noise.cuda()).mean()
                (loss / len(picks)).backward()
                total += loss.item() / len(picks)
                del prefix, item
            missing = sum(p.grad is None for p in params)
            nonfinite = sum(p.grad is not None and not torch.isfinite(p.grad).all().item() for p in params)
            norm = torch.nn.utils.clip_grad_norm_(params, 1.0).item()
            optimizer.step()
            torch.cuda.synchronize()
            steps.append({'loss': round(total, 5), 'grad_norm': round(norm, 5), 'finite': math.isfinite(total) and math.isfinite(norm),
                          'grad_missing': missing, 'grad_nonfinite': nonfinite, 'step_s': round(time.monotonic() - start, 3), **smi()})
            print(name, step, steps[-1], flush=True)
        rec['steps'] = steps
        rec['changed_first_tensors'] = sum(not torch.equal(first[n], p.detach().cpu()) for n, p in named[:4])
        rec['peak_alloc_gib'] = round(torch.cuda.max_memory_allocated() / 1024**3, 3)
        rec['peak_reserved_gib'] = round(torch.cuda.max_memory_reserved() / 1024**3, 3)
        rec['nvidia_smi_after'] = smi()
        if frozen is not None:
            rec['frozen_unchanged'] = K.L.state_digest(expert) == frozen
        else:
            rec['frozen_unchanged'] = 'n/a: Expert 전체가 학습 대상, 백본은 올리지 않음(base 파일은 읽기만)'
        folder = K.BIG / 'memtest' / name
        folder.mkdir(parents=True)
        t0 = time.monotonic()
        save_file(K.state_to_save(expert, named), str(folder / 'weights.safetensors'))
        rec['checkpoint_weights_mib'] = round((folder / 'weights.safetensors').stat().st_size / 1024**2, 1)
        torch.save(optimizer.state_dict(), folder / 'optimizer.pt')
        rec['checkpoint_optimizer_mib'] = round((folder / 'optimizer.pt').stat().st_size / 1024**2, 1)
        rec['checkpoint_save_s'] = round(time.monotonic() - t0, 2)
        rec['ok'] = all(s['finite'] and s['grad_nonfinite'] == 0 for s in steps)
    except torch.cuda.OutOfMemoryError as error:
        rec['error'] = f'CUDA_OOM: {error}'[:400]
    except Exception as error:                      # 실패도 기록으로 남긴다
        rec['error'] = f'{type(error).__name__}: {error}'[:600]
    swap1 = vmstat()
    rec['swap_pages_in'], rec['swap_pages_out'] = swap1[0] - swap0[0], swap1[1] - swap0[1]
    rec['max_rss_gib'] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024**2, 2)
    rec['resources_after'] = guard.snapshot()
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    with open(out, 'x') as f:
        json.dump(rec, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in rec.items() if k != 'steps'}, ensure_ascii=False))


main(*sys.argv[1:3])
