"""[d48] Codex 감사 T0: rank-8 LoRA 의 update 가 공식 온라인 경로(영상+명령→손실)와 캐시 경로에서 같은지 확인한다.

같은 LoRA 상태(nonzero B: d45 limo1205_v2 step1000), 같은 표본·flow time·noise.
  online : 공식 TrainableAlpamayo2EdgeRobotics.forward (백본 동결, BF16) + Expert LoRA
  cached : 디스크 prefix + CachedExpert.loss + 같은 LoRA
각각 2번 반복(A/A, B/B 바닥), 224개 LoRA gradient 전체를 FP32 로 모아 상대 L2·cosine·최대 절대차를 기록하고,
같은 AdamW(LR 3e-4, WD .01, clip 1) 1 update 뒤 가중치 변화량도 비교한다.
허용 기준(실행 전 고정): 전체 gradient 상대 L2 ≤ 1e-2 그리고 cosine ≥ 0.999. 넘으면 '불일치'로 기록한다.
사용: (d45 env) python parity_lora.py <prepared 폴더> <그 폴더 cache> <새 출력.json>
"""
import gc
import json
import math
import os
import sys
from pathlib import Path

import torch

import d48lib as K
from d48lib import L, guard
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes, WaypointCollator
from alpamayo2edge_robotics_sft.models.trainable import TrainableAlpamayo2EdgeRobotics
from peft import LoraConfig, inject_adapter_in_model

ADAPTER = K.ROOT / 'local_data/d45_alpamayo_T3k1/adapters/limo1205_v2/adapter_step01000.safetensors'


def lora_params(module):
    return {n: p for n, p in module.named_parameters() if 'lora_' in n}


def attach(expert_module, online):
    if online:
        inject_adapter_in_model(LoraConfig(r=8, lora_alpha=8, target_modules=L.LORA_PATTERN, lora_dropout=0.0, bias='none'), expert_module)
        for n, p in expert_module.named_parameters():
            p.requires_grad_('lora_' in n)
            if 'lora_' in n:
                p.data = p.data.float()
    else:
        L.add_lora(expert_module, rank=8, alpha=8)
        expert_module.cuda()
    L.load_adapter(expert_module, ADAPTER)


def one(module, forward):
    """forward() 로 손실을 만들고 LoRA gradient, 1 update 뒤 변화량을 돌려준다. 가중치는 원복한다."""
    params = lora_params(module)
    names = sorted(params)
    before = {n: params[n].detach().clone() for n in names}
    for p in params.values():
        p.grad = None
    loss = forward()
    loss.backward()
    grad = torch.cat([params[n].grad.detach().float().cpu().flatten() for n in names])
    optimizer = torch.optim.AdamW([params[n] for n in names], lr=3e-4, betas=(0.9, 0.95), eps=1e-8, weight_decay=0.01)
    norm = torch.nn.utils.clip_grad_norm_([params[n] for n in names], 1.0).item()
    optimizer.step()
    delta = torch.cat([(params[n].detach() - before[n]).float().cpu().flatten() for n in names])
    with torch.no_grad():
        for n in names:
            params[n].copy_(before[n])
            params[n].grad = None
    return {'loss': loss.item(), 'grad': grad, 'delta': delta, 'norm': norm}


def compare(a, b):
    out = {'loss_abs_diff': abs(a['loss'] - b['loss'])}
    for key in ('grad', 'delta'):
        x, y = a[key].double(), b[key].double()
        out[f'{key}_rel_l2'] = ((x - y).norm() / x.norm().clamp_min(1e-30)).item()
        out[f'{key}_cosine'] = (torch.dot(x, y) / (x.norm() * y.norm()).clamp_min(1e-30)).item()
        out[f'{key}_max_abs_diff'] = (x - y).abs().max().item()
        out[f'{key}_max_abs'] = x.abs().max().item()
    out['grad_norm'] = [a['norm'], b['norm']]
    return out


def main(prepared, cache, out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    import time
    guard.DEADLINE = time.time() + 1800
    guard.check()
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    ds = PreparedEpisodes(prepared, last_row_extra_copies=0)
    picks = [0, 5, len(ds) - 1]                      # 1프레임, 긴 이력, 마지막 행
    model = TrainableAlpamayo2EdgeRobotics.from_pretrained(checkpoint, dtype=torch.bfloat16, attn_implementation=L.ATTN).cuda().eval()
    model.requires_grad_(False)
    collator = WaypointCollator(checkpoint, model.config, 'indoor')
    attach(model.expert, online=True)
    online = []
    for n, i in enumerate(picks):
        batch = {k: v.cuda() for k, v in collator([ds[i]]).items()}
        t, noise = L.draw_flow(torch.zeros(1, 8, 3), torch.Generator().manual_seed(100 + n))
        t, noise = t.cuda(), noise.cuda()
        run = lambda: model(**batch, flow_time=t, noise=noise).loss
        online.append({'first': one(model.expert, run), 'again': one(model.expert, run), 't': t.cpu(), 'noise': noise.cpu()})
        print('online', n, online[-1]['first']['loss'], flush=True)
        del batch
    alloc_online = torch.cuda.max_memory_allocated() / 1024**3
    del model
    gc.collect()
    torch.cuda.empty_cache()

    expert = L.CachedExpert(checkpoint)
    attach(expert.expert, online=False)
    rows = []
    for n, i in enumerate(picks):
        episode, row = (int(v) for v in ds.samples[i])
        sid = f"{ds.episodes[episode]['episode_id']}_r{row}"
        item, meta = L.load_item(Path(cache) / f'{sid}.safetensors')
        prefix, nxt, inputs, way = L.collate_items([item], 'cuda')
        t, noise = online[n]['t'].cuda(), online[n]['noise'].cuda()
        run = lambda: expert.loss(prefix, nxt, inputs, way, t, noise).mean()
        first, again = one(expert.expert, run), one(expert.expert, run)
        r = {'sample': sid, 'tokens': meta['tokens'], 'frames': len(meta['frame_indices']),
             'loss_online': online[n]['first']['loss'], 'loss_cached': first['loss'],
             'online_AA': compare(online[n]['first'], online[n]['again']), 'cached_BB': compare(first, again),
             'online_vs_cached': compare(online[n]['first'], first)}
        r['pass'] = r['online_vs_cached']['grad_rel_l2'] <= 1e-2 and r['online_vs_cached']['grad_cosine'] >= 0.999
        rows.append(r)
        print(sid, json.dumps(r['online_vs_cached']), r['pass'], flush=True)
    result = {'adapter': str(ADAPTER), 'torch': torch.__version__, 'gpu': torch.cuda.get_device_name(), 'attn': L.ATTN,
              'criterion': {'grad_rel_l2_max': 1e-2, 'grad_cosine_min': 0.999}, 'online_peak_alloc_gib': round(alloc_online, 3),
              'samples': rows, 'all_pass': all(r['pass'] for r in rows)}
    Path(out).write_text(json.dumps(result, indent=1))
    print('all_pass', result['all_pass'])


main(*sys.argv[1:4])
