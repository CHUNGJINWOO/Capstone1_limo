"""[d48] Phase 7A: 실제 LoRA 가 붙은 Action Expert 에서 '공식 온라인 경로'와 '캐시 경로'의 update 1회를 비교한다.

알고리즘 원리
  관측(영상 이력 + 명령)은 백본을 한 번 지나 층별 K/V(회전 위치 적용 후)와 next_position 을 만든다. Action Expert 는
  이 두 가지만 읽는다. 백본이 동결이면 학습 중 변하지 않으므로 미리 저장해 둘 수 있다 -> 그 최적화가 gradient·AdamW
  결과를 바꾸지 않는지가 이 시험의 질문이다.
  손실: z_t = t*a + (1-t)*eps,  loss = mean((v(z_t,t) - (a - eps))^2)  (FP32), a 는 [전방 m, 왼쪽 m, yaw rad]를
  embodiment 평균·표준편차로 정규화한 값(현재 프레임 몸체 좌표, x 전방·y 왼쪽·yaw 왼쪽 +).
수치 정밀도
  gpu 모드: base 는 BF16, LoRA A/B 는 FP32, SDPA. cpu 모드: 두 경로 모두 FP32(저장된 BF16 가중치를 FP32 로 올림).
판정 기준은 PLAN_7A.md(실행 전 고정)를 그대로 옮긴 CRIT 이다.

사용: (d45 env) python parity7a.py <gpu|cpu> <새 출력 폴더>
"""
import copy
import gc
import hashlib
import json
import math
import os
import resource
import sys
import time
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import d48lib as K                      # noqa: E402
from d48lib import L, guard             # noqa: E402
from alpamayo2_edge_robotics.models.expert import ActionInputs                 # noqa: E402
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes, WaypointCollator   # noqa: E402
from alpamayo2edge_robotics_sft.models.trainable import CONDITIONING_KEYS, PROMPT_KEYS, TrainableAlpamayo2EdgeRobotics  # noqa: E402
from peft import LoraConfig, inject_adapter_in_model                            # noqa: E402

D45 = K.ROOT / 'local_data/d45_alpamayo_T3k1'
V2 = D45 / 'limo1205_v2'
ADAPTER = D45 / 'adapters/limo1205_v2/adapter_step01000.safetensors'
RESUME = D45 / 'adapters/limo1205_v2/resume_step01000.pt'
STILL = K.BIG / 'prepared/still_uvc'
FIXTURES = [('f1_straight', 'train_manual', 'field1205_manual9_00374', 0), ('f6_left', 'train_manual', 'field1205_manual9_00516', 5),
            ('inplace', 'train_manual', 'field1205_manual9_00207', 4), ('f6_right', 'train_manual', 'field1205_manual2_00176', 5),
            ('stop_still', 'still_uvc', '151337_CHECK_arrive_still0', 0)]
HP = dict(lr=3e-4, betas=(0.9, 0.95), eps=1e-8, weight_decay=0.01)
CRIT = {'gpu': dict(velocity=1e-3, loss_rel=1e-3, grad_l2=1e-2, grad_cos=0.999, tensor_l2=5e-2, norm_rel=1e-2, m=1e-2, v=2e-2,
                    delta_l2=2e-2, delta_cos=0.999, sample=5e-3, kv=0.0),
        'cpu': dict(velocity=1e-5, loss_rel=1e-6, grad_l2=1e-5, grad_cos=0.99999, tensor_l2=1e-4, norm_rel=1e-5, m=1e-5, v=2e-5,
                    delta_l2=1e-4, delta_cos=0.99999, sample=1e-5, kv=1e-6)}


def sha(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def trainable(module):
    return [(n, p) for n, p in module.named_parameters() if p.requires_grad]


def flat(tensors):
    return torch.cat([t.detach().double().cpu().flatten() for t in tensors])


def set_state(module, state_name):
    """S0 = B=0 인 새 LoRA(seed 43 의 A), S1 = L step1000 가중치. 두 경로에 같은 텐서를 복사한다."""
    params = dict(trainable(module))
    source = SOURCE[state_name]
    assert set(params) == set(source)
    with torch.no_grad():
        for n, p in params.items():
            p.copy_(source[n].to(p.device, p.dtype))


SOURCE = {}


def update(module, micro, opt_state, sampler):
    """micro(손실을 돌려주는 함수 목록)로 accumulation·clip·AdamW 1회. 중간값을 모아 돌려주고 가중치는 원복한다."""
    named = trainable(module)
    params = [p for _, p in named]
    before = [p.detach().clone() for p in params]
    optimizer = torch.optim.AdamW(params, **HP)
    if opt_state is not None:
        optimizer.load_state_dict(copy.deepcopy(opt_state))
        for group in optimizer.param_groups:               # 저장된 cosine 말단 LR 대신 시험 LR
            group.update(HP)
    for p in module.parameters():
        p.grad = None
    losses = []
    for f in micro:
        loss = f()
        (loss / len(micro)).backward()
        losses.append(loss.item())
    frozen_grad = sum(p.grad is not None for p in module.parameters() if not p.requires_grad)
    grads = [torch.zeros_like(p) if p.grad is None else p.grad for p in params]
    missing = sum(p.grad is None for p in params)
    raw = [g.detach().double().cpu().flatten().clone() for g in grads]
    pre = torch.nn.utils.clip_grad_norm_(params, 1.0).item()
    post = flat([p.grad for p in params])
    optimizer.step()
    state = [optimizer.state[p] for p in params]
    out = {'loss': float(np.mean(losses)), 'frozen_with_grad': frozen_grad, 'grad_missing': missing,
           'raw': raw, 'pre_norm': pre, 'post_norm': post.norm().item(),
           'step': sorted({float(s['step']) for s in state}), 'm': flat([s['exp_avg'] for s in state]), 'v': flat([s['exp_avg_sq'] for s in state]),
           'delta': flat([p.detach() - b for p, b in zip(params, before)]),
           'weights_sha': hashlib.sha256(flat(params).numpy().tobytes()).hexdigest(),
           'A_grad_max': max(g.abs().max().item() for (n, _), g in zip(named, raw) if 'lora_A' in n),
           'B_grad_max': max(g.abs().max().item() for (n, _), g in zip(named, raw) if 'lora_B' in n)}
    out['sample'] = sampler().double().cpu() if sampler else None
    with torch.no_grad():
        for p, b in zip(params, before):
            p.copy_(b)
            p.grad = None
    return out


def vec(a, b):
    na, nb = a.norm().item(), b.norm().item()
    return {'ref_norm': na, 'test_norm': nb, 'max_abs_diff': (a - b).abs().max().item(),
            'mean_abs_diff': (a - b).abs().mean().item(),
            'rel_l2': ((a - b).norm().item() / na) if na > 0 else (0.0 if nb == 0 else float('inf')),
            'cosine': (torch.dot(a, b).item() / (na * nb)) if na > 0 and nb > 0 else None}


def compare(ref, test):
    g_ref, g_test = torch.cat(ref['raw']), torch.cat(test['raw'])
    per = [((x - y).norm() / x.norm()).item() for x, y in zip(ref['raw'], test['raw']) if x.norm().item() >= 1e-6]
    big = g_ref.abs() > 1e-8
    out = {'loss_ref': ref['loss'], 'loss_test': test['loss'], 'loss_rel': abs(ref['loss'] - test['loss']) / max(abs(ref['loss']), 1e-30),
           'grad': vec(g_ref, g_test), 'tensor_rel_l2_worst': max(per) if per else None, 'tensors_judged': len(per),
           'pre_norm': [ref['pre_norm'], test['pre_norm']], 'pre_norm_rel': abs(ref['pre_norm'] - test['pre_norm']) / max(ref['pre_norm'], 1e-30),
           'post_norm': [ref['post_norm'], test['post_norm']], 'step': [ref['step'], test['step']],
           'exp_avg': vec(ref['m'], test['m']), 'exp_avg_sq': vec(ref['v'], test['v']), 'delta': vec(ref['delta'], test['delta']),
           'delta_sign_disagree_where_grad_gt_1e-8': int((torch.sign(ref['delta'][big]) != torch.sign(test['delta'][big])).sum()),
           'grad_gt_1e-8': int(big.sum()), 'weights_equal_after_update': ref['weights_sha'] == test['weights_sha']}
    if ref['sample'] is not None and test['sample'] is not None:
        out['sample_max_abs_diff'] = (ref['sample'] - test['sample']).abs().max().item()
    return out


def judge(c, crit):
    def zero_ok(v, l2, cos):
        return v['rel_l2'] <= l2 and (v['cosine'] is None and v['max_abs_diff'] == 0 or v['cosine'] is not None and v['cosine'] >= cos)
    checks = {'loss': c['loss_rel'] <= crit['loss_rel'], 'grad': zero_ok(c['grad'], crit['grad_l2'], crit['grad_cos']),
              'tensor': c['tensor_rel_l2_worst'] is None or c['tensor_rel_l2_worst'] <= crit['tensor_l2'],
              'norm': c['pre_norm_rel'] <= crit['norm_rel'], 'step': c['step'][0] == c['step'][1],
              'exp_avg': c['exp_avg']['rel_l2'] <= crit['m'], 'exp_avg_sq': c['exp_avg_sq']['rel_l2'] <= crit['v'],
              'delta': zero_ok(c['delta'], crit['delta_l2'], crit['delta_cos']),
              'sample': c.get('sample_max_abs_diff', 0) <= crit['sample']}
    return checks


def main(mode, out):
    out = Path(out)
    out.mkdir(parents=True)
    guard.DEADLINE = time.time() + 5400
    guard.check()
    device = 'cuda' if mode == 'gpu' else 'cpu'
    dtype = torch.bfloat16 if mode == 'gpu' else torch.float32
    torch.set_num_threads(8)
    crit = CRIT[mode]
    names = [f[0] for f in FIXTURES] if mode == 'gpu' else ['f1_straight', 'f6_left']
    fixtures = [f for f in FIXTURES if f[0] in names]
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    res = {'mode': mode, 'criteria': crit, 'hp': HP, 'torch': torch.__version__, 'attn': L.ATTN, 'adapter_sha256': sha(ADAPTER),
           'resume_sha256': sha(RESUME), 'gpu': torch.cuda.get_device_name() if mode == 'gpu' else None,
           'tf32_matmul': torch.backends.cuda.matmul.allow_tf32, 'fixtures': {}}
    resume = torch.load(RESUME, map_location='cpu', weights_only=True)
    from safetensors.torch import load_file
    adapter = load_file(str(ADAPTER))
    res['resume_lora_equals_adapter'] = all(torch.equal(resume['lora'][n], adapter[n]) for n in adapter)

    sets = {s: PreparedEpisodes(V2 / 'prepared' / s if s != 'still_uvc' else STILL, last_row_extra_copies=0) for s in {f[1] for f in fixtures}}

    # ---------------- A: 온라인(공식) ----------------
    t0 = time.monotonic()
    model = TrainableAlpamayo2EdgeRobotics.from_pretrained(checkpoint, dtype=dtype, attn_implementation=L.ATTN).to(device).eval()
    model.requires_grad_(False)
    res['online_load_s'] = round(time.monotonic() - t0, 1)
    res['dropout_modules_p_gt_0'] = [n for n, m in model.named_modules() if isinstance(m, torch.nn.Dropout) and m.p > 0]
    res['attention_dropout_config'] = {k: getattr(c, 'attention_dropout', None) for k, c in
                                       (('expert', model.config.expert_config),)}
    collator = WaypointCollator(checkpoint, model.config, 'indoor')
    torch.manual_seed(43)
    inject_adapter_in_model(LoraConfig(r=8, lora_alpha=8, target_modules=L.LORA_PATTERN, lora_dropout=0.0, bias='none'), model.expert)
    for n, p in model.expert.named_parameters():
        p.requires_grad_('lora_' in n)
        if 'lora_' in n:
            p.data = p.data.float()
    # S0 의 A 는 캐시 경로의 L.add_lora(seed 43)가 만드는 값과 같아야 하므로 CPU 에서 한 번 만들어 둘 다에 복사한다.
    reference = L.CachedExpert(checkpoint, device='cpu')
    torch.manual_seed(43)
    L.add_lora(reference.expert, rank=8, alpha=8, seed=43)
    SOURCE['S0'] = L.lora_state(reference.expert)
    SOURCE['S1'] = adapter
    cached_expert_digest_cpu = L.state_digest(reference.expert)
    del reference
    gc.collect()
    order = [n for n, _ in trainable(model.expert)]
    assert len(order) == 224 and [tuple(dict(trainable(model.expert))[n].shape) for n in order] == \
        [tuple(resume['optimizer']['state'][i]['exp_avg'].shape) for i in range(224)]
    res['expert_base_digest_online_equals_cached'] = L.state_digest(model.expert) == cached_expert_digest_cpu if mode == 'gpu' else \
        'cpu 모드는 dtype 이 달라 digest 비교 대신 같은 BF16 파일에서 올림'
    frozen_before = L.state_digest(model)

    data, online = {}, {}
    for n, (fx, split, episode, row) in enumerate(fixtures):
        ds = sets[split]
        index = next(i for i in range(len(ds)) if ds.episodes[int(ds.samples[i][0])]['episode_id'] == episode and int(ds.samples[i][1]) == row)
        batch = {k: v.to(device) for k, v in collator([ds[index]]).items()}
        t, noise = L.draw_flow(torch.zeros(1, 8, 3), torch.Generator().manual_seed(700 + n))
        data[fx] = {'split': split, 'sid': f'{episode}_r{row}', 'ds': ds, 'index': index, 'batch': batch, 't': t.to(device), 'noise': noise.to(device)}

    def online_inputs(batch):
        return {k: batch[k] for k in PROMPT_KEYS}, ActionInputs(**{k: batch[k] for k in CONDITIONING_KEYS})

    def online_probe(fx, store):
        d = data[fx]
        inputs, ai = online_inputs(d['batch'])
        mean = torch.tensor(model.config.action_mean, dtype=torch.float32, device=device)[ai.embodiment_id][:, None, :]
        std = torch.tensor(model.config.action_std, dtype=torch.float32, device=device)[ai.embodiment_id][:, None, :]
        zt = d['t'] * ((d['batch']['waypoints'] - mean) / std) + (1 - d['t']) * d['noise']
        traces = {}
        hooks = []
        for i, layer in enumerate(model.expert.expert.layers):
            for key, module in ((f'{i:02d}.o_proj', layer.self_attn.o_proj), (f'{i:02d}.fc2', layer.mlp.fc2)):
                hooks.append(module.register_forward_hook(lambda m, a, o, key=key: traces.__setitem__(key, o.detach().double().cpu())))
        with torch.no_grad():
            prefix, nxt = model._encode_observation(inputs)
            velocity = model._velocity(zt, d['t'], ai, prefix, nxt)
        for h in hooks:
            h.remove()
        store.update({'zt': zt, 'velocity': velocity.double().cpu(), 'trace': traces, 'next_position': nxt.cpu(),
                      'cu': prefix.cu_seqlens.cpu(), 'kv': [(k.cpu(), v.cpu()) for k, v in prefix.keys_values],
                      'ai': {k: getattr(ai, k).cpu() for k in CONDITIONING_KEYS}})

    def online_micro(fx):
        d = data[fx]
        return lambda: model(**d['batch'], flow_time=d['t'], noise=d['noise']).loss

    def online_sampler(fx):
        inputs, ai = online_inputs(data[fx]['batch'])
        return lambda: type(model).__mro__[1].sample_actions(model, inputs, ai, generator=torch.Generator(device=device).manual_seed(7))

    states = (('S0', None), ('S1', resume['optimizer']))
    for fx in data:
        online[fx] = {'probe': {}}
        for state, opt in states:
            set_state(model.expert, state)
            probe = {}
            online_probe(fx, probe)
            again = {}
            online_probe(fx, again)
            probe['kv_AA_max'] = max(max((a - c).abs().max().item(), (b - d_).abs().max().item()) for (a, b), (c, d_) in zip(probe['kv'], again['kv']))
            probe['velocity_AA_max'] = (probe['velocity'] - again['velocity']).abs().max().item()
            del again
            # prefix 는 동결 백본만의 함수라 LoRA 상태가 달라도 같다. 같음을 확인한 경우에만 한 벌만 보관한다(CPU RAM 절약).
            if 'S0' in online[fx] and all(torch.equal(x, y) and torch.equal(z, w) for (x, z), (y, w) in zip(probe['kv'], online[fx]['S0']['probe']['kv'])):
                probe['kv'] = online[fx]['S0']['probe']['kv']
                probe['kv_same_as_S0'] = True
            online[fx][state] = {'probe': probe, 'first': update(model.expert, [online_micro(fx)], opt, online_sampler(fx)),
                                 'again': update(model.expert, [online_micro(fx)], opt, online_sampler(fx))}
            if state == 'S1' and fx == 'f6_left':
                model.train()
                online[fx]['train_mode'] = update(model.expert, [online_micro(fx)], opt, None)
                model.eval()
            print('online', fx, state, online[fx][state]['first']['loss'], flush=True)
        guard.check()

    # accum 4: 공식은 B=4 packed(패딩 batch) 한 번
    group = [f[0] for f in fixtures if f[1] == 'train_manual'][:4]
    accum = None
    if len(group) == 4:
        set_state(model.expert, 'S1')
        try:
            batch = {k: v.to(device) for k, v in collator([data[f]['ds'][data[f]['index']] for f in group]).items()}
            t = torch.cat([data[f]['t'] for f in group])
            noise = torch.cat([data[f]['noise'] for f in group])
            accum = {'packed': update(model.expert, [lambda: model(**batch, flow_time=t, noise=noise).loss], resume['optimizer'], None),
                     'micro': update(model.expert, [online_micro(f) for f in group], resume['optimizer'], None)}
            res['accum4_online_B4'] = 'OK'
        except torch.cuda.OutOfMemoryError as error:
            torch.cuda.empty_cache()
            res['accum4_online_B4'] = f'CUDA_OOM: {str(error)[:200]}'
            accum = {'micro': update(model.expert, [online_micro(f) for f in group], resume['optimizer'], None)}

    # 캐시에 없는 정지 표본은 같은 코드로 인코딩 -> 파일 저장 -> 재로딩(파일 왕복 시험). CPU 모드는 FP32 prefix 를 새로 만든다.
    fresh = out / 'cache'
    fresh.mkdir()
    for fx, d in data.items():
        if mode == 'cpu' or d['split'] == 'still_uvc':
            one = collator([d['ds'][d['index']]])
            item, meta = L.encode_to_item(model, one)
            sample = d['ds'][d['index']]
            meta.update({'goal': sample['goal'], 'frame_indices': sample['frame_indices'],
                         'rgb_sha256': [hashlib.sha256(f.tobytes()).hexdigest() for f in sample['frames']]})
            path = fresh / f"{d['sid']}.safetensors"
            L.save_item(path, item, meta)
            d['cache'], d['cache_kind'] = path, 'fresh(저장 후 재로딩)'
        else:
            d['cache'], d['cache_kind'] = V2 / 'cache' / d['split'] / f"{d['sid']}.safetensors", 'L 학습에 쓴 기존 파일'

    res['backbone_with_grad'] = sum(p.grad is not None for n, p in model.named_parameters() if not n.startswith('expert.'))
    res['online_frozen_digest_unchanged'] = L.state_digest(model) == frozen_before
    if mode == 'gpu':
        res['online_peak_alloc_gib'] = round(torch.cuda.max_memory_allocated() / 1024**3, 3)
        res['online_peak_reserved_gib'] = round(torch.cuda.max_memory_reserved() / 1024**3, 3)
    res['online_max_rss_gib'] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024**2, 2)
    for d in data.values():
        d['batch_cpu'] = {k: v.cpu() for k, v in d.pop('batch').items()}
    del model
    gc.collect()
    if mode == 'gpu':
        torch.cuda.empty_cache()
        torch.cuda.reset_peak_memory_stats()

    # ---------------- B: 캐시 경로 ----------------
    expert = L.CachedExpert(checkpoint, device=device)
    if mode == 'cpu':
        expert.expert.float()
    torch.manual_seed(43)
    L.add_lora(expert.expert, rank=8, alpha=8, seed=43)
    expert.expert.to(device)
    assert [n for n, _ in trainable(expert.expert)] == order
    cached_before = L.state_digest(expert)

    def cached(fx, path=None):
        item, meta = L.load_item(path or data[fx]['cache'])
        return item, meta, L.collate_items([item], device)

    def cached_micro(fx, path=None, shift=0):
        d = data[fx]
        item, _, (prefix, nxt, ai, way) = cached(fx, path)
        if 'waypoints' not in item or path is not None:
            way = d['batch_cpu']['waypoints'].to(device)
        if path is not None:                               # 음성 대조: prefix 만 남의 것, 조건은 자기 것
            ai = cached(fx)[2][2]
        return lambda: expert.loss(prefix, nxt + shift, ai, way, d['t'], d['noise']).mean()

    for fx, d in data.items():
        entry = {'cache_kind': d['cache_kind'], 'cache_sha256': sha(d['cache'])}
        item, meta, (prefix, nxt, ai, way) = cached(fx)
        entry['tokens'], entry['frames'] = meta['tokens'], len(meta['frame_indices'])
        batch = d['batch_cpu']
        entry['provenance'] = {'input_ids_sha_equal': meta['input_ids_sha256'] == L.tensor_sha(batch['input_ids']),
                               'pixel_sha_equal': meta['pixel_values_sha256'] == L.tensor_sha(batch['pixel_values']),
                               'grid_equal': meta['image_grid_thw'] == batch['image_grid_thw'].tolist(),
                               'rgb_sha_equal': meta['rgb_sha256'] == [hashlib.sha256(f.tobytes()).hexdigest() for f in d['ds'][d['index']]['frames']],
                               'goal_equal': meta['goal'] == d['ds'][d['index']]['goal'],
                               'waypoints_equal': 'waypoints' not in item or torch.equal(item['waypoints'], batch['waypoints'].float()),
                               'conditioning_equal': all(torch.equal(item[k], batch[k]) for k in CONDITIONING_KEYS),
                               'attention_mask_all_valid_tokens': int(batch['attention_mask'].sum()) == meta['tokens']}
        for state, opt in states:
            o = online[fx][state]
            probe = o['probe']
            kv_diff = [max((item['kv'][i, 0] - probe['kv'][i][0]).abs().float().max().item(), (item['kv'][i, 1] - probe['kv'][i][1]).abs().float().max().item())
                       for i in range(L.LAYERS)]
            set_state(expert.expert, state)
            traces, hooks = {}, []
            for i, layer in enumerate(expert.expert.expert.layers):
                for key, module in ((f'{i:02d}.o_proj', layer.self_attn.o_proj), (f'{i:02d}.fc2', layer.mlp.fc2)):
                    hooks.append(module.register_forward_hook(lambda m, a, o_, key=key: traces.__setitem__(key, o_.detach().double().cpu())))
            with torch.no_grad():
                velocity = expert._velocity(probe['zt'], d['t'], ai, prefix, nxt)
            for h in hooks:
                h.remove()
            first_diff = next((k for k in sorted(traces) if not torch.equal(traces[k], probe['trace'][k])), None)
            run1 = update(expert.expert, [cached_micro(fx)], opt, lambda: expert.sample(prefix, nxt, ai, seed=7))
            run2 = update(expert.expert, [cached_micro(fx)], opt, lambda: expert.sample(prefix, nxt, ai, seed=7))
            r = {'dtype_kv': [str(item['kv'].dtype), str(probe['kv'][0][0].dtype)], 'shape_kv_equal': item['kv'].shape[2:] == probe['kv'][0][0].shape,
                 'kv_max_abs_diff': max(kv_diff), 'kv_first_diff_layer': next((i for i, v in enumerate(kv_diff) if v > 0), None),
                 'kv_AA_max': probe['kv_AA_max'], 'next_position_equal': torch.equal(item['next_position'], probe['next_position']),
                 'cu_seqlens_equal': torch.equal(prefix.cu_seqlens.cpu(), probe['cu']),
                 'conditioning_equal': all(torch.equal(getattr(ai, k).cpu(), probe['ai'][k]) for k in CONDITIONING_KEYS),
                 'trace_points': len(traces), 'trace_first_unequal': first_diff,
                 'trace_max_abs_diff': max((traces[k] - probe['trace'][k]).abs().max().item() for k in traces) if traces else None,
                 'velocity_max_abs_diff': (velocity.double().cpu() - probe['velocity']).abs().max().item(),
                 'velocity_AA_max': probe['velocity_AA_max'],
                 'AA': compare(o['first'], o['again']), 'BB': compare(run1, run2), 'AB': compare(o['first'], run1),
                 'frozen_with_grad': [o['first']['frozen_with_grad'], run1['frozen_with_grad']],
                 'grad_missing': [o['first']['grad_missing'], run1['grad_missing']],
                 'A_grad_max': [o['first']['A_grad_max'], run1['A_grad_max']], 'B_grad_max': [o['first']['B_grad_max'], run1['B_grad_max']]}
            checks = judge(r['AB'], crit)
            checks['kv'] = r['kv_max_abs_diff'] <= (crit['kv'] if mode == 'cpu' else 2 * r['kv_AA_max'])
            checks['structure'] = r['next_position_equal'] and r['cu_seqlens_equal'] and r['conditioning_equal'] and r['shape_kv_equal'] and \
                all(entry['provenance'].values())
            checks['velocity'] = r['velocity_max_abs_diff'] <= crit['velocity']
            checks['frozen_no_grad'] = r['frozen_with_grad'] == [0, 0]
            if state == 'S0':                              # B=0 이면 A 의 gradient 는 수학적으로 0
                checks['S0_A_grad_zero'] = r['A_grad_max'] == [0.0, 0.0]
            half = {k: (v if k.endswith('cos') else v / 2) for k, v in crit.items()}
            floors = [judge(r[key], half) for key in ('AA', 'BB')]
            floors[0]['velocity'] = r['velocity_AA_max'] <= half['velocity']
            items = {k: 'INCONCLUSIVE' if not all(f.get(k, True) for f in floors) else 'PASS' if v else 'FAIL' for k, v in checks.items()}
            r['items'] = items
            r['verdict'] = 'FAIL' if 'FAIL' in items.values() else 'INCONCLUSIVE' if 'INCONCLUSIVE' in items.values() else 'PASS'
            entry[state] = r
            print('cached', fx, state, r['verdict'], 'grad_rel', r['AB']['grad']['rel_l2'], 'delta_rel', r['AB']['delta']['rel_l2'],
                  'kv', r['kv_max_abs_diff'], {k: v for k, v in items.items() if v != 'PASS'}, flush=True)
        if 'train_mode' in online[fx]:
            c = compare(online[fx]['S1']['first'], online[fx]['train_mode'])
            entry['online_train_vs_eval'] = {'grad_rel_l2': c['grad']['rel_l2'], 'loss_rel': c['loss_rel']}
        res['fixtures'][fx] = entry
        guard.check()

    # 음성 대조: 다른 표본의 prefix, next_position + 1
    a, b = [f[0] for f in fixtures][:2]
    set_state(expert.expert, 'S1')
    wrong = update(expert.expert, [cached_micro(a, data[b]['cache'])], resume['optimizer'], None)
    shifted = update(expert.expert, [cached_micro(a, None, 1)], resume['optimizer'], None)
    res['negative_wrong_prefix_grad_rel_l2'] = compare(online[a]['S1']['first'], wrong)['grad']['rel_l2']
    res['negative_next_position_plus1_grad_rel_l2'] = compare(online[a]['S1']['first'], shifted)['grad']['rel_l2']
    res['negative_detected'] = res['negative_wrong_prefix_grad_rel_l2'] > crit['grad_l2']

    if accum:
        set_state(expert.expert, 'S1')
        mine = update(expert.expert, [cached_micro(f) for f in group], resume['optimizer'], None)
        res['accum4'] = {'fixtures': group}
        for key, ref in accum.items():
            c = compare(ref, mine)
            checks = judge(c, crit)
            res['accum4'][f'online_{key}_vs_cached_micro'] = {'compare': c, 'checks': checks, 'verdict': 'PASS' if all(checks.values()) else 'FAIL'}
            print('accum4', key, res['accum4'][f'online_{key}_vs_cached_micro']['verdict'], c['grad']['rel_l2'], c['delta']['rel_l2'], flush=True)

    res['cached_frozen_digest_unchanged'] = L.state_digest(expert) == cached_before
    res['adapter_sha256_after'], res['resume_sha256_after'] = sha(ADAPTER), sha(RESUME)
    if mode == 'gpu':
        res['cached_peak_alloc_gib'] = round(torch.cuda.max_memory_allocated() / 1024**3, 3)
        res['cached_peak_reserved_gib'] = round(torch.cuda.max_memory_reserved() / 1024**3, 3)
    if mode == 'cpu':
        torch.manual_seed(1)
        official = TrainableAlpamayo2EdgeRobotics.draw_flow(torch.zeros(400000, 8, 3))[0].flatten().double().numpy()
        ours = L.draw_flow(torch.zeros(400000, 8, 3), torch.Generator().manual_seed(2))[0].flatten().double().numpy()
        q = [0.01, 0.1, 0.25, 0.5, 0.75, 0.9, 0.99]
        res['flow_time_distribution'] = {'quantiles': q, 'official': np.quantile(official, q).round(4).tolist(), 'ours': np.quantile(ours, q).round(4).tolist(),
                                         'max_abs_quantile_diff': float(np.abs(np.quantile(official, q) - np.quantile(ours, q)).max())}
    verdicts = [e[s]['verdict'] for e in res['fixtures'].values() for s in ('S0', 'S1')]
    res['summary'] = {v: verdicts.count(v) for v in ('PASS', 'FAIL', 'INCONCLUSIVE')}
    res['wall_s'] = round(time.monotonic() - t0, 1)
    res['max_rss_gib'] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024**2, 2)
    res['resources_after'] = guard.snapshot()
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('summary', res['summary'], 'negative_detected', res['negative_detected'], flush=True)


main(*sys.argv[1:3])
