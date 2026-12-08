"""[d45] 공식 온라인 경로와 캐시 경로의 수치 일치 검사(Phase 3-B).

같은 샘플, 같은 flow time·noise에 대해
  A. 공식 TrainableAlpamayo2EdgeRobotics.forward (영상+명령부터 손실까지)
  B. 디스크에서 읽은 prefix 캐시 + CachedExpert.loss
의 손실·속도장·Expert gradient, 그리고 공식 sample_actions와 CachedExpert.sample의 경로를 비교한다.
음성 대조: 다른 샘플의 캐시를 쓰면 결과가 달라져야 한다(검사가 차이를 실제로 잡는지 확인).

사용: python parity.py <prepared 폴더> <그 폴더의 캐시> <출력.json>
"""
import gc
import json
import math
import os
import sys
from pathlib import Path

import torch
from alpamayo2_edge_robotics.models.expert import ActionInputs
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes, WaypointCollator
from alpamayo2edge_robotics_sft.models.trainable import CONDITIONING_KEYS, PROMPT_KEYS, TrainableAlpamayo2EdgeRobotics

import d45lib as L

GRAD_KEYS = ['expert.layers.0.self_attn.q_proj.weight', 'expert.layers.27.self_attn.o_proj.weight']


def main(prepared, cache, out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    ds = PreparedEpisodes(prepared, last_row_extra_copies=0)
    model = TrainableAlpamayo2EdgeRobotics.from_pretrained(checkpoint, dtype=torch.bfloat16, attn_implementation=L.ATTN).cuda().eval()
    collator = WaypointCollator(checkpoint, model.config, 'indoor')
    model.requires_grad_(False)
    for name in GRAD_KEYS:
        model.expert.get_parameter(name).requires_grad_(True)
    picks = [0, 1, 3, 5, 6, len(ds) - 1]          # 이력 1~6프레임이 섞이도록
    online = []
    for n, i in enumerate(picks):
        batch = collator([ds[i]])
        batch = {k: v.cuda() for k, v in batch.items()}
        generator = torch.Generator().manual_seed(100 + n)
        t, noise = L.draw_flow(torch.zeros(1, 8, 3), generator)
        t, noise = t.cuda(), noise.cuda()
        model.zero_grad(set_to_none=True)
        loss = model(**batch, flow_time=t, noise=noise).loss
        loss.backward()
        grads = {k: model.expert.get_parameter(k).grad.detach().float().cpu() for k in GRAD_KEYS}
        with torch.no_grad():
            inputs = {k: batch[k] for k in PROMPT_KEYS}
            action_inputs = ActionInputs(**{k: batch[k] for k in CONDITIONING_KEYS})
            prefix, next_position = model._encode_observation(inputs)
            velocity = model._velocity(noise, t, action_inputs, prefix, next_position).float().cpu()
            sampled = type(model).__mro__[1].sample_actions(model, inputs, action_inputs,
                                                            generator=torch.Generator(device='cuda').manual_seed(7)).cpu()
        online.append(dict(loss=loss.item(), velocity=velocity, sampled=sampled, grads=grads, t=t.cpu(), noise=noise.cpu(),
                           next_position=next_position.cpu()))
        del batch, prefix, loss
    del model
    gc.collect()
    torch.cuda.empty_cache()

    expert = L.CachedExpert(checkpoint)
    for name in GRAD_KEYS:
        expert.expert.get_parameter(name).requires_grad_(True)
    rows = []
    items = []
    for n, i in enumerate(picks):
        episode, row = (int(v) for v in ds.samples[i])
        sid = f"{ds.episodes[episode]['episode_id']}_r{row}"
        item, meta = L.load_item(Path(cache) / f'{sid}.safetensors')
        items.append(item)
        o = online[n]
        prefix, next_position, action_inputs, waypoints = L.collate_items([item], 'cuda')
        t, noise = o['t'].cuda(), o['noise'].cuda()
        expert.zero_grad(set_to_none=True)
        loss = expert.loss(prefix, next_position, action_inputs, waypoints, t, noise).mean()
        loss.backward()
        with torch.no_grad():
            velocity = expert._velocity(noise, t, action_inputs, prefix, next_position).float().cpu()
            sampled = expert.sample(prefix, next_position, action_inputs, seed=7).cpu()
        rows.append({'sample': sid, 'tokens': meta['tokens'], 'frames': len(meta['frame_indices']),
                     'loss_online': o['loss'], 'loss_cached': loss.item(), 'loss_abs_diff': abs(o['loss'] - loss.item()),
                     'velocity_max_abs_diff': (velocity - o['velocity']).abs().max().item(),
                     'sample_max_abs_diff': (sampled - o['sampled']).abs().max().item(),
                     'next_position_equal': bool(torch.equal(next_position.cpu(), o['next_position'])),
                     'grad_max_abs_diff': max((expert.expert.get_parameter(k).grad.float().cpu() - o['grads'][k]).abs().max().item() for k in GRAD_KEYS),
                     'grad_max_abs': max(o['grads'][k].abs().max().item() for k in GRAD_KEYS)})
    # packed 배치(B=3, 길이가 다른 행)와 단일 샘플의 일치
    with torch.no_grad():
        prefix, next_position, action_inputs, waypoints = L.collate_items(items[:3], 'cuda')
        t = torch.cat([online[k]['t'] for k in range(3)]).cuda()
        noise = torch.cat([online[k]['noise'] for k in range(3)]).cuda()
        batched = expert.loss(prefix, next_position, action_inputs, waypoints, t, noise).tolist()
        # 음성 대조: 0번 정답·잡음에 마지막 샘플의 prefix를 연결
        wrong = dict(items[0])
        wrong['kv'], wrong['next_position'] = items[-1]['kv'], items[-1]['next_position']
        prefix, next_position, action_inputs, _ = L.collate_items([wrong], 'cuda')
        velocity = expert._velocity(online[0]['noise'].cuda(), online[0]['t'].cuda(), action_inputs, prefix, next_position).float().cpu()
    result = {'torch': torch.__version__, 'gpu': torch.cuda.get_device_name(), 'attn': L.ATTN, 'samples': rows,
              'batch3_loss': batched, 'batch3_vs_single_max_abs_diff': max(abs(batched[k] - rows[k]['loss_cached']) for k in range(3)),
              'negative_control_velocity_max_abs_diff': (velocity - online[0]['velocity']).abs().max().item()}
    Path(out).write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:4])
