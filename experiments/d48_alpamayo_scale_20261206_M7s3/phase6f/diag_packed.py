"""[d48] accum 4 에서 '공식 B>1 packed' 와 'B=1 반복'의 손실이 다른 원인을 처음 어긋나는 층까지 추적한다(update 없음).

원리: 공식 학습은 여러 표본을 padding 한 batch 로 만들고, 유효 토큰만 이어 붙여(packed) 행 경계(cu_seqlens)로 attention 을 나눈다.
캐시 경로는 표본별로 만든 prefix 를 같은 방식으로 이어 붙인다. 따라서 packed 인코딩의 행별 결과가 단독 인코딩과 같아야 한다.
비교 순서: 영상 특징(vision tower) -> 회전 위치(next_position) -> 층별 K/V -> Expert velocity -> 행별 loss.
판별: FP32(cpu)에서 차이가 반올림 수준(~1e-5 이하)으로 줄면 batch 크기에 따른 부동소수점 연산 순서 차이,
     FP32 에서도 크면 batch 처리 논리의 차이이다.
사용: (d45 env) python diag_packed.py <gpu|cpu> <새 출력.json>
"""
import gc
import json
import os
import sys
import time
from pathlib import Path

import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import d48lib as K                      # noqa: E402
from d48lib import L, guard             # noqa: E402
from alpamayo2_edge_robotics.models.expert import ActionInputs                      # noqa: E402
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes, WaypointCollator   # noqa: E402
from alpamayo2edge_robotics_sft.models.trainable import CONDITIONING_KEYS, PROMPT_KEYS, TrainableAlpamayo2EdgeRobotics  # noqa: E402

V2 = K.ROOT / 'local_data/d45_alpamayo_T3k1/limo1205_v2/prepared/train_manual'
ROWS = [('field1205_manual9_00374', 0), ('field1205_manual9_00516', 5), ('field1205_manual9_00207', 4), ('field1205_manual2_00176', 5)]


def diff(a, b):
    a, b = a.double(), b.double()
    return {'max_abs': (a - b).abs().max().item(), 'rel_l2': ((a - b).norm() / b.norm().clamp_min(1e-30)).item()}


def main(mode, out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    guard.DEADLINE = time.time() + 1800
    guard.check()
    device = 'cuda' if mode == 'gpu' else 'cpu'
    torch.set_num_threads(8)
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    model = TrainableAlpamayo2EdgeRobotics.from_pretrained(checkpoint, dtype=torch.bfloat16 if mode == 'gpu' else torch.float32,
                                                           attn_implementation=L.ATTN).to(device).eval().requires_grad_(False)
    collator = WaypointCollator(checkpoint, model.config, 'indoor')
    ds = PreparedEpisodes(V2, last_row_extra_copies=0)
    index = {(ds.episodes[int(ds.samples[i][0])]['episode_id'], int(ds.samples[i][1])): i for i in range(len(ds))}
    rows = ROWS if mode == 'gpu' else ROWS[:2]
    samples = [ds[index[r]] for r in rows]
    flows = [L.draw_flow(torch.zeros(1, 8, 3), torch.Generator().manual_seed(700 + n)) for n in range(len(rows))]
    mean = torch.tensor(model.config.action_mean, dtype=torch.float32, device=device)
    std = torch.tensor(model.config.action_std, dtype=torch.float32, device=device)

    def run(batch, t, noise):
        batch = {k: v.to(device) for k, v in batch.items()}
        t, noise = t.to(device), noise.to(device)
        inputs = {k: batch[k] for k in PROMPT_KEYS}
        ai = ActionInputs(**{k: batch[k] for k in CONDITIONING_KEYS})
        with torch.no_grad():
            images = [x.cpu() for x in model.vlm.model.get_image_features(inputs['pixel_values'], inputs['image_grid_thw']).pooler_output]
            prefix, nxt = model._encode_observation(inputs)
            target = (batch['waypoints'] - mean[ai.embodiment_id][:, None, :]) / std[ai.embodiment_id][:, None, :]
            zt = t * target + (1 - t) * noise
            v = model._velocity(zt, t, ai, prefix, nxt)
            loss = ((v.float() - (target - noise)) ** 2).mean(dim=(1, 2))
        return {'images': images, 'kv': [(k.cpu(), w.cpu()) for k, w in prefix.keys_values], 'cu': prefix.cu_seqlens.cpu().tolist(),
                'next': nxt.cpu(), 'v': v.double().cpu(), 'loss': loss.double().cpu(), 'mask': batch['attention_mask'].cpu()}

    packed = run(collator(samples), torch.cat([f[0] for f in flows]), torch.cat([f[1] for f in flows]))
    result = {'mode': mode, 'rows': [f'{a}_r{b}' for a, b in rows], 'packed_cu_seqlens': packed['cu'], 'padded_length': packed['mask'].shape[1],
              'first_valid_column_per_row': packed['mask'].long().argmax(1).tolist(), 'per_row': []}
    offset = 0
    for n, s in enumerate(samples):
        single = run(collator([s]), *flows[n])
        a, b = packed['cu'][n], packed['cu'][n + 1]
        count = len(single['images'])
        img = max((diff(x, y)['rel_l2'] for x, y in zip(packed['images'][offset:offset + count], single['images'])), default=0)
        offset += count
        kv = [max(diff(packed['kv'][i][0][a:b], single['kv'][i][0])['rel_l2'], diff(packed['kv'][i][1][a:b], single['kv'][i][1])['rel_l2'])
              for i in range(L.LAYERS)]
        result['per_row'].append({'tokens': b - a, 'image_features_rel_l2_max': img, 'next_position': [packed['next'][n].tolist(), single['next'][0].tolist()],
                                  'kv_rel_l2_layer0': kv[0], 'kv_rel_l2_max': max(kv), 'kv_first_unequal_layer': next((i for i, x in enumerate(kv) if x > 0), None),
                                  'velocity': diff(packed['v'][n], single['v'][0]), 'loss_packed': packed['loss'][n].item(), 'loss_single': single['loss'][0].item()})
        print(n, result['per_row'][-1], flush=True)
        guard.check()
    lp, ls = float(packed['loss'].mean()), sum(r['loss_single'] for r in result['per_row']) / len(rows)
    result['batch_loss'] = {'packed': lp, 'mean_of_singles': ls, 'rel': abs(lp - ls) / ls}
    print(result['batch_loss'])
    Path(out).write_text(json.dumps(result, indent=1))


main(*sys.argv[1:3])
