"""[d48] Phase 10: 원본(B0)의 '명령대로 행동한' 출력만 골라 보존 교사 표본을 만든다(GPU).

학습 묶음의 영상(검증 녹화 제외)에 명령만 바꿔 prefix 를 만들고 B0 를 seed 0 으로 표본 추출한 뒤,
명령 판정을 통과한 것만 targets.jsonl 에 남긴다. 위험한 경로 여부(충돌)는 학습 영상에 대해 검증하지 않았다(한계).
정지 명령은 B0 가 실제로 정지한 경우만 남긴다(잘못된 정지·이동을 모방하지 않는다).
사용: (d45 env) python preserve_cache.py <새 출력 폴더> <행 수> <prepared 폴더>...
"""
import gc
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch
from alpamayo2_edge_robotics.policy import WaypointPolicy
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes, WaypointCollator

import d48lib as K
from d48lib import L, guard

COMMANDS = ('Walk forward.', 'Turn left.', 'Turn right.', 'Stop.', 'Walk forward through the room and avoid the tables and chairs.')


def verified(goal, w):
    x, y, yaw = w[-1][0], w[-1][1], math.degrees(w[-1][2])
    if goal.startswith('Walk forward'):
        return x > 0.3 and abs(math.degrees(math.atan2(y, x))) <= 45
    if goal == 'Turn left.':
        return yaw > 20
    if goal == 'Turn right.':
        return yaw < -20
    return all(math.hypot(p[0], p[1]) <= 0.10 for p in w) and abs(yaw) < 20


def main(out, count, *folders):
    guard.DEADLINE = 1796511600.0
    out = Path(out)
    out.mkdir(parents=True)
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    sets = [PreparedEpisodes(f, last_row_extra_copies=0) for f in folders]
    flat = [(d, i) for d in sets for i in range(len(d))]
    picks = [flat[int(round(v))] for v in np.linspace(0, len(flat) - 1, int(count))]
    policy = WaypointPolicy(checkpoint, device='cuda', attn_implementation=L.ATTN)
    collator = WaypointCollator(checkpoint, policy.config, 'indoor')
    names = []
    for n, (ds, i) in enumerate(picks):
        if n % 5 == 0:
            guard.check()
        sample = ds[i]
        episode, row = (int(v) for v in ds.samples[i])
        for c, goal in enumerate(COMMANDS):
            batch = collator([dict(sample, goal=goal)])
            batch.pop('waypoints')
            item, meta = L.encode_to_item(policy.model, batch)
            sid = f"{ds.episodes[episode]['episode_id']}_r{row}_p{c}"
            meta.update({'goal': goal, 'frame_indices': sample['frame_indices']})
            L.save_item(out / f'{sid}.safetensors', item, meta)
            names.append((sid, goal))
    del policy
    gc.collect()
    torch.cuda.empty_cache()
    teacher = L.CachedExpert(checkpoint)
    kept, total = {}, {}
    with open(out / 'targets.jsonl', 'x') as f, open(out / 'all.jsonl', 'x') as g:
        for sid, goal in names:
            path = out / f'{sid}.safetensors'
            item, _ = L.load_item(path)
            prefix, nxt, inputs, _ = L.collate_items([item], 'cuda')
            w = teacher.sample(prefix, nxt, inputs, seed=0)[0].float().cpu().tolist()
            ok = verified(goal, w)
            total[goal] = total.get(goal, 0) + 1
            line = json.dumps({'id': sid, 'goal': goal, 'cache': str(path), 'waypoints': w, 'verified': ok}) + '\n'
            g.write(line)
            if ok:
                f.write(line)
                kept[goal] = kept.get(goal, 0) + 1
    print({g: f'{kept.get(g, 0)}/{n}' for g, n in total.items()})


main(*sys.argv[1:])
