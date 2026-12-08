"""[d45] 저장한 adapter를 '공식 전체 모델'에 다시 붙여 영상+명령에서부터 실제 추론한다(Phase 3-C 10단계).

공식 WaypointPolicy로 base를 읽고, model.expert에 같은 LoRA를 주입해 adapter를 적재한다.
같은 seed에서 (1) adapter 적재 전 = 원본, (2) 적재 후 경로, (3) 캐시 평가 결과와의 차이를 기록한다.

사용: python full_reload.py ADAPTER EVAL.jsonl 모델이름 LIMO_CACHE OUT.json
"""
import json
import os
import sys
from pathlib import Path

import numpy as np
import torch
from alpamayo2_edge_robotics.policy import WaypointPolicy
from PIL import Image
from safetensors import safe_open

import d45lib as L
import guard
from train import read_index


def main(adapter, eval_path, model_name, cache, out):
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    guard.check()
    cached = {}
    for line in Path(eval_path).read_text().splitlines():
        r = json.loads(line)
        if r['kind'] == 'predict' and r['model'] == model_name:
            cached[(r['id'], r['seed'])] = r['waypoints']
    ids = [r['id'] for r in read_index(cache)]
    ids = [ids[0], ids[len(ids) // 2], ids[-1]]
    policy = WaypointPolicy(os.environ['EDGE_ROBOTICS_MODEL'], device='cuda', attn_implementation=L.ATTN)

    def predict(sid):
        _, meta = L.load_item(Path(cache) / f'{sid}.safetensors')
        frames = [np.asarray(Image.open(p).convert('RGB')) for p in meta['frame_files']]
        return policy.predict(goal=meta['goal'], frames=frames, frame_indices=meta['frame_indices'], embodiment='indoor', seed=0)

    before = {sid: predict(sid) for sid in ids}
    with safe_open(adapter, framework='pt') as s:
        info = json.loads(s.metadata()['info'])
    L.add_lora(policy.model.expert, rank=info['rank'], alpha=info['alpha'])
    policy.model.expert.to('cuda')
    policy.model.eval()
    L.load_adapter(policy.model.expert, adapter)
    rows = []
    for sid in ids:
        w = predict(sid)
        row = {'id': sid, 'full_adapter_waypoints': np.round(w, 5).tolist(),
               'adapter_vs_base_max_abs': float(np.abs(w - before[sid]).max())}
        if (sid, 0) in cached:
            row['full_vs_cached_max_abs'] = float(np.abs(w - np.array(cached[(sid, 0)])).max())
        rows.append(row)
    result = {'adapter': adapter, 'info': info, 'rows': rows, 'peak_alloc_gib': round(torch.cuda.max_memory_allocated() / 1024**3, 3)}
    Path(out).write_text(json.dumps(result, indent=1))
    print(json.dumps([{k: v for k, v in r.items() if k != 'full_adapter_waypoints'} for r in rows]), result['peak_alloc_gib'])


if __name__ == '__main__':
    main(*sys.argv[1:6])
