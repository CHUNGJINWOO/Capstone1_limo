"""[d48] L 학습이 실제로 읽은 prefix cache 전부(학습 660 + 검증 150)의 입력 동일성 검사(CPU, 백본 미실행).

원리: cache 는 '문장+영상 이력'을 백본에 넣은 결과다. 지금의 prepared 폴더에서 같은 행을 다시 collate 해
input_ids·pixel_values 의 SHA-256, 영상 격자, 조건 텐서, 정답이 cache 에 기록된 값과 같은지 본다.
이것이 같아도 백본 수치까지 같다는 뜻은 아니다(그것은 parity7a 의 K/V 비교).
파일은 읽기만 한다. K/V 본문은 올리지 않는다(safe_open 으로 필요한 텐서만).
사용: (d45 env) python cache_identity.py <새 출력.json>
"""
import hashlib
import json
import os
import sys
from pathlib import Path

import torch
from safetensors import safe_open

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'experiments/d45_alpamayo_train_20261205_T3k1/scripts'))
import d45lib as L      # noqa: E402
import guard            # noqa: E402
from alpamayo2_edge_robotics.config import Alpamayo2EdgeRoboticsConfig              # noqa: E402
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes, WaypointCollator   # noqa: E402
from alpamayo2edge_robotics_sft.models.trainable import CONDITIONING_KEYS            # noqa: E402

V2 = ROOT / 'local_data/d45_alpamayo_T3k1/limo1205_v2'


def main(out):
    guard.DEADLINE = __import__('time').time() + 3600
    checkpoint = os.environ['EDGE_ROBOTICS_MODEL']
    collator = WaypointCollator(checkpoint, Alpamayo2EdgeRoboticsConfig.from_pretrained(checkpoint), 'indoor')
    result = {}
    for split in ('train_uvc', 'train_rgbd', 'train_manual', 'val_uvc', 'val_manual'):
        ds = PreparedEpisodes(V2 / 'prepared' / split, last_row_extra_copies=0)
        bad, missing = [], []
        for i in range(len(ds)):
            if i % 50 == 0:
                guard.check()
                print(split, i, len(ds), flush=True)
            ep, row = (int(v) for v in ds.samples[i])
            sid = f"{ds.episodes[ep]['episode_id']}_r{row}"
            path = V2 / 'cache' / split / f'{sid}.safetensors'
            if not path.exists():
                missing.append(sid)
                continue
            sample = ds[i]
            batch = collator([sample])
            with safe_open(str(path), framework='pt') as f:
                meta = json.loads(f.metadata()['meta'])
                cond = {k: f.get_tensor(k) for k in CONDITIONING_KEYS}
                way = f.get_tensor('waypoints')
                tokens = f.get_slice('kv').get_shape()[2]
            checks = {'revision': (meta['model_revision'], meta['code_commit'], meta['attn']) == (L.MODEL_REVISION, L.CODE_COMMIT, L.ATTN),
                      'goal': meta['goal'] == sample['goal'],
                      'rgb': meta['rgb_sha256'] == [hashlib.sha256(x.tobytes()).hexdigest() for x in sample['frames']],
                      'input_ids': meta['input_ids_sha256'] == L.tensor_sha(batch['input_ids']),
                      'pixels': meta['pixel_values_sha256'] == L.tensor_sha(batch['pixel_values']),
                      'grid': meta['image_grid_thw'] == batch['image_grid_thw'].tolist(),
                      'tokens': tokens == int(batch['attention_mask'].sum()),
                      'conditioning': all(torch.equal(cond[k], batch[k]) for k in CONDITIONING_KEYS),
                      'waypoints': torch.equal(way, batch['waypoints'].float())}
            if not all(checks.values()):
                bad.append({'id': sid, 'failed': [k for k, v in checks.items() if not v]})
        result[split] = {'rows': len(ds), 'checked': len(ds) - len(missing), 'missing': len(missing), 'mismatch': len(bad), 'examples': bad[:10]}
        print(split, result[split], flush=True)
    with open(out, 'x') as f:
        json.dump(result, f, ensure_ascii=False, indent=1)


main(sys.argv[1])
