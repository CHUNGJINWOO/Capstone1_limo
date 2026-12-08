"""[d45] 저장된 adapter(100 step 간격과 마지막) 중 검증 손실이 가장 낮은 것을 고른다. 평가(test) 묶음은 보지 않는다.
사용: python select.py RUN_DIR ADAPTER_DIR"""
import json, sys
from pathlib import Path
run, adapters = Path(sys.argv[1]), Path(sys.argv[2])
losses = {r['step']: r['val_loss'] for r in map(json.loads, (run / 'log.jsonl').read_text().splitlines()) if r['kind'] == 'eval' and 'val_loss' in r}
saved = {s: v for s, v in losses.items() if (adapters / f'adapter_step{s:05d}.safetensors').is_file()}
best = min(saved, key=saved.get)
print(adapters / f'adapter_step{best:05d}.safetensors')
print(json.dumps({'best_step': best, 'val_loss': saved[best], 'val_loss_step0': losses.get(0), 'saved': saved}), file=sys.stderr)
