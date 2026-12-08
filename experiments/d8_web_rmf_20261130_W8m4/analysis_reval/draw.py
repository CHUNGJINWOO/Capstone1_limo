#!/usr/bin/env python3
"""[Claude-04] 읽기 전용(시뮬): CLI SAVE 지도에 참값 경로(초록)·지도 자세 경로(빨강)를 겹쳐 그린다. 지도 원점=스폰이라 같은 좌표.
사용: python3 -B draw.py <reval_v85 폴더> <출력.png> rv.. rv.."""
import json, sys
from pathlib import Path
from PIL import Image, ImageDraw
import yaml

ROOT, OUT = Path(sys.argv[1]), sys.argv[2]
tiles = []
for rid in sys.argv[3:]:
    run = next(r for r in sorted((ROOT / 'runs').iterdir()) if r.name.startswith(rid))
    d = run / 'cli_save'
    meta = yaml.safe_load((d / 'map.yaml').read_text())
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    im = Image.open(d / 'map.pgm').convert('RGB')
    k = 3
    im = im.resize((im.width * k, im.height * k), Image.NEAREST)
    dr = ImageDraw.Draw(im)
    xy = lambda x, y: (((x - ox) / res) * k, im.height - ((y - oy) / res) * k)
    states = {}
    for x in (run / 'automap_gate_log.jsonl').read_text().splitlines():
        e = json.loads(x)
        if e.get('type') == 'mapping':
            states.setdefault(e['state'], e['gate_t_wall'])
    gt = [[float(v) for v in x.split(',')][:4] for x in (run / 'gt.csv').read_text().split()]
    gt = [r for r in gt if r[0] >= states['RUNNING']]
    dr.line([xy(r[1], r[2]) for r in gt[::5]], fill=(0, 170, 0), width=3)
    tf = []
    for x in (run / 'driver_topics.jsonl').read_text().splitlines():
        t = json.loads(x)
        p = (t['data'].get('localization') or {}).get('pose') if t['topic'] == 'gate' else None
        if p and t['t'] >= states['RUNNING']:
            tf.append(p)
    dr.line([xy(p[0], p[1]) for p in tf], fill=(220, 0, 0), width=2)
    b = json.loads((d / 'before.json').read_text())
    dr.text((6, 6), '%s hit %.2f' % (run.name, b['scores']['hit_fraction']), fill=(0, 0, 220))
    tiles.append(im)
W = max(t.width for t in tiles)
H = max(t.height for t in tiles)
cols = 2
sheet = Image.new('RGB', (cols * W + 10, ((len(tiles) + 1) // cols) * (H + 10)), (60, 60, 60))
for i, t in enumerate(tiles):
    sheet.paste(t, ((i % cols) * (W + 10), (i // cols) * (H + 10)))
sheet.save(OUT)
print(sheet.size)
