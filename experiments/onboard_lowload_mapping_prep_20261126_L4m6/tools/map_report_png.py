"""저장된 지도(.pgm + .yaml)를 사용자 보고용 PNG로 바꾼다 — 읽기 전용, 오프라인. (claude-02, 2026-11-26)

무엇: map_saver/slam_toolbox가 저장한 PGM과 YAML을 읽어, 사람이 보기 쉬운 PNG(점유=검정, 빈 곳=흰색, 미탐색=회색)에
      원점(map 0,0) 표시, 1 m 눈금 막대, 해상도·크기·면적·파일 해시 텍스트를 붙여 저장한다.
왜: 구간별 SAVE 결과를 사용자에게 보여 주고 "다음 구간으로 RESUME해도 되는지" 승인을 받기 위해서다. 판단 근거가 되는
    원본 파일은 바꾸지 않으며(읽기만), PNG 옆에 원본 SHA-256을 함께 남겨 어떤 저장본을 본 것인지 추적할 수 있게 한다.
데이터 흐름: <prefix>.yaml(해상도·원점·임계값) + <prefix>.pgm → 분류(free/occupied/unknown, YAML 임계값 사용) → PNG + JSON 요약
한계: 지도 품질(벽 겹침·드리프트)은 사람이 PNG를 보고 판단해야 한다. 이 도구는 면적 수치만 계산한다.
사용: python3 map_report_png.py <map.yaml> <out_dir>   (out_dir는 새 폴더여야 함 — 덮어쓰기 금지)
"""
import hashlib, json, os, sys
import yaml
from PIL import Image, ImageDraw


def sha(p):
    return hashlib.sha256(open(p, 'rb').read()).hexdigest()


def main(yaml_path, out_dir):
    if os.path.exists(out_dir):
        raise SystemExit(f'out_dir already exists (no overwrite): {out_dir}')
    meta = yaml.safe_load(open(yaml_path))
    pgm = meta['image'] if os.path.isabs(meta['image']) else os.path.join(os.path.dirname(os.path.abspath(yaml_path)), meta['image'])
    res, (ox, oy) = float(meta['resolution']), meta['origin'][:2]
    occ_t, free_t, negate = float(meta.get('occupied_thresh', 0.65)), float(meta.get('free_thresh', 0.196)), int(meta.get('negate', 0))
    img = Image.open(pgm).convert('L')
    w, h = img.size
    px = img.load()
    out = Image.new('RGB', (w, h))
    o = out.load()
    n = {'free': 0, 'occupied': 0, 'unknown': 0}
    trinary = meta.get('mode', 'trinary') == 'trinary'
    for y in range(h):
        for x in range(w):
            v = px[x, y]
            p = (v / 255.0) if negate else ((255 - v) / 255.0)   # map_server 규칙: 점유 확률
            if trinary and not negate and v == 205:
                # map_saver(trinary)는 미탐색을 205로 쓴다. 표시는 미탐색으로 하되, 아래에서 YAML 임계값 위험을 따로 경고한다.
                o[x, y] = (170, 170, 170); n['unknown'] += 1
            elif p > occ_t:
                o[x, y] = (0, 0, 0); n['occupied'] += 1
            elif p < free_t:
                o[x, y] = (255, 255, 255); n['free'] += 1
            else:
                o[x, y] = (170, 170, 170); n['unknown'] += 1
    scale = max(1, min(4, 1000 // max(w, h)))   # 작은 지도는 확대해 읽기 쉽게
    big = out.resize((w * scale, h * scale), Image.NEAREST)
    d = ImageDraw.Draw(big)
    # 원점(map 0,0): PGM은 위쪽이 +y이므로 행 = h-1-(0-oy)/res
    cx, cy = (-ox) / res, h - 1 - (-oy) / res
    if 0 <= cx < w and 0 <= cy < h:
        X, Y = cx * scale, cy * scale
        d.line([X - 8, Y, X + 8, Y], fill=(220, 0, 0), width=2); d.line([X, Y - 8, X, Y + 8], fill=(220, 0, 0), width=2)
    m1 = 1.0 / res * scale   # 1 m 막대
    d.rectangle([10, big.size[1] - 18, 10 + m1, big.size[1] - 12], fill=(0, 90, 200))
    d.text((12 + m1, big.size[1] - 22), '1 m', fill=(0, 90, 200))
    area = lambda k: round(n[k] * res * res, 2)
    summary = {'yaml': os.path.abspath(yaml_path), 'pgm': os.path.abspath(pgm), 'yaml_sha256': sha(yaml_path), 'pgm_sha256': sha(pgm),
               'size_px': [w, h], 'resolution_m': res, 'origin': meta['origin'], 'free_m2': area('free'), 'occupied_m2': area('occupied'),
               'unknown_m2': area('unknown'), 'png_scale': scale,
               # 경고: map_server가 이 YAML로 다시 읽으면 205(=0.196) 셀이 free_thresh보다 작아 '빈 곳'이 된다(미탐색이 주행 가능 공간으로 바뀜).
               'warn_unknown_loads_as_free': bool(trinary and not negate and (50 / 255.0) < free_t)}
    d.text((10, 8), f"free {summary['free_m2']} m2  occ {summary['occupied_m2']} m2  res {res} m  pgm {summary['pgm_sha256'][:12]}", fill=(0, 120, 0))
    os.makedirs(out_dir)
    big.save(os.path.join(out_dir, 'map_report.png'))
    json.dump(summary, open(os.path.join(out_dir, 'map_report.json'), 'w'), indent=1, ensure_ascii=False)
    print(json.dumps(summary, ensure_ascii=False))


if __name__ == '__main__':
    if len(sys.argv) != 3:
        raise SystemExit(__doc__)
    main(sys.argv[1], sys.argv[2])
