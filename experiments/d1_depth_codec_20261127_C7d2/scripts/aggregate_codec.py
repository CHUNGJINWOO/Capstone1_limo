#!/usr/bin/env python3
"""codec_matrix 결과 JSON 을 한국어 표(markdown)로 집계한다. 사용: aggregate_codec.py <결과 폴더>"""
import json, sys, glob, os
R = sys.argv[1]; rows = [json.load(open(f)) for f in sorted(glob.glob(R + '/*__*.json'))]
ORDER = ['raw', 'rvl', 'png1', 'png3', 'lz4', 'zstd1', 'zstd3']
print('| 데이터 | 코덱 | 압축률 p50 (p5~p95) | 컨테이너 p50/max [KB] | 인코드 ms p50/p95/p99/max | 디코드 ms p50/p95/p99/max | 비트 일치 | 1코어 지속 FPS(인코드/디코드/왕복) | 15 Hz 점유(인코드/디코드) | RSS 증가 MiB |')
print('|---|---|---|---|---|---|---|---|---|---|')
for ds in sorted({r['npz'] for r in rows}):
    for c in ORDER:
        r = next((x for x in rows if x['npz'] == ds and x['codec'] == c), None)
        if not r: continue
        e, d, q = r['encode_ms'], r['decode_ms'], r['ratio']
        print(f"| {ds[:-4]} | {c} | {q['p50']:.2f} ({q['p5']:.2f}~{q['p95']:.2f}) | {r['container_bytes']['p50']/1024:.0f}/{r['container_bytes']['max']/1024:.0f} | {e['p50']:.2f}/{e['p95']:.2f}/{e['p99']:.2f}/{e['max']:.2f} | {d['p50']:.2f}/{d['p95']:.2f}/{d['p99']:.2f}/{d['max']:.2f} | {r['exact_roundtrip']} (오류 {r['decode_errors']}) | {r['sustainable_fps_encode_1core']:.0f}/{r['sustainable_fps_decode_1core']:.0f}/{r['sustainable_fps_pipeline_1core']:.0f} | {r['load_fraction_at_15hz']['encode']*100:.1f}%/{r['load_fraction_at_15hz']['decode']*100:.1f}% | {r['rss_kib']['delta']/1024:.1f} |")
print()
print('pass 간 변동(인코드 중앙값 ms, 3 pass) — 환경 잡음 확인')
for r in rows:
    if r['codec'] != 'raw': print(f"  {r['npz'][:-4]:26} {r['codec']:6} enc {[round(x,2) for x in r['pass_median_encode_ms']]} dec {[round(x,2) for x in r['pass_median_decode_ms']]}")
