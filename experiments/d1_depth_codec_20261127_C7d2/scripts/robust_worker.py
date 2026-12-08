#!/usr/bin/env python3
"""코덱 견고성(경계 입력·손상·잘림·크기 제한) 작업자. 한 코덱 × 전체 시험을 한 프로세스에서 수행하되, 각 시도 직전에 진행 번호를
파일에 fsync 로 남겨 *프로세스가 죽으면(세그폴트 등) 드라이버가 그 시도를 '충돌'로 기록하고 다음 시도부터 재개*할 수 있게 한다.
사용: python3 -s robust_worker.py <frames.npz(실프레임 소스)> <codec> <progress 파일> <start> > result.json
결과 분류: ok_exact(원본과 동일 복원) / rejected(CodecError — 정상 거부) / WRONG_PIXELS(다른 픽셀을 *성공으로* 반환 = 심각) / other_exception / timeout 은 드라이버가 처리."""
import json, os, signal, sys, time, random, zlib, struct
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
sys.path.insert(0, '/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/capstone_ws/src/limo_depth_codec/scripts')
import numpy as np, depthcodec as dc
npz, codec, prog, start = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4])
F = np.load(npz)['depth']; rng = random.Random(1234)
def img_of(px): return dc.DepthImage('16UC1', px.shape[1], px.shape[0], px.shape[1] * 2, 0, np.ascontiguousarray(px, dtype='<u2').tobytes())
real = [img_of(F[i]) for i in (10, 80, len(F) - 5)]
cases = []   # (이름, 입력 blob 또는 None, 기대 원본 DepthImage 또는 None, 인코드 시도 여부)
def edge(name, px): cases.append((name, 'enc', img_of(px)))
edge('all_zero', np.zeros((400, 640), np.uint16)); edge('all_max_65535', np.full((400, 640), 65535, np.uint16))
edge('uniform_noise_0_65535', np.random.default_rng(1).integers(0, 65536, (400, 640), dtype=np.uint16))
edge('noise_valid_range_300_5000', np.random.default_rng(2).integers(300, 5001, (400, 640), dtype=np.uint16))
edge('checker_0_5000', ((np.indices((400, 640)).sum(0) % 2) * 5000).astype(np.uint16)); edge('single_pixel_1x1', np.array([[1234]], np.uint16))
edge('one_row_1x640', np.arange(640, dtype=np.uint16)[None, :]); edge('ramp', (np.arange(400 * 640) % 65536).reshape(400, 640).astype(np.uint16))
for n, im in enumerate(real): cases.append((f'real_frame_{n}', 'enc', im))
# 손상: 실프레임 컨테이너를 변형
for n, im in enumerate(real[:2]):
    blob = dc.encode(im, codec)
    for t in range(400):
        b = bytearray(blob); k = rng.randrange(len(b)); b[k] ^= 1 << rng.randrange(8); cases.append((f'bitflip_f{n}_{t}', 'dec', (bytes(b), im)))
    for t in range(200):
        b = bytearray(blob); k = rng.randrange(len(b)); b[k] = rng.randrange(256); cases.append((f'byteset_f{n}_{t}', 'dec', (bytes(b), im)))
    for t in range(200):
        cases.append((f'truncate_f{n}_{t}', 'dec', (blob[:rng.randrange(len(blob))], im)))
    cases.append((f'append_garbage_f{n}', 'dec', (blob + b'\xff' * 64, im)))
    cases.append((f'empty_f{n}', 'dec', (b'', im)))
    for t in range(60):   # 헤더 영역(40 B)만 집중 변형
        b = bytearray(blob); b[rng.randrange(40)] ^= 1 << rng.randrange(8); cases.append((f'header_flip_f{n}_{t}', 'dec', (bytes(b), im)))
    for t in range(60):   # 페이로드 앞부분 변형(압축 스트림 구조 파괴)
        b = bytearray(blob); b[40 + rng.randrange(min(64, len(b) - 40))] ^= 1 << rng.randrange(8); cases.append((f'payload_head_flip_f{n}_{t}', 'dec', (bytes(b), im)))
# 크기 제한(압축 폭탄 방어): 헤더가 큰 크기를 주장하는 가짜 컨테이너 — 큰 메모리를 *할당하기 전에* 거부해야 함
def fake(w, h, plen):
    fields = [dc.MAGIC, dc.VERSION, dc.CODEC_ID[codec], 1, 0, w, h, w * 2, w * h * 2 & 0xFFFFFFFF, plen, 0, 0, 0]
    hdr = bytearray(dc.HDR.pack(*fields)); struct.pack_into('<I', hdr, 36, zlib.crc32(bytes(hdr[:36])) & 0xFFFFFFFF); return bytes(hdr) + b'\x00' * plen
for (w, h) in ((8192, 8192), (6000, 6000), (65536, 65536), (1, 1 << 30)):
    cases.append((f'bomb_claim_{w}x{h}', 'dec', (fake(w, h, 16), None)))
out = []; t_start = time.time()
for idx, (name, kind, payload) in enumerate(cases):
    if idx < start: continue
    with open(prog, 'w') as f: f.write(f'{idx}\n'); f.flush(); os.fsync(f.fileno())
    t0 = time.perf_counter(); res = 'ok_exact'; extra = ''
    try:
        if kind == 'enc':
            im = payload; blob = dc.encode(im, codec); o = dc.decode(blob)
            res = 'ok_exact' if (o.data == im.data and (o.width, o.height) == (im.width, im.height)) else 'WRONG_PIXELS'; extra = f'ratio={len(im.data) / len(blob):.2f}'
        else:
            blob, im = payload; o = dc.decode(blob)
            if im is None: res = 'WRONG_PIXELS'   # 폭탄 주장이 성공하면 안 됨
            else: res = 'ok_exact' if o.data == im.data else 'WRONG_PIXELS'
    except dc.CodecError as e: res = 'rejected'; extra = str(e)[:50]
    except MemoryError: res = 'other_exception'; extra = 'MemoryError'
    except Exception as e: res = 'other_exception'; extra = f'{type(e).__name__}: {str(e)[:50]}'
    out.append((idx, name, res, round((time.perf_counter() - t0) * 1000, 2), extra))
json.dump(dict(codec=codec, total_cases=len(cases), start=start, results=out), sys.stdout)
