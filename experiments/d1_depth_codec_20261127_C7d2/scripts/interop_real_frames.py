#!/usr/bin/env python3
"""Python(depthcodec.py) ↔ C++(ldc_tool) LDC1 형식 호환·무결성 검사를 *실제 H107 프레임*으로 수행한다(기존 interop_check.py 는 합성 프레임만 사용).
C++ 쪽은 분산 작업트리에 *이미 빌드된* `capstone_ws/build/dist/limo_depth_codec/ldc_tool` 을 읽기 전용으로 실행한다(빌드·수정 없음, 임시 파일은 결과 폴더에만 씀).
검사(코덱 raw·rvl·zstd1·zstd3 × 데이터셋 3개 × 균등 30프레임): ① C++ encode → Python decode 비트 일치 ② Python encode → C++ decode 비트 일치 ③ 컨테이너 바이트 동일 여부(결정적 압축인지) ④ 크기 차이.
⑤ 손상 컨테이너(Python 이 만든 것에 비트 플립 40건/코덱)를 C++ decode 가 *거부하는지*(종료 코드 ≠ 0, 잘못된 픽셀 출력 없음).
사용: python3 -s interop_real_frames.py <ldc_tool> <frames 폴더> <결과 json>"""
import json, os, random, subprocess, sys, tempfile
import numpy as np
sys.path.insert(0, '/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126/capstone_ws/src/limo_depth_codec/scripts')
import depthcodec as dc
tool, F, outp = sys.argv[1], sys.argv[2], sys.argv[3]; tmp = tempfile.mkdtemp(prefix='ldc_interop_', dir=os.path.dirname(outp)); rng = random.Random(5)
def run(a): return subprocess.run([tool, *a], capture_output=True, text=True)
res = {}
for ds in ('chair_wardrobe_static_03', 'flat_floor_static_01', 'flat_floor_static_02'):
    d = np.load(f'{F}/{ds}.npz')['depth']; idx = np.linspace(0, len(d) - 1, 30).astype(int)
    for codec in ('raw', 'rvl', 'zstd1', 'zstd3'):
        c2p = p2c = same_bytes = bad = 0; sizes = []; rej = rej_total = wrong = 0
        for i in idx:
            im = dc.DepthImage('16UC1', 640, 400, 1280, 0, d[i].tobytes()); raw_p, ldc_p, out_p = (os.path.join(tmp, n) for n in ('in.raw', 'x.ldc', 'out.raw'))
            open(raw_p, 'wb').write(im.data)
            r = run(['encode', '16UC1', '640', '400', '1280', '0', codec, raw_p, ldc_p])
            if r.returncode == 0:
                cb = open(ldc_p, 'rb').read(); c2p += int(dc.decode(cb).data == im.data)
                pb = dc.encode(im, codec); same_bytes += int(cb == pb); sizes.append((len(cb), len(pb)))
            else: bad += 1; continue
            open(ldc_p, 'wb').write(pb); r2 = run(['decode', ldc_p, out_p]); p2c += int(r2.returncode == 0 and open(out_p, 'rb').read() == im.data)
            for _ in range(40 // len(idx) + 1):   # 손상 시도(프레임당 2회, 총 약 60회/코덱·데이터셋)
                b = bytearray(pb); j = rng.randrange(len(b)); b[j] ^= 1 << rng.randrange(8); open(ldc_p, 'wb').write(bytes(b)); r3 = run(['decode', ldc_p, out_p]); rej_total += 1
                if r3.returncode != 0: rej += 1
                elif open(out_p, 'rb').read() != im.data: wrong += 1       # 성공으로 끝났는데 픽셀이 다름 = 심각
        n = len(idx)
        res[f'{ds}__{codec}'] = dict(frames=n, cpp_to_py_exact=c2p, py_to_cpp_exact=p2c, container_bytes_identical=same_bytes, tool_errors=bad,
                                     size_cpp_vs_py_p50=[int(np.median([a for a, _ in sizes])), int(np.median([b for _, b in sizes]))] if sizes else None,
                                     corrupted_trials=rej_total, cpp_rejected=rej, cpp_wrong_pixels_accepted=wrong)
        print(ds, codec, res[f'{ds}__{codec}'], flush=True)
json.dump(res, open(outp, 'w'), indent=1, ensure_ascii=False)
