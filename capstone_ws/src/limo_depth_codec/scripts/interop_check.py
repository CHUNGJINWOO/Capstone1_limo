"""C++ LDC1(ldc_tool) ↔ Python LDC1(depthcodec.py) 상호 운용 검사.

같은 형식을 두 언어로 구현했으므로, 한쪽이 만든 바이트를 다른 쪽이 비트 정확하게 풀어야 한다.
검사: 16UC1(패딩·big-endian 포함) × {raw, rvl, zstd1, zstd3, shuf_zstd1}, 32FC1(NaN payload) × {raw, zstd1, shuf_zstd1},
      양방향(C++→Python, Python→C++), 그리고 C++가 지원하지 않는 Python 코덱(lz4)을 C++가 '거부'하는지.
사용: python3 -s interop_check.py <ldc_tool 경로>
"""
import os
import subprocess
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import depthcodec as dc  # noqa: E402
from synth_depth import make_frame  # noqa: E402

tool = sys.argv[1]
tmp = tempfile.mkdtemp()
ok = fail = 0


def img16(px, pad=0, big=0):
    h, w = px.shape
    row = w * 2
    b = np.zeros((h, row + pad), np.uint8)
    b[:, :row] = px.astype(">u2" if big else "<u2").view(np.uint8).reshape(h, row)
    return dc.DepthImage("16UC1", w, h, row + pad, big, b.tobytes())


def img32():
    f = np.linspace(0.3, 8, 40 * 30, dtype=np.float32).reshape(30, 40)
    f[0, :4] = [np.nan, np.inf, -np.inf, -0.0]
    raw = f.view(np.uint32).copy()
    raw[1, 0] = 0x7FC12345
    return dc.DepthImage("32FC1", 40, 30, 160, 0, raw.view(np.float32).tobytes())


def run(args):
    return subprocess.run([tool, *args], capture_output=True, text=True)


cases = [(img16(make_frame(3, width=96, height=64)), c) for c in ("raw", "rvl", "zstd1", "zstd3", "shuf_zstd1")]
cases += [(img16(make_frame(4, width=50, height=20), pad=6, big=1), c) for c in ("raw", "rvl", "zstd1")]
cases += [(img32(), c) for c in ("raw", "zstd1", "shuf_zstd1")]
for im, codec in cases:
    raw_p, ldc_p, out_p = (os.path.join(tmp, n) for n in ("in.raw", "x.ldc", "out.raw"))
    # C++ → Python
    open(raw_p, "wb").write(im.data)
    r = run(["encode", im.encoding, str(im.width), str(im.height), str(im.step), str(im.is_bigendian), codec, raw_p, ldc_p])
    good = r.returncode == 0 and dc.pixels_equal(im, dc.decode(open(ldc_p, "rb").read()))
    # Python → C++
    open(ldc_p, "wb").write(dc.encode(im, codec))
    r2 = run(["decode", ldc_p, out_p])
    if r2.returncode == 0:
        enc, w, h, step, big = r2.stdout.split()
        back = dc.DepthImage(enc, int(w), int(h), int(step), int(big), open(out_p, "rb").read())
        good = good and dc.pixels_equal(im, back)
    else:
        good = False
    print(f"[{'PASS' if good else 'FAIL'}] {im.encoding} {codec} big={im.is_bigendian} step={im.step}")
    ok, fail = ok + good, fail + (not good)

# Python 전용 코덱을 C++가 조용히 잘못 풀지 않고 거부하는지
im = img16(make_frame(5, width=32, height=16))
open(os.path.join(tmp, "l.ldc"), "wb").write(dc.encode(im, "lz4"))
r = run(["decode", os.path.join(tmp, "l.ldc"), os.path.join(tmp, "o.raw")])
rej = r.returncode != 0 and "UNSUPPORTED_CODEC" in r.stderr
print(f"[{'PASS' if rej else 'FAIL'}] cpp rejects python-only lz4: {r.stderr.strip()}")
ok, fail = ok + rej, fail + (not rej)
print(f"INTEROP_RESULT {'PASS' if fail == 0 else 'FAIL'} {ok}/{ok + fail}")
sys.exit(0 if fail == 0 else 1)
