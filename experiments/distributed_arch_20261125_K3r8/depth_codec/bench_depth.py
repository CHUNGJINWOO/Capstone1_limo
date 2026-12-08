"""Depth codec benchmark (laptop CPU only; single thread).

Outputs results/<stamp>/depth_bench.json + .md. Measures compression ratio, encode/decode time
(p50/p95/p99/max), bit-exact round trip per frame, and the bandwidth each option needs at the
configured real-robot rates (Depth 640x400 @15 FPS = light_15 profile; filter input 4 Hz).
Also compares sending an organised XYZ PointCloud2 built from the same depth (LIMO-side point
cloud generation) against sending compressed depth (laptop-side point cloud generation).

Limits: synthetic frames (see synth_depth.py), x86 laptop timings - not Jetson timings.
"""
from __future__ import annotations

import argparse
import json
import os
import platform
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import depthcodec as dc  # noqa: E402
from synth_depth import make_frames  # noqa: E402

FX = 455.0


def pct(v, q):
    return float(np.percentile(np.asarray(v), q))


def depth_to_xyz_bytes(mm: np.ndarray) -> bytes:
    """Organised XYZ float32 cloud, point_step 16 (x,y,z,pad) like depth_image_proc XYZ."""
    h, w = mm.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    z = mm.astype(np.float32) / 1000.0
    z[mm == 0] = np.nan
    x = (u - w / 2) / FX * z
    y = (v - h / 2) / FX * z
    pts = np.zeros((h, w, 4), np.float32)
    pts[..., 0], pts[..., 1], pts[..., 2] = x, y, z
    return pts.tobytes()


def load_bag_frames(uri: str) -> list[np.ndarray]:
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import Image
    except Exception as e:  # pragma: no cover
        print("bag frames skipped:", e)
        return []
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    out = []
    while r.has_next():
        t, d, _ = r.read_next()
        if t == "/camera/depth/image_raw":
            m = deserialize_message(d, Image)
            if m.encoding in ("16UC1", "mono16"):
                out.append(np.frombuffer(bytes(m.data), "<u2").reshape(m.height, m.step // 2)[:, : m.width].copy())
    return out


def run_set(name: str, frames: list[np.ndarray], reps: int) -> dict:
    res = {"frames": len(frames), "shape": list(frames[0].shape), "codecs": {}}
    raw_bytes = frames[0].size * 2
    res["raw_bytes_per_frame"] = raw_bytes
    res["invalid_fraction_mean"] = float(np.mean([np.mean(f == 0) for f in frames]))
    for codec in dc.available_codecs("16UC1"):
        enc_t, dec_t, sizes, exact = [], [], [], True
        for f in frames:
            im = dc.DepthImage("16UC1", f.shape[1], f.shape[0], f.shape[1] * 2, 0, f.tobytes())
            for _ in range(reps):
                t0 = time.perf_counter()
                blob = dc.encode(im, codec)
                t1 = time.perf_counter()
                out = dc.decode(blob)
                t2 = time.perf_counter()
                enc_t.append((t1 - t0) * 1e3)
                dec_t.append((t2 - t1) * 1e3)
            sizes.append(len(blob))
            exact &= dc.pixels_equal(im, out)
        mean_size = float(np.mean(sizes))
        res["codecs"][codec] = {
            "bit_exact_all_frames": bool(exact),
            "bytes_mean": mean_size,
            "bytes_max": int(np.max(sizes)),
            "ratio_mean": raw_bytes / mean_size,
            "ratio_worst": raw_bytes / float(np.max(sizes)),
            "encode_ms": {"p50": pct(enc_t, 50), "p95": pct(enc_t, 95), "p99": pct(enc_t, 99), "max": max(enc_t)},
            "decode_ms": {"p50": pct(dec_t, 50), "p95": pct(dec_t, 95), "p99": pct(dec_t, 99), "max": max(dec_t)},
            "mbit_s_at_15fps": mean_size * 8 * 15 / 1e6,
            "mbit_s_at_4hz": mean_size * 8 * 4 / 1e6,
        }
        print(f"[{name}] {codec:10s} ratio {raw_bytes / mean_size:6.2f}  enc p95 {pct(enc_t, 95):7.2f} ms  "
              f"dec p95 {pct(dec_t, 95):7.2f} ms  exact={exact}")
    # PointCloud2 alternative (cloud made on the robot and sent)
    pc = [depth_to_xyz_bytes(f) for f in frames[: min(10, len(frames))]]
    pc_raw = len(pc[0])
    z = [len(dc.zstd_compress(b, 1)) for b in pc]
    res["pointcloud_xyz_alternative"] = {
        "raw_bytes_per_frame": pc_raw,
        "mbit_s_at_15fps_raw": pc_raw * 8 * 15 / 1e6,
        "zstd1_ratio_mean": pc_raw / float(np.mean(z)),
        "mbit_s_at_15fps_zstd1": float(np.mean(z)) * 8 * 15 / 1e6,
    }
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=40)
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--bag", default="")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    report = {
        "data_provenance": "SYNTHETIC depth (synth_depth.py) + optional synthetic bag frames; not real Astra/DaBai data",
        "platform": {"machine": platform.machine(), "cpu": subprocess.run(
            "lscpu | sed -n 's/^Model name: *//p'", shell=True, capture_output=True, text=True).stdout.strip(),
            "python": sys.version.split()[0], "numpy": np.__version__, "single_thread": True},
        "verification_level": "unit/offline benchmark on laptop x86 (not Jetson)",
        "sets": {},
    }
    report["sets"]["synthetic_640x400"] = run_set("synth640x400", make_frames(a.frames), a.reps)
    report["sets"]["synthetic_640x400_noise3x"] = run_set("synth640x400_n3", make_frames(a.frames // 2, noise=3.0), a.reps)
    if a.bag:
        bf = load_bag_frames(a.bag)
        if bf:
            report["sets"]["bag_synthetic_320x240"] = run_set("bag320x240", bf, a.reps)
    with open(os.path.join(a.out, "depth_bench.json"), "w") as f:
        json.dump(report, f, indent=1)
    with open(os.path.join(a.out, "depth_bench.md"), "w") as f:
        f.write("# Depth lossless codec benchmark\n\n")
        f.write(f"- Data: {report['data_provenance']}\n- Platform: {report['platform']}\n"
                f"- Level: {report['verification_level']}\n\n")
        for sname, s in report["sets"].items():
            f.write(f"## {sname} ({s['frames']} frames, {s['shape']}, invalid {s['invalid_fraction_mean']:.1%})\n\n")
            f.write("| codec | exact | ratio mean | ratio worst | enc p50/p95/p99/max ms | dec p50/p95/p99/max ms | Mbit/s @15fps | @4Hz |\n|---|---|---|---|---|---|---|---|\n")
            for c, r in s["codecs"].items():
                e, d = r["encode_ms"], r["decode_ms"]
                f.write(f"| {c} | {r['bit_exact_all_frames']} | {r['ratio_mean']:.2f} | {r['ratio_worst']:.2f} | "
                        f"{e['p50']:.2f}/{e['p95']:.2f}/{e['p99']:.2f}/{e['max']:.2f} | "
                        f"{d['p50']:.2f}/{d['p95']:.2f}/{d['p99']:.2f}/{d['max']:.2f} | "
                        f"{r['mbit_s_at_15fps']:.1f} | {r['mbit_s_at_4hz']:.1f} |\n")
            p = s["pointcloud_xyz_alternative"]
            f.write(f"\nPointCloud2 XYZ alternative: raw {p['raw_bytes_per_frame']} B/frame = "
                    f"{p['mbit_s_at_15fps_raw']:.0f} Mbit/s @15fps; zstd1 ratio {p['zstd1_ratio_mean']:.2f} -> "
                    f"{p['mbit_s_at_15fps_zstd1']:.0f} Mbit/s\n\n")
    print("wrote", a.out)
    # 하네스 증거용 종료 코드: 어떤 코덱이든 한 프레임이라도 비트 불일치면 실패(2)로 끝낸다.
    inexact = [f"{sn}/{c}" for sn, st in report["sets"].items() for c, r in st["codecs"].items() if not r["bit_exact_all_frames"]]
    if inexact:
        print("NOT BIT-EXACT:", inexact)
        sys.exit(2)


if __name__ == "__main__":
    main()
