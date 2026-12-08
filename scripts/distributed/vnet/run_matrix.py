"""가상망 기준선 행렬: RMW × 링크 조건. 각 조합은 새 netns·새 프로세스. 결과 JSON과 요약 표를 출력 폴더에 쓴다.
사용: python3 run_matrix.py <출력 폴더> [rmw,...]
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
out = sys.argv[1]
os.makedirs(out, exist_ok=True)
rmws = (sys.argv[2] if len(sys.argv) > 2 else "fastrtps,cyclonedds").split(",")
conds = [("normal", "none", 0), ("delay20j5", "delay 20ms 5ms", 0), ("loss2", "loss 2%", 0),
         ("delay20_loss5", "delay 20ms 5ms loss 5%", 0), ("rate500k", "rate 500kbit", 0),
         ("outage2s", "none", 2), ("outage8s", "none", 8)]
rows = []
for rmw in rmws:
    for name, netem, outage in conds:
        f = os.path.join(out, f"{rmw}_{name}.json")
        r = subprocess.run([os.path.join(HERE, "vnet_run.sh"), rmw, netem, "15", str(outage), f], capture_output=True, text=True, timeout=180)
        try:
            d = json.load(open(f))
        except Exception:
            d = {}
            print(f"[{rmw} {name}] FAILED: {r.stdout[-300:]} {r.stderr[-300:]}", flush=True)
        for topic in ("/scan", "/imu", "/odom"):
            t = d.get(topic, {})
            rows.append({"rmw": rmw, "cond": name, "topic": topic, **{k: t.get(k) for k in ("received", "loss_pct", "reordered", "content_mismatch", "max_gap_ms")},
                         "lat_p50": (t.get("lat_ms") or {}).get("p50"), "lat_p99": (t.get("lat_ms") or {}).get("p99"), "lat_max": (t.get("lat_ms") or {}).get("max")})
            print(f"{rmw:<10} {name:<14} {topic:<6} recv={t.get('received')} loss%={t.get('loss_pct')} reord={t.get('reordered')} "
                  f"bad={t.get('content_mismatch')} lat p50/p99/max={rows[-1]['lat_p50']}/{rows[-1]['lat_p99']}/{rows[-1]['lat_max']} ms "
                  f"maxgap={t.get('max_gap_ms')} ms", flush=True)
json.dump(rows, open(os.path.join(out, "summary.json"), "w"), indent=1)
with open(os.path.join(out, "SUMMARY.md"), "w") as fh:
    fh.write("| RMW | 조건 | 토픽 | 수신 | 손실% | 순서바뀜 | 내용불일치 | 지연 p50/p99/max ms | 최대 공백 ms |\n|---|---|---|---|---|---|---|---|---|\n")
    for r in rows:
        fh.write(f"| {r['rmw']} | {r['cond']} | {r['topic']} | {r['received']} | {r['loss_pct']} | {r['reordered']} | {r['content_mismatch']} | "
                 f"{r['lat_p50']}/{r['lat_p99']}/{r['lat_max']} | {r['max_gap_ms']} |\n")
print("MATRIX_DONE", flush=True)
