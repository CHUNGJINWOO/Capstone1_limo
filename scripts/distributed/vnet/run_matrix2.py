"""vnet2 비교 행렬: RMW × 링크 조건 × 반복. 각 실행은 새 netns·새 프로세스·새 출력 폴더(덮어쓰기 금지).
모든 RMW에 같은 발행기·메시지 크기·QoS·링크 조건·발행 시간(기본 15 s)을 쓴다. 실행 순서는 반복마다 RMW 순서를 돌려
시간에 따른 호스트 부하 변화가 한 RMW에만 몰리지 않게 한다.
사용: python3 run_matrix2.py <출력 폴더(새 폴더)> [rmw,...] [반복 수] [조건,...]
"""
import json
import os
import statistics
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_vnet2 import analyze  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
out = sys.argv[1]
if os.path.exists(out):
    sys.exit(f"{out} exists — use a new run folder (never overwrite)")
os.makedirs(out)
rmws = (sys.argv[2] if len(sys.argv) > 2 else "fastrtps,fastrtps_tuned,cyclonedds,zenoh").split(",")
reps = int(sys.argv[3]) if len(sys.argv) > 3 else 3
CONDS = {"normal": ("none", 0), "delay20j5": ("delay 20ms 5ms", 0), "loss2": ("loss 2%", 0),
         "delay20_loss5": ("delay 20ms 5ms loss 5%", 0), "rate500k": ("rate 500kbit", 0),
         "outage2s": ("none", 2), "outage8s": ("none", 8)}
conds = sys.argv[4].split(",") if len(sys.argv) > 4 else list(CONDS)
DUR = int(os.environ.get("VNET_DUR", "15"))  # 단절 보충 시험은 복구 뒤 관측창을 늘리려고 30 s 사용
runs = []
for rep in range(reps):
    order = rmws[rep % len(rmws):] + rmws[:rep % len(rmws)]
    for cond in conds:
        netem, outage = CONDS[cond]
        for rmw in order:
            d = os.path.join(out, f"{rmw}__{cond}__r{rep + 1}")
            r = subprocess.run([os.path.join(HERE, "vnet2_run.sh"), rmw, netem, str(DUR), str(outage), d],
                               capture_output=True, text=True, timeout=240 + 4 * DUR)
            try:
                m = analyze(__import__("pathlib").Path(d))
                ok = True
            except Exception as e:  # noqa: BLE001 — 실패도 기록(삭제하지 않음)
                m, ok = {"error": repr(e), "stdout": r.stdout[-400:], "stderr": r.stderr[-400:]}, False
            runs.append({"rmw": rmw, "cond": cond, "rep": rep + 1, "ok": ok, "dir": os.path.basename(d), "metrics": m})
            od = (m.get("topics") or {}).get("/odom", {})
            print(f"{rmw:<15} {cond:<14} r{rep + 1} ok={ok} odom loss%={od.get('loss_pct')} age p99={(od.get('age_ms') or {}).get('p99')} "
                  f"stale={od.get('stale_over_200ms')} rec={(od.get('outage') or {}).get('recovery_ms')}", flush=True)
json.dump(runs, open(os.path.join(out, "runs.json"), "w"), indent=1)


def agg(vals):
    v = [x for x in vals if x is not None]
    if not v:
        return "—"
    return f"{statistics.mean(v):.1f}" + (f"±{statistics.stdev(v):.1f}" if len(v) > 1 else "")


lines = ["| RMW | 조건 | 토픽 | 손실 % | Age p50 ms | Age p99 ms | Age max ms | 오래된(>200 ms) | 복구 ms | 백로그 | 대역폭 kbit/s | CPU pub/mon/zenohd % | RSS max MB |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
for cond in conds:
    for rmw in rmws:
        rs = [r for r in runs if r["rmw"] == rmw and r["cond"] == cond and r["ok"]]
        for topic in ("/scan", "/imu", "/odom"):
            T = [r["metrics"]["topics"][topic] for r in rs]
            res = [r["metrics"].get("resources", {}) for r in rs]
            cpu = "/".join(agg([x.get(n, {}).get("cpu_mean") for x in res]) for n in ("pub", "mon", "zenohd"))
            rss = agg([max((v.get("rss_max_mb", 0) for v in x.values()), default=None) for x in res])
            lines.append(f"| {rmw} | {cond} | {topic} | {agg([t['loss_pct'] for t in T])} | {agg([t['age_ms']['p50'] for t in T])} | "
                         f"{agg([t['age_ms']['p99'] for t in T])} | {agg([t['age_ms']['max'] for t in T])} | {agg([t['stale_over_200ms'] for t in T])} | "
                         f"{agg([(t.get('outage') or {}).get('recovery_ms') for t in T])} | {agg([(t.get('outage') or {}).get('backlog_after_up') for t in T])} | "
                         f"{agg([r['metrics'].get('bandwidth', {}).get('kbit_s') for r in rs])} | {cpu} | {rss} |")
with open(os.path.join(out, "SUMMARY.md"), "w") as fh:
    fh.write(f"발행 {DUR} s, 반복 {reps}회 평균±표준편차(성공 실행만). 실패 실행 수: {sum(1 for r in runs if not r['ok'])}\n\n" + "\n".join(lines) + "\n")
print("MATRIX2_DONE", flush=True)
