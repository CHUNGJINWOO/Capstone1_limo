"""limo_link 가상망 행렬: 조건 × 반복. 각 실행은 새 netns·새 출력 폴더. 요약 SUMMARY.md·runs.json.
추가 계산(사건 로그 대조, 같은 호스트 벽시계):
  stop_after_down_ms : 링크 단절 시각 → Edge 모의 출력이 0이 된 시각 (TTL 200 ms + 출력 주기 20 ms 이내가 기대값)
  motion_after_up_ms : 링크 복구 시각 → Edge 모의 출력이 다시 비영이 된 시각 (새 세션·재무장 포함 복구 시간)
사용: python3 link_probe_matrix.py <새 출력 폴더> [반복=3]
"""
import json
import os
import statistics
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
out = sys.argv[1]
reps = int(sys.argv[2]) if len(sys.argv) > 2 else 3
if os.path.exists(out):
    sys.exit("output exists — use a new folder")
os.makedirs(out)
CONDS = {"normal": ("none", 0), "delay20j5": ("delay 20ms 5ms", 0), "loss5": ("loss 5%", 0),
         "outage1s": ("none", 1), "outage3s": ("none", 3), "delay20_loss5_outage1s": ("delay 20ms 5ms loss 5%", 1)}
DUR = 20
runs = []


def events(path):
    ev = []
    try:
        for line in open(path):
            ev.append(json.loads(line))
    except OSError:
        pass
    return ev


for rep in range(reps):
    for cond, (netem, outage) in CONDS.items():
        d = os.path.join(out, f"{cond}__r{rep + 1}")
        subprocess.run([os.path.join(HERE, "link_probe_run.sh"), netem, str(DUR), str(outage), d], capture_output=True, text=True, timeout=120)
        r = {"cond": cond, "rep": rep + 1}
        try:
            r["central"] = json.load(open(os.path.join(d, "central.json")))
            r["edge"] = json.load(open(os.path.join(d, "edge.json")))
            le = dict(line.split() for line in open(os.path.join(d, "link_events.txt")) if line.strip())
            ee = events(os.path.join(d, "edge.json.events.jsonl"))
            if "down" in le:
                down, up = float(le["down"]) * 1e3, float(le["up"]) * 1e3
                z = [e["wall_ms"] for e in ee if e["kind"] == "output_zero" and e["wall_ms"] >= down]
                nz = [e["wall_ms"] for e in ee if e["kind"] == "output_nonzero" and e["wall_ms"] >= up]
                r["stop_after_down_ms"] = round(z[0] - down, 1) if z else None
                r["motion_after_up_ms"] = round(nz[0] - up, 1) if nz else None
            r["ok"] = True
        except (OSError, ValueError) as e:
            r["ok"], r["error"] = False, repr(e)
        runs.append(r)
        c, e = r.get("central", {}), r.get("edge", {})
        print(f"{cond:<24} r{rep + 1} ok={r['ok']} lost={c.get('lost_events')} grants={c.get('grants')} "
              f"tokage p99={e.get('token_age_ms', {}).get('p99')} stop={r.get('stop_after_down_ms')} motion={r.get('motion_after_up_ms')} "
              f"verdicts={e.get('verdicts')}", flush=True)
json.dump(runs, open(os.path.join(out, "runs.json"), "w"), indent=1)


def agg(v):
    v = [x for x in v if x is not None]
    return "—" if not v else f"{statistics.mean(v):.1f}" + (f"±{statistics.stdev(v):.1f}" if len(v) > 1 else "")


lines = ["| 조건 | 성공 | 링크 상실 판정 | Grant | token 나이 p50/p99/max ms | 유효 명령 최대 간격 ms | 거부 합계 | 단절→출력 0 ms | 복구→출력 재개 ms |",
         "|---|---|---|---|---|---|---|---|---|"]
for cond in CONDS:
    rs = [r for r in runs if r["cond"] == cond and r["ok"]]
    ta = lambda k: agg([r["edge"]["token_age_ms"].get(k) for r in rs])  # noqa: E731
    rej = agg([sum(v for kk, v in r["edge"]["verdicts"].items() if kk.startswith("Rejected")) for r in rs])
    lines.append(f"| {cond} | {len(rs)}/{reps} | {agg([r['central']['lost_events'] for r in rs])} | {agg([r['central']['grants'] for r in rs])} | "
                 f"{ta('p50')}/{ta('p99')}/{ta('max')} | {agg([r['edge']['valid_gap_ms'].get('max') for r in rs])} | {rej} | "
                 f"{agg([r.get('stop_after_down_ms') for r in rs])} | {agg([r.get('motion_after_up_ms') for r in rs])} |")
open(os.path.join(out, "SUMMARY.md"), "w").write("\n".join(lines) + "\n")
print("LINK_MATRIX_DONE")
