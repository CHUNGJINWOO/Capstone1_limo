"""vnet2 1회 실행 폴더를 분석해 metrics.json을 쓴다(측정 원자료는 바꾸지 않음).

지표 정의 (모든 시각은 같은 호스트 벽시계, 가상망에서만 편도 비교가 유효):
  delivered / loss     : 발행기가 보낸 개수(pub.txt) 대비 고유 수신 개수.
  age_ms               : Data Age = 수신 시각 − header.stamp(발행 예정 시각). 발행 지연 + 전달 지연.
  stale (> STALE_MS)   : Age가 STALE_MS를 넘은 표본 수. 제어·추정에 쓰기엔 오래된 자료(사용 쪽에서 버려야 하는 값).
  outage 지표          : 단절 [down, up] 기준
     recovery_ms        up 이후 처음으로 신선한(Age ≤ STALE_MS) 표본이 도착하기까지
     backlog_after_up   up 이후 도착했지만 이미 오래된(Age > STALE_MS) 표본 수 = 단절 중 쌓였다가 늦게 쏟아진 백로그
     backlog_flush_ms   up 이후 마지막 오래된 표본 도착까지(백로그가 비워지는 데 걸린 시간)
     outage_lost        단절 구간 stamp 중 끝내 도착하지 않은 개수
  bandwidth            : 발행 구간 전후 veth 바이트 차이(양방향 합, Edge 쪽 카운터) / 경과 시간.
  cpu/rss              : proc_sampler 1 s 표본(코어 1개 = 100 %).
"""
import csv
import json
import statistics
import sys
from collections import defaultdict
from pathlib import Path

STALE_MS = 200.0
PER = {"/scan": 0.1, "/imu": 0.01, "/odom": 0.02}


def q(v, p):
    s = sorted(v)
    return round(s[min(len(s) - 1, int(round(p * (len(s) - 1))))], 2) if s else None


def analyze(run: Path) -> dict:
    sent = {}
    for line in (run / "pub.txt").read_text().splitlines():
        if line.startswith("PUB_DONE"):
            sent = eval(line.split("sent=", 1)[1])  # noqa: S307 — 우리 발행기가 쓴 dict 리터럴만 읽는다
    ev = {}
    if (run / "link_events.txt").exists():
        for line in (run / "link_events.txt").read_text().splitlines():
            k, t = line.split()
            ev[k] = float(t)
    rows = defaultdict(list)
    tf_static_ok = False
    with open(run / "samples.csv") as fh:
        for r in csv.DictReader(fh):
            if r["topic"] == "/tf_static":
                tf_static_ok = r["ok"] == "1"
                continue
            rows[r["topic"]].append((int(r["k"]), float(r["stamp"]), float(r["recv"]), r["ok"] == "1"))
    out = {"rmw": (run / "env.txt").read_text().strip().splitlines() if (run / "env.txt").exists() else [], "tf_static_ok": tf_static_ok,
           "link_events": ev, "topics": {}}
    for topic, per in PER.items():
        rs = sorted(rows.get(topic, []), key=lambda r: r[2])
        n_sent = sent.get(topic.strip("/"), 0)
        ks = [r[0] for r in rs]
        uniq = set(ks)
        reorder = sum(1 for i in range(1, len(ks)) if ks[i] < max(ks[:i]) ) if len(ks) < 5000 else None
        if reorder is None:  # 큰 표본에서 O(n^2) 피함
            mx, reorder = -1, 0
            for k in ks:
                if k < mx:
                    reorder += 1
                mx = max(mx, k)
        age = [(r[2] - r[1]) * 1e3 for r in rs]
        gaps = [(rs[i][2] - rs[i - 1][2]) * 1e3 for i in range(1, len(rs))]
        t = {"sent": n_sent, "delivered": len(uniq), "loss_pct": round(100 * (n_sent - len(uniq)) / n_sent, 2) if n_sent else None,
             "duplicates": len(ks) - len(uniq), "reordered": reorder, "content_mismatch": sum(1 for r in rs if not r[3]),
             "age_ms": {"p50": q(age, .5), "p95": q(age, .95), "p99": q(age, .99), "max": q(age, 1.0)},
             "stale_over_200ms": sum(1 for a in age if a > STALE_MS), "max_gap_ms": round(max(gaps), 1) if gaps else None}
        if "down" in ev and "up" in ev:
            down, up = ev["down"], ev["up"]
            after = [r for r in rs if r[2] >= up]
            fresh = next((r for r in after if (r[2] - r[1]) * 1e3 <= STALE_MS), None)
            old = [r for r in after if (r[2] - r[1]) * 1e3 > STALE_MS]
            in_outage = {k for k in range(int(round(down / per)), int(round(up / per)) + 1)}
            t["outage"] = {"recovery_ms": round((fresh[2] - up) * 1e3, 1) if fresh else None,
                           "backlog_after_up": len(old), "backlog_flush_ms": round((old[-1][2] - up) * 1e3, 1) if old else 0.0,
                           "outage_stamps": len(in_outage), "outage_lost": len(in_outage - uniq),
                           "last_before_down_ms": round((down - max((r[2] for r in rs if r[2] < down), default=down)) * 1e3, 1)}
        out["topics"][topic] = t
    try:
        b = json.loads((run / "link_before.json").read_text())
        a = json.loads((run / "link_after.json").read_text())
        st = lambda d: d["edge"][0]["stats64"]  # noqa: E731
        dt = a["t"] - b["t"]
        by = (st(a)["rx"]["bytes"] - st(b)["rx"]["bytes"]) + (st(a)["tx"]["bytes"] - st(b)["tx"]["bytes"])
        pk = (st(a)["rx"]["packets"] - st(b)["rx"]["packets"]) + (st(a)["tx"]["packets"] - st(b)["tx"]["packets"])
        out["bandwidth"] = {"window_s": round(dt, 2), "kbit_s": round(by * 8 / dt / 1e3, 1), "pkt_s": round(pk / dt, 1),
                            "edge_tx_bytes": st(a)["tx"]["bytes"] - st(b)["tx"]["bytes"], "edge_rx_bytes": st(a)["rx"]["bytes"] - st(b)["rx"]["bytes"]}
    except (OSError, KeyError, ValueError, IndexError) as e:
        out["bandwidth"] = {"error": str(e)}
    res = defaultdict(lambda: {"cpu": [], "rss": []})
    if (run / "proc.csv").exists():
        for r in csv.DictReader(open(run / "proc.csv")):
            if int(r["pids"]) > 0:
                res[r["name"]]["cpu"].append(float(r["cpu_pct"]))
                res[r["name"]]["rss"].append(float(r["rss_mb"]))
    out["resources"] = {k: {"cpu_mean": round(statistics.mean(v["cpu"]), 1), "cpu_max": max(v["cpu"]), "rss_max_mb": max(v["rss"])}
                        for k, v in res.items() if v["cpu"]}
    (run / "metrics.json").write_text(json.dumps(out, indent=1))
    return out


if __name__ == "__main__":
    print(json.dumps(analyze(Path(sys.argv[1])), indent=1))
