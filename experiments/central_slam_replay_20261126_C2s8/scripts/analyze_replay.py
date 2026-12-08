#!/usr/bin/env python3
"""Central SLAM 재생 결과 분석 — 온보드(LIMO 기록) 결과와 Central(노트북 재계산) 결과를 같은 입력 stamp 기준으로 비교한다.

입력
  ref_bag   : 원본 rosbag의 해시 대조 사본(읽기 전용으로 열림). 온보드 /odom_nav2(F4 결과 재발행), /tf(map→odom 등), /scan.
  ref_map   : 온보드 저장 지도 폴더(map.yaml, map.pgm).
  run_dir   : run_replay.sh 출력 폴더(out_bag, central_map.*, proc.csv, topic_info_*.txt).
출력: run_dir/analysis.json (그리고 표준 출력 요약).

지표 정의 (모두 같은 호스트·같은 벽시계에서 측정 → 시계 오차 없음)
  - 재생 충실도: 재생된 /scan의 수신 간격 오프셋 − 원본 기록 오프셋 (재생기 타이밍 오차).
  - Central 처리 지연: 같은 stamp의 /scan 수신 → /odometry/lidar_odom 수신 (벽시계).
  - Data Age: 수신 벽시각 − (그 메시지 stamp가 sim 시계로 나타난 벽시각). /clock 기록으로 sim→wall 대응을 만든다.
    재생에서는 "센서가 측정한 순간"이 sim 시각이므로, Age는 원래 센서 stamp 지연(~0.1 s, 온보드와 동일) + Central 처리 시간이다.
  - 궤적 차이: 같은 stamp에서 온보드 F4 vs Central F4(odom 좌표), 온보드 vs Central map→base_footprint(map 좌표).
  - 지도 차이: 두 점유 격자를 원점·해상도로 정렬해 알려진 셀·점유 IoU·공통 알려진 셀 일치율(평행이동 탐색 포함).
한계: SLAM(async)은 스레드 타이밍에 따라 실행마다 결과가 조금씩 달라질 수 있다 → 반복 실행으로 분산을 본다.
"""
import bisect
import csv
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def stamp_ns(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


def read_bag(uri, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    cls = {t: get_message(types[t]) for t in topics if t in types}
    while r.has_next():
        topic, data, t = r.read_next()
        yield topic, deserialize_message(data, cls[topic]), t


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def pct(v, p):
    if not v:
        return None
    s = sorted(v)
    return s[min(len(s) - 1, int(round(p / 100 * (len(s) - 1))))]


def stats(v, unit_scale=1.0, nd=4):
    if not v:
        return {"n": 0}
    a = [x * unit_scale for x in v]
    return {"n": len(a), "mean": round(float(np.mean(a)), nd), "p50": round(pct(a, 50), nd), "p95": round(pct(a, 95), nd),
            "p99": round(pct(a, 99), nd), "max": round(max(a), nd), "min": round(min(a), nd)}


def compose(a, b):
    """2D 강체 변환 합성 a∘b, 각 (x, y, yaw)."""
    x, y, t = a
    return (x + math.cos(t) * b[0] - math.sin(t) * b[1], y + math.sin(t) * b[0] + math.cos(t) * b[1], wrap(t + b[2]))


def tf_series(msgs, parent, child):
    """(stamp_ns, recv_ns, (x,y,yaw)) 목록, stamp 순."""
    out = []
    for m, recv in msgs:
        for tr in m.transforms:
            if tr.header.frame_id == parent and tr.child_frame_id == child:
                tt = tr.transform
                out.append((stamp_ns(tr.header), recv, (tt.translation.x, tt.translation.y, yaw_of(tt.rotation))))
    out.sort(key=lambda r: r[0])
    return out


def nearest(series, keys, t):
    i = bisect.bisect_left(keys, t)
    best = None
    for j in (i - 1, i):
        if 0 <= j < len(series) and (best is None or abs(series[j][0] - t) < abs(series[best][0] - t)):
            best = j
    return series[best] if best is not None else None


def load_map(yaml_path):
    y = yaml.safe_load(open(yaml_path))
    p = Path(yaml_path).parent / y["image"]
    with open(p, "rb") as fh:
        assert fh.readline().strip() == b"P5"
        line = fh.readline()
        while line.startswith(b"#"):
            line = fh.readline()
        w, h = map(int, line.split())
        maxv = int(fh.readline())
        img = np.frombuffer(fh.read(w * h), dtype=np.uint8).reshape(h, w)
    assert maxv == 255
    # map_saver trinary: 0 = 점유, 254 = 빈칸, 205 = 미지. 영상 첫 행이 지도 위쪽(+y) → 뒤집어 행=+y 방향으로.
    grid = np.full(img.shape, -1, dtype=np.int8)
    grid[img == 0] = 1
    grid[img == 254] = 0
    return np.flipud(grid), float(y["resolution"]), y["origin"]


def compare_maps(ref_yaml, cen_yaml, search=20):
    a, ra, oa = load_map(ref_yaml)
    b, rb, ob = load_map(cen_yaml)
    assert abs(ra - rb) < 1e-9, "resolution differs"
    res = ra
    # 공통 세계 좌표 격자에 배치(원점 차이는 셀 단위로 반올림 — 두 지도 모두 같은 해상도·축 정렬).
    dx = int(round((ob[0] - oa[0]) / res))
    dy = int(round((ob[1] - oa[1]) / res))

    def metrics(sx, sy):
        x0 = min(0, dx + sx)
        y0 = min(0, dy + sy)
        x1 = max(a.shape[1], dx + sx + b.shape[1])
        y1 = max(a.shape[0], dy + sy + b.shape[0])
        A = np.full((y1 - y0, x1 - x0), -1, np.int8)
        B = A.copy()
        A[-y0:-y0 + a.shape[0], -x0:-x0 + a.shape[1]] = a
        B[dy + sy - y0:dy + sy - y0 + b.shape[0], dx + sx - x0:dx + sx - x0 + b.shape[1]] = b
        both = (A >= 0) & (B >= 0)
        occ_i = np.sum((A == 1) & (B == 1))
        occ_u = np.sum((A == 1) | (B == 1))
        free_i = np.sum((A == 0) & (B == 0))
        free_u = np.sum((A == 0) | (B == 0))
        return {"shift_cells": [sx, sy], "known_ref": int(np.sum(A >= 0)), "known_central": int(np.sum(B >= 0)),
                "known_both": int(both.sum()), "agree_on_known_both": round(float(np.sum((A == B) & both) / max(1, both.sum())), 4),
                "occupied_iou": round(float(occ_i / max(1, occ_u)), 4), "free_iou": round(float(free_i / max(1, free_u)), 4),
                "known_union_iou": round(float(both.sum() / max(1, np.sum((A >= 0) | (B >= 0)))), 4)}

    def chamfer(sx, sy):
        """벽 위치 차이: Central 점유 셀마다 가장 가까운 온보드 점유 셀까지 거리[m] (점유 IoU는 1셀 어긋남에도 크게 떨어지므로 보완)."""
        H = max(a.shape[0], dy + sy + b.shape[0]) - min(0, dy + sy)
        W = max(a.shape[1], dx + sx + b.shape[1]) - min(0, dx + sx)
        x0, y0 = min(0, dx + sx), min(0, dy + sy)
        INF = 10 ** 6
        D = np.full((H, W), INF, np.int64)
        D[-y0:-y0 + a.shape[0], -x0:-x0 + a.shape[1]][a == 1] = 0
        # 2-pass 3-4 chamfer 거리 변환(셀 단위×3) — 외부 라이브러리 없이 근사 유클리드 거리.
        for y in range(H):
            row, prev = D[y], D[y - 1] if y else None
            for x in range(W):
                v = row[x]
                if x:
                    v = min(v, row[x - 1] + 3)
                if prev is not None:
                    v = min(v, prev[x] + 3, prev[x - 1] + 4 if x else INF, prev[x + 1] + 4 if x + 1 < W else INF)
                row[x] = v
        for y in range(H - 1, -1, -1):
            row, nxt = D[y], D[y + 1] if y + 1 < H else None
            for x in range(W - 1, -1, -1):
                v = row[x]
                if x + 1 < W:
                    v = min(v, row[x + 1] + 3)
                if nxt is not None:
                    v = min(v, nxt[x] + 3, nxt[x + 1] + 4 if x + 1 < W else INF, nxt[x - 1] + 4 if x else INF)
                row[x] = v
        Bocc = np.zeros((H, W), bool)
        Bocc[dy + sy - y0:dy + sy - y0 + b.shape[0], dx + sx - x0:dx + sx - x0 + b.shape[1]] = b == 1
        d = D[Bocc] / 3.0 * res
        return {"n_occ_central": int(Bocc.sum()), "p50_m": round(float(np.percentile(d, 50)), 3),
                "p90_m": round(float(np.percentile(d, 90)), 3), "p95_m": round(float(np.percentile(d, 95)), 3),
                "within_0p10m": round(float(np.mean(d <= 0.10)), 4), "within_0p25m": round(float(np.mean(d <= 0.25)), 4)}

    base = metrics(0, 0)
    best = base
    for sx in range(-search, search + 1, 2):
        for sy in range(-search, search + 1, 2):
            m = metrics(sx, sy)
            if m["agree_on_known_both"] > best["agree_on_known_both"]:
                best = m
    return {"resolution": res, "ref_size": [int(a.shape[1]), int(a.shape[0])], "central_size": [int(b.shape[1]), int(b.shape[0])],
            "origin_ref": oa, "origin_central": ob, "aligned_by_origin": base, "best_translation_search": best,
            "wall_distance_central_to_onboard_aligned_by_origin": chamfer(0, 0)}


def main():
    ref_bag, ref_map, run = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
    res = {"run_dir": run.name}

    # ---------- 온보드 기준
    ref_scan, ref_odom, ref_tf = {}, {}, []
    for topic, m, t in read_bag(ref_bag, ["/scan", "/odom_nav2", "/tf"]):
        if topic == "/scan":
            ref_scan[stamp_ns(m.header)] = t
        elif topic == "/odom_nav2":
            p = m.pose.pose
            ref_odom[stamp_ns(m.header)] = (p.position.x, p.position.y, yaw_of(p.orientation))
        else:
            ref_tf.append((m, t))
    ref_m2o = tf_series(ref_tf, "map", "odom")
    ref_o2b = {s: v for s, _, v in tf_series(ref_tf, "odom", "base_footprint")}

    # ---------- Central 출력
    clock, scan_recv, odom_recv, cen_odom, cen_tf, tf_static_edges = [], {}, {}, {}, [], Counter()
    f4_lat = []
    for topic, m, t in read_bag(run / "out_bag", ["/clock", "/scan", "/odometry/lidar_odom", "/odom_nav2", "/tf", "/tf_static",
                                                  "/diagnostics/f4_latency"]):
        if topic == "/clock":
            clock.append((m.clock.sec * 1_000_000_000 + m.clock.nanosec, t))
        elif topic == "/scan":
            scan_recv[stamp_ns(m.header)] = t
        elif topic == "/odometry/lidar_odom":
            odom_recv[stamp_ns(m.header)] = t
        elif topic == "/odom_nav2":
            p = m.pose.pose
            cen_odom[stamp_ns(m.header)] = (p.position.x, p.position.y, yaw_of(p.orientation))
        elif topic == "/tf":
            cen_tf.append((m, t))
        elif topic == "/tf_static":
            for tr in m.transforms:
                tf_static_edges[(tr.header.frame_id, tr.child_frame_id)] += 1
        elif topic == "/diagnostics/f4_latency":
            f4_lat.append(list(m.data))

    # sim→wall 대응(/clock 기록). 재생 중 sim 시각 s가 나타난 벽시각을 선형 보간으로 구한다.
    clock.sort()
    cs = [c for c, _ in clock]
    cw = [w for _, w in clock]

    def wall_at(sim_ns):
        i = bisect.bisect_left(cs, sim_ns)
        if i <= 0:
            return cw[0] + (sim_ns - cs[0])
        if i >= len(cs):
            return cw[-1] + (sim_ns - cs[-1])
        f = (sim_ns - cs[i - 1]) / max(1, cs[i] - cs[i - 1])
        return cw[i - 1] + f * (cw[i] - cw[i - 1])

    back = sum(1 for i in range(1, len(cs)) if cs[i] < cs[i - 1])
    slope = (cs[-1] - cs[0]) / max(1, cw[-1] - cw[0]) if len(cs) > 1 else None
    res["clock"] = {"n": len(cs), "backward_steps": back, "sim_per_wall": round(slope, 5) if slope else None,
                    "sim_span_s": round((cs[-1] - cs[0]) / 1e9, 2) if cs else None}

    # ---------- 재생 충실도
    common = sorted(set(ref_scan) & set(scan_recv))
    if common:
        r0, c0 = ref_scan[common[0]], scan_recv[common[0]]
        k = slope or 1.0  # 재생 배속(sim/wall). 1배속이 아니면 벽시간 오프셋을 sim 기준으로 환산해 비교
        dev = [((scan_recv[s] - c0) * k - (ref_scan[s] - r0)) / 1e6 for s in common]
        res["playback"] = {"scans_ref": len(ref_scan), "scans_received": len(scan_recv), "missing": len(set(ref_scan) - set(scan_recv)),
                           "timing_offset_ms": stats(dev, nd=2)}

    # ---------- F4: 개수·stamp 보존·처리 지연·Data Age
    proc = [(odom_recv[s] - scan_recv[s]) / 1e6 for s in odom_recv if s in scan_recv]
    age_scan = [(scan_recv[s] - wall_at(s)) / 1e6 for s in scan_recv]
    age_odom = [(odom_recv[s] - wall_at(s)) / 1e6 for s in odom_recv]
    res["f4_central"] = {"outputs": len(odom_recv), "inputs": len(scan_recv), "stamps_equal_to_scan": sum(1 for s in odom_recv if s in scan_recv),
                         "scan_to_odom_ms": stats(proc, nd=2), "data_age_scan_ms": stats(age_scan, nd=1), "data_age_odom_ms": stats(age_odom, nd=1),
                         "onboard_record_scan_to_odom_ms": stats([(r - ref_scan[s]) / 1e6 for s, r in
                                                                 ((s, t) for s, t in _ref_odom_recv(ref_bag).items()) if s in ref_scan], nd=2)}
    # 오래된 샘플: Age가 (재생 sim 주기 0.1 s + 기준 0.1 s) 의 3배(=0.6 s)를 넘은 F4 출력 수, 백로그: 처리 지연 > 스캔 주기(100 ms).
    res["f4_central"]["stale_odom_over_600ms"] = sum(1 for a in age_odom if a > 600)
    res["f4_central"]["backlog_proc_over_100ms"] = sum(1 for p in proc if p > 100)

    # ---------- 궤적: odom 좌표(F4 vs F4)
    both = sorted(set(ref_odom) & set(cen_odom))
    dpos = [math.hypot(cen_odom[s][0] - ref_odom[s][0], cen_odom[s][1] - ref_odom[s][1]) for s in both]
    dyaw = [abs(wrap(cen_odom[s][2] - ref_odom[s][2])) for s in both]

    def path_len(d, keys):
        return sum(math.hypot(d[keys[i]][0] - d[keys[i - 1]][0], d[keys[i]][1] - d[keys[i - 1]][1]) for i in range(1, len(keys)))
    res["odom_frame_f4_vs_onboard"] = {"matched": len(both), "onboard_only": len(set(ref_odom) - set(cen_odom)),
                                       "central_only": len(set(cen_odom) - set(ref_odom)),
                                       "pos_diff_m": stats(dpos), "yaw_diff_deg": stats(dyaw, 180 / math.pi, 3),
                                       "final_pos_diff_m": round(dpos[-1], 4) if dpos else None,
                                       "path_len_onboard_m": round(path_len(ref_odom, both), 3), "path_len_central_m": round(path_len(cen_odom, both), 3)}

    # ---------- TF 발행 권한과 timestamp
    edges = Counter()
    for m, _ in cen_tf:
        for tr in m.transforms:
            edges[(tr.header.frame_id, tr.child_frame_id)] += 1
    cen_m2o = tf_series(cen_tf, "map", "odom")
    cen_o2b = {s: v for s, _, v in tf_series(cen_tf, "odom", "base_footprint")}
    m2o_future = [(s - _sim_at_recv(r, cw, cs)) / 1e6 for s, r, _ in cen_m2o]
    ref_m2o_future = [(s - r) / 1e6 for s, r, _ in ref_m2o]  # 온보드: 기록기 수신 시각(벽시계 = 실제 시각)
    o2b_eq = sum(1 for s in cen_o2b if s in odom_recv)
    res["tf"] = {"central_tf_edges": {f"{p}->{c}": n for (p, c), n in edges.items()},
                 "central_tf_static_edges": {f"{p}->{c}": n for (p, c), n in tf_static_edges.items()},
                 "publishers": _publishers(run),
                 "odom_to_base_stamp_equals_f4_stamp": f"{o2b_eq}/{len(cen_o2b)}",
                 "map_to_odom_stamp_minus_now_ms_central": stats(m2o_future, nd=1),
                 "map_to_odom_stamp_minus_now_ms_onboard": stats(ref_m2o_future, nd=1)}

    # ---------- map 좌표 궤적(map→odom ∘ odom→base_footprint), 같은 스캔 stamp에서
    rk = [s for s, _, _ in ref_m2o]
    ck = [s for s, _, _ in cen_m2o]
    dmp, dmy, gaps = [], [], []
    for s in sorted(set(ref_o2b) & set(cen_o2b)):
        a = nearest(ref_m2o, rk, s)
        b = nearest(cen_m2o, ck, s)
        if a is None or b is None:
            continue
        gaps.append(max(abs(a[0] - s), abs(b[0] - s)) / 1e6)
        pa = compose(a[2], ref_o2b[s])
        pb = compose(b[2], cen_o2b[s])
        dmp.append(math.hypot(pa[0] - pb[0], pa[1] - pb[1]))
        dmy.append(abs(wrap(pa[2] - pb[2])))
    res["map_frame_pose_vs_onboard"] = {"matched": len(dmp), "pos_diff_m": stats(dmp), "yaw_diff_deg": stats(dmy, 180 / math.pi, 3),
                                        "final_pos_diff_m": round(dmp[-1], 4) if dmp else None, "tf_lookup_gap_ms": stats(gaps, nd=1)}

    # ---------- 지도 비교
    cm = run / "central_map.yaml"
    if cm.exists():
        res["map_compare"] = compare_maps(ref_map / "map.yaml", cm)

    # ---------- CPU/RAM
    per = defaultdict(lambda: {"cpu": [], "rss": []})
    pc = run / "proc.csv"
    if pc.exists():
        for row in csv.DictReader(open(pc)):
            if int(row["pids"]) > 0:
                per[row["name"]]["cpu"].append(float(row["cpu_pct"]))
                per[row["name"]]["rss"].append(float(row["rss_mb"]))
    res["resources"] = {k: {"cpu_pct": stats(v["cpu"], nd=1), "rss_mb_max": round(max(v["rss"]), 1) if v["rss"] else None}
                        for k, v in per.items()}
    (run / "analysis.json").write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print(json.dumps(res, indent=1, ensure_ascii=False))


_REF_ODOM_RECV = {}


def _ref_odom_recv(ref_bag):
    """온보드 기록에서 /odom_nav2 기록 시각(stamp→recv). 온보드의 스캔→F4 출력 지연 비교용."""
    if not _REF_ODOM_RECV:
        for _, m, t in read_bag(ref_bag, ["/odom_nav2"]):
            _REF_ODOM_RECV[stamp_ns(m.header)] = t
    return _REF_ODOM_RECV


def _sim_at_recv(recv_wall, cw, cs):
    i = bisect.bisect_right(cw, recv_wall) - 1
    if i < 0:
        return cs[0]
    return cs[i] + (recv_wall - cw[i])  # 직전 /clock 값 + 경과 벽시간(1배속 가정, sim_per_wall로 확인)


def _publishers(run):
    out = {}
    for name in ("topic_info_tf.txt", "topic_info_tf_static.txt"):
        p = run / name
        if not p.exists():
            continue
        text = p.read_text().split("Subscription count")[0]
        out[name.replace("topic_info_", "").replace(".txt", "")] = [ln.split(":", 1)[1].strip() for ln in text.splitlines()
                                                                     if ln.strip().startswith("Node name:")]
    return out


if __name__ == "__main__":
    main()
