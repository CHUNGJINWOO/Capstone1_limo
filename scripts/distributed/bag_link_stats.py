"""rosbag2에서 토픽별 "수신 품질"을 계산하는 읽기 전용 분석 도구.

왜 필요한가
  분산 구성(LIMO 센서 → 네트워크 → 노트북)의 기준선은 "노트북이 실제로 몇 Hz로, 얼마나 끊김 없이 받았는가"이다.
  rosbag2는 각 메시지의 **수신 시각**(recorder가 받은 노트북 시계, bag timestamp)을 저장하므로
  수신 간격(gap)과 유효 주파수를 계산할 수 있다.

측정 항목 (토픽별)
  count, 첫/마지막 수신 시각, 유효 Hz = (count-1)/(마지막-첫), 수신 간격 p50/p95/p99/max [ms],
  header.stamp가 있는 메시지는 "수신 시각 - 센서 stamp" [ms] (= 전송 지연 + 두 장비 시계 차이).
주의 (해석 한계)
  * 두 장비 시계가 동기화됐다는 근거가 없으면 stamp 차이는 지연이 아니라 "지연 + 시계 오프셋"이다
    (서로 다른 호스트의 시계를 직접 비교하지 않는다는 원칙). 그래서 절대값 대신 분포의 폭(p95-p50)을 함께 본다.
  * 낮은 Hz가 네트워크 손실 때문인지, 기록기 QoS(Reliable/BestEffort 불일치), discovery 지연, 발행 측 문제인지는
    bag만으로 단정할 수 없다. 이 도구는 관측값만 낸다.
사용: python3 -s bag_link_stats.py <bag_dir> [--json out.json]
"""
from __future__ import annotations

import argparse
import json
import sys

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bag")
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    recv: dict[str, list[int]] = {}
    age: dict[str, list[float]] = {}
    cls_cache = {}
    while r.has_next():
        topic, data, t_ns = r.read_next()
        recv.setdefault(topic, []).append(t_ns)
        ty = types[topic]
        if ty not in cls_cache:
            try:
                cls_cache[ty] = get_message(ty)
            except Exception:
                cls_cache[ty] = None
        c = cls_cache[ty]
        if c is not None and hasattr(c, "header") or (c is not None and "header" in getattr(c, "_fields_and_field_types", {})):
            try:
                m = deserialize_message(data, c)
                st = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
                if st > 0:
                    age.setdefault(topic, []).append((t_ns - st) / 1e6)
            except Exception:
                pass
    out = {}
    for topic, ts in sorted(recv.items()):
        ts_a = np.array(sorted(ts), dtype=np.int64)
        d = {"type": types[topic], "count": int(len(ts_a))}
        if len(ts_a) > 1:
            span = (ts_a[-1] - ts_a[0]) / 1e9
            gaps = np.diff(ts_a) / 1e6
            d.update({"span_s": round(span, 3), "eff_hz": round((len(ts_a) - 1) / span, 3) if span > 0 else None,
                      "gap_ms": {q: round(float(np.percentile(gaps, p)), 1) for q, p in (("p50", 50), ("p95", 95), ("p99", 99))}
                      | {"max": round(float(gaps.max()), 1)}})
        if topic in age and age[topic]:
            g = np.array(age[topic])
            d["recv_minus_stamp_ms"] = {"p50": round(float(np.percentile(g, 50)), 1), "p95": round(float(np.percentile(g, 95)), 1),
                                        "max": round(float(g.max()), 1), "min": round(float(g.min()), 1),
                                        "note": "includes unknown clock offset between hosts"}
        out[topic] = d
    txt = json.dumps(out, indent=1)
    if a.json:
        open(a.json, "w").write(txt)
    print(txt)


if __name__ == "__main__":
    sys.exit(main())
