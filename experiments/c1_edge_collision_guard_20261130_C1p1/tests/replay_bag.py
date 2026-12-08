#!/usr/bin/env python3
"""보존한 SQLite bag에서 /scan·/tf_static만 읽고 가상의 속도 범위로 C1 기하를 재생한다."""

import argparse
from collections import Counter
import math
from pathlib import Path
import sqlite3
import time

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from c1_guard.geometry import Trial, Window, assess, prepare_scan
from c1_guard.protocol import stamp_ns

TRIAL = Trial()
WINDOWS = {
    "idle": Window(0, 0, 0, 0), "front": Window(0.15, 0.15, 0, 0),
    "rear": Window(-0.15, -0.15, 0, 0), "rotate": Window(0, 0, 0.5, 0.5),
    "arc": Window(0.15, 0.15, 0.5, 0.5),
}


def rows(db, topic):
    return db.execute("""
        SELECT m.timestamp, m.data FROM messages m JOIN topics t ON t.id=m.topic_id
        WHERE t.name=? ORDER BY m.timestamp
    """, (topic,))


def static_mount(db):
    edges = {}
    for _, blob in rows(db, "/tf_static"):
        for tf in deserialize_message(blob, TFMessage).transforms:
            p, q = tf.transform.translation, tf.transform.rotation
            key = tf.header.frame_id, tf.child_frame_id
            if key not in (("base_footprint", "base_link"), ("base_link", "laser_link")):
                continue
            value = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
            if key in edges and edges[key] != value:
                raise ValueError("기록에 서로 다른 고정 TF가 섞여 있음")
            edges[key] = value
    root = edges[("base_footprint", "base_link")]
    laser = edges[("base_link", "laser_link")]
    assert root[:2] == (0.0, 0.0) and root[3:] == (0.0, 0.0, 0.0, 1.0)
    assert laser[3:5] == (0.0, 0.0)
    return (*laser[:2], math.atan2(2 * laser[5] * laser[6], 1 - 2 * laser[5] ** 2)), laser[2] + root[2]


def replay(path, expect_no_clear):
    # immutable=1과 읽기 전용 연결로 원본 bag의 SQLite 잠금/WAL 생성까지 피한다.
    with sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True) as db:
        pose, z = static_mount(db)
        counts = {name: Counter() for name in WINDOWS}
        dt, ages, zeros, timings, widths = [], [], [], [], []
        invalid = Counter()
        last = 0
        first_metadata = None
        for received, blob in rows(db, "/scan"):
            msg = deserialize_message(blob, LaserScan)
            assert msg.header.frame_id == "laser_link"
            stamp = stamp_ns(msg.header.stamp)
            if first_metadata is None:
                first_metadata = (msg.header.frame_id, len(msg.ranges), msg.angle_min, msg.angle_max,
                                  msg.angle_increment, msg.range_min, msg.range_max)
            if last:
                dt.append((stamp - last) / 1e6)
            last = stamp
            ages.append((received - stamp) / 1e6)
            values = np.asarray(msg.ranges)
            zero = np.count_nonzero(values == 0)
            zeros.append(zero / len(values))
            widths.append(abs(msg.angle_max - msg.angle_min) * 180 / math.pi)
            invalid.update(zeros=int(zero), pos_inf=int(np.count_nonzero(np.isposinf(values))),
                           neg_inf=int(np.count_nonzero(np.isneginf(values))),
                           nan=int(np.count_nonzero(np.isnan(values))),
                           max=int(np.count_nonzero(values == msg.range_max)))
            start = time.perf_counter_ns()
            rays = prepare_scan(values, msg.angle_min, msg.angle_max, msg.angle_increment,
                                msg.range_min, msg.range_max, TRIAL)
            for case, window in WINDOWS.items():
                counts[case][assess(rays, pose, window, 0.0, 0.0, TRIAL)] += 1
            timings.append((time.perf_counter_ns() - start) / 1e6)
        odom = db.execute("SELECT COUNT(*) FROM messages m JOIN topics t ON t.id=m.topic_id WHERE t.name='/odom'").fetchone()[0]
    assert ages, "기록에 스캔이 없음"
    print(f"{path.name}: scans={len(ages)}, odom_messages={odom}, TF={pose}, z={z}, first_scan={first_metadata}")
    print(f"fov_deg={min(widths):.2f}..{max(widths):.2f}, interval_ms={np.round(np.percentile(dt, [0,50,95,100]),2)}, "
          f"recorded_age_ms={np.round(np.percentile(ages, [0,50,95,100]),2)}")
    print(f"range_counts={dict(invalid)}, zero_fraction_p50={np.median(zeros):.3f}, "
          f"wall_ms_5_verdicts={np.round(np.percentile(timings, [50,95,100]), 3)}")
    for case, verdicts in counts.items():
        print(case, dict(verdicts))
    if expect_no_clear:
        assert all("CLEAR" not in verdicts for verdicts in counts.values()), counts


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("bags", nargs="+", type=Path)
    parser.add_argument("--expect-no-clear", action="store_true")
    args = parser.parse_args()
    for bag in args.bags:
        replay(bag, args.expect_no_clear)
