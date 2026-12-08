"""C1 원본 모듈을 읽기 전용으로 사용해 220° 스캔의 차단 원인을 계수한다."""
from collections import Counter, defaultdict
from dataclasses import replace
import math
from pathlib import Path
import sqlite3
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

from c1_guard.geometry import Trial, Rectangle, Window, EPS, _ray_intervals, assess, prepare_scan, sweep
from replay_bag import WINDOWS, rows, static_mount

TRIAL = Trial()
OUTER = Rectangle(0, 0, 0, TRIAL.half_length, TRIAL.half_width)
INNER = Rectangle(0, 0, 0, TRIAL.occupied_half_length, TRIAL.occupied_half_width)
V = 0.15
REACTION_DIST = V * TRIAL.reaction
BRAKE_DIST = V * V / (2 * TRIAL.linear_brake)
FRONT_STRIP = Rectangle(OUTER.half_x + (REACTION_DIST + BRAKE_DIST) / 2, 0, 0,
                        (REACTION_DIST + BRAKE_DIST) / 2, OUTER.half_y)


def assess_coverage(rays, mount, areas, shell_exception=None, range_min=None, error=TRIAL.range_error):
    """활성 각도별 원인을 분리한다. 현재 C1과 같은 필요 셀·반사 여유 판정이다."""
    origin = mount[:2]
    directions = np.cos(rays.angles + mount[2]), np.sin(rays.angles + mount[2])
    radius = max(math.hypot(b.x - origin[0], b.y - origin[1]) + math.hypot(b.half_x, b.half_y)
                 for b in areas)
    angle_pad = 2 * radius * math.sin(rays.cell_half_width / 2)
    if shell_exception is None:
        body_exit = 0.0
    else:
        body_exit = np.maximum(_ray_intervals(shell_exception, origin, directions, -angle_pad)[1], 0)
    range_min = rays.near_limit if range_min is None else max(rays.near_limit, range_min)
    hit = np.zeros(len(rays.ranges), dtype=bool)
    need = hit.copy()
    near_fail = hit.copy()
    short = hit.copy()
    real_beam = ~np.isnan(rays.ranges)  # 실제 bag에는 NaN이 없으며 원본 C1의 FOV 가상 셀만 NaN이다.
    for box in areas:
        nr, fr = _ray_intervals(box, origin, directions, angle_pad)
        exists = nr <= fr
        outside = np.maximum(nr, body_exit)
        requested = exists & (fr > outside + EPS)
        need |= requested
        near_fail |= requested & (outside < range_min + error)
        short |= requested & rays.measured & (rays.ranges - error <= fr)
        hit |= exists & rays.measured & (rays.ranges + error >= nr) & (rays.ranges - error <= fr)
    bad = need & real_beam & ~rays.measured
    blind = need & ~real_beam
    reasons = (int(blind.sum()), int(bad.sum()), int(near_fail.sum()), int(short.sum()), int(hit.sum()))
    outcome = "OBSTACLE" if reasons[-1] else "COVERAGE_UNKNOWN" if any(reasons[:-1]) else "CLEAR"
    return outcome, reasons, wrap_degrees(rays.angles[need])


def wrap_degrees(angles):
    return (np.degrees(angles) + 180) % 360 - 180


def interval_summary(values):
    return tuple(float(np.round(x, 4)) for x in np.percentile(values, [0, 50, 100]))


def bags(paths):
    total = Counter()
    for path in paths:
        with sqlite3.connect(path.resolve().as_uri() + "?mode=ro&immutable=1", uri=True) as db:
            mount, z = static_mount(db)
            print("SOURCE", path, "TF", mount, z, flush=True)
            boxsets = {name: sweep(win, 0, 0, TRIAL)[1] for name, win in WINDOWS.items()}
            no_global = replace(TRIAL, margin=0.0, scan_age=0.0, slip_speed=0.0)
            no_global_front = sweep(WINDOWS["front"], 0, 0, no_global)[1]
            counts = defaultdict(Counter)
            columns = defaultdict(list)
            for _, blob in rows(db, "/scan"):
                m = deserialize_message(blob, LaserScan)
                rays = prepare_scan(m.ranges, m.angle_min, m.angle_max, m.angle_increment,
                                    m.range_min, m.range_max, TRIAL)
                assert rays is not None and rays.known_count
                for name, boxes in boxsets.items():
                    outcome, stats, _ = assess_coverage(rays, mount, boxes, INNER)
                    assert outcome == assess(rays, mount, WINDOWS[name], 0, 0, TRIAL)
                    counts[name][outcome] += 1
                    for kind, beams in zip(("blind", "invalid", "near", "short", "hit"), stats):
                        counts[name][kind] += int(beams > 0)
                        if name == "front":
                            columns[kind].append(beams)
                for label, boxes, exclusion in (("outer_minus_inner_only", (OUTER,), INNER),
                                                ("no_global_padding_front", no_global_front, INNER),
                                                ("ideal_front_only", (FRONT_STRIP,), None)):
                    outcome, stats, angles = assess_coverage(rays, mount, boxes, exclusion,
                                                              range_min=.05, error=.02)
                    counts[label][outcome] += 1
                    for kind, beams in zip(("blind", "invalid", "near", "short", "hit"), stats):
                        counts[label][kind] += int(beams > 0)
                        if label == "ideal_front_only":
                            columns["ideal_" + kind].append(beams)
                    if label == "ideal_front_only":
                        columns["ideal_needed"].append(len(angles))
                        columns["ideal_abs_angle"].append(float(np.abs(angles).max()))
            for name, result in counts.items():
                print(name, dict(result))
                for reason, count in result.items():
                    total[name, reason] += count
            for name, values in columns.items():
                print("BEAMS_OR_ANGLE_MIN_MED_MAX", name, interval_summary(values))
    for name in (*WINDOWS, "outer_minus_inner_only", "no_global_padding_front", "ideal_front_only"):
        print("TOTAL", name, {reason: count for (test, reason), count in total.items() if test == name})


def synthetic():
    # 물리적 사각 안의 광선은 생성하지 않는다. 유효한 전방 신호만 채운다.
    pose = (.103, 0., 0.)
    lo, hi = math.radians(-110), math.radians(110)
    n = 441
    delta = (hi - lo) / (n - 1)
    for case, center, expected in (("visible_empty", 4.0, "CLEAR"), ("visible_obstacle", .12, "OBSTACLE")):
        sample = np.full(n, 4.)
        sample[n // 2] = center
        rays = prepare_scan(sample, lo, hi, delta, .05, 10.0, TRIAL)
        old = assess(rays, pose, WINDOWS["front"], 0, 0, TRIAL)
        new = assess_coverage(rays, pose, [FRONT_STRIP], range_min=.05, error=.02)[0]
        assert old == ("OBSTACLE" if center < 1.0 else "COVERAGE_UNKNOWN") and new == expected
        print("SYNTH", case, old, new)
    sample[n // 2] = 0
    rays = prepare_scan(sample, lo, hi, delta, .05, 10.0, TRIAL)
    assert assess_coverage(rays, pose, [FRONT_STRIP], range_min=.05, error=.02)[0] == "COVERAGE_UNKNOWN"
    print("SYNTH visible_missing COVERAGE_UNKNOWN")
    # 후방과 양방향 회전·곡선의 초기 자세에서 새로 진입하는 실제 차체 모서리를 계산한다.
    a, b = OUTER.half_x, OUTER.half_y
    dt = .015
    for label, v, w in (("reverse", -.15, 0), ("spin_l", 0, .5), ("spin_r", 0, -.5),
                        ("arc_l", .15, .5), ("arc_r", .15, -.5),
                        ("reverse_arc_l", -.15, .5), ("reverse_arc_r", -.15, -.5)):
        theta = w * dt
        x = v * dt if not w else v * math.sin(theta) / w
        y = 0 if not w else v * (1 - math.cos(theta)) / w
        points = []
        for cx, cy in ((-a, -b), (-a, b)):
            px = x + math.cos(theta) * cx - math.sin(theta) * cy
            py = y + math.sin(theta) * cx + math.cos(theta) * cy
            angle = math.atan2(py, px - pose[0])
            if (px < -a or abs(py) > b) and abs(angle) > hi:
                points.append((round(px, 6), round(py, 6), round(math.degrees(angle), 3)))
        assert points
        print("SYNTH blind_corner", label, points)
    for label, current, window in (("straight_to_zero", (.15, 0), WINDOWS["idle"]),
                                    ("rotating_to_zero", (0, .5), WINDOWS["idle"]),
                                    ("turning_to_straight", (.15, .5), WINDOWS["front"]),
                                    ("backward_to_straight", (-.15, 0), WINDOWS["front"])):
        sample = np.full(n, 4.)
        rays = prepare_scan(sample, lo, hi, delta, .01, 10., TRIAL)
        actual = assess(rays, pose, window, *current, TRIAL)
        assert actual == "COVERAGE_UNKNOWN"
        print("SYNTH current_and_request", label, actual)
    for label, window in (("zero", WINDOWS["idle"]), ("forward", WINDOWS["front"])):
        model = sweep(window, 0, 0, TRIAL)[1]
        sample = prepare_scan(np.full(n, 4.), lo, hi, delta, .01, 10., TRIAL)
        _, counts, _ = assess_coverage(sample, pose, model, INNER)
        assert counts[0]
        print("ORIG_BOUNDS", label, "rear_x", min(m.x - m.half_x for m in model),
              "forward_x", max(m.x + m.half_x for m in model),
              "max_width_half", max(m.half_y for m in model),
              "required_blind_cells", counts[0])
    print("IDEAL_GEOM", REACTION_DIST, BRAKE_DIST, FRONT_STRIP)


if __name__ == "__main__":
    synthetic()
    bags([Path(p) for p in sys.argv[1:]])
