#!/usr/bin/env python3
"""shadow_approach.py - memory-only re-computation of the Humble nav2_collision_monitor 1.1.20 limits (approach + StopZone), as disassembled:
  approach   getCollisionTime: pre-check points_inside >= max_points -> 0.0; else for time = 0.0, step, .. <= time_before_collision: projectState(step);
             transformPoints(pose); if points_inside > max_points -> return time. No collision -> -1. Speed ratio = time / time_before_collision.
  StopZone   points_inside > max_points -> 0.
  inside     getPointsInside: i = previous vertex (starts at the last), j = current; edge counted if (p.y <= y_i) == (p.y > y_j); toggle if x_inter > p.x.
Points and footprint vertices are float32 values (PointCloud2 / Point32). Used by tools/shadow_approach_offline.py and (copied as a function) by the
candidate Gate v4. A violation 'monitor output > memory-only bound' means the monitor is NOT applying the remembered points (or this model is wrong:
validated offline against recorded runs where the memory is applied)."""
import math
import numpy as np

FP32 = [(float(np.float32(x)), float(np.float32(y))) for x, y in ((0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14))]


def inside_count(P, poly=FP32):
    if len(P) == 0: return 0
    x, y = P[:, 0], P[:, 1]; res = np.zeros(len(P), dtype=bool); i = len(poly) - 1
    with np.errstate(divide='ignore', invalid='ignore'):
        for j in range(len(poly)):
            (xi, yi), (xj, yj) = poly[i], poly[j]
            cond = (y <= yi) == (y > yj)
            xint = xi + (y - yi) * (xj - xi) / np.where(cond, yj - yi, 1.0)
            res ^= cond & (xint > x); i = j
    return int(res.sum())


def collision_time(P, v, w, poly=FP32, max_points=1, tbc=1.0, step=0.05):
    if inside_count(P, poly) >= max_points: return 0.0
    px = py = th = 0.0; vx, vy = v, 0.0; t = 0.0
    while t <= tbc + 1e-12:
        dth = w * step; c, s = math.cos(dth), math.sin(dth)
        px += vx * step; py += vy * step; th += dth; vx, vy = vx * c - vy * s, vx * s + vy * c
        ct, st = math.cos(th), math.sin(th); dx, dy = P[:, 0] - px, P[:, 1] - py
        Q = np.stack([dx * ct + dy * st, -dx * st + dy * ct], axis=1)
        if inside_count(Q, poly) > max_points: return t
        t += step
    return -1.0


def memory_only_ratio(P, v, w, poly=FP32, max_points=1):
    """speed ratio the monitor must apply because of these points alone (1.0 = no limit)"""
    P = np.asarray([p for p in P if abs(p[0]) < 50], dtype=np.float64).reshape(-1, 2)   # drop the far sentinel
    if len(P) == 0: return 1.0
    if inside_count(P, poly) > max_points: return 0.0                                     # StopZone (same rectangle in the yaml)
    if abs(v) < 1e-9 and abs(w) < 1e-9: return 1.0
    ct = collision_time(P, v, w, poly, max_points)
    return 1.0 if ct < 0.0 else min(1.0, ct / 1.0)
