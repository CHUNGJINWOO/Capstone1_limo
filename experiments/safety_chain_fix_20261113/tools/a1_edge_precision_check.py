#!/usr/bin/env python3
"""a1_edge_precision_check.py - offline: does A1 (fixed3 fp_test_vec, polygon = approach_footprint_points parameter in float64) classify polygon-edge
points like a crossing-rule test with the polygon the Collision Monitor actually receives (PolygonStamped / Point32 = float32 vertices)?
The monitor side here is a REIMPLEMENTATION of the crossing rule (same formula as obstacle_memory_node.in_footprint); whether the Humble binary uses
exactly this rule is checked live by tools/a1_r1r2_live_test.py E_* scenarios. Points are float32 (as the PointCloud2 carries them).
usage: PYTHONNOUSERSITE=1 python3 tools/a1_edge_precision_check.py <out.json>"""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import a1_regression as A
import numpy as np, rclpy.duration, tf2_ros

core = tf2_ros.BufferCore(rclpy.duration.Duration(seconds=10.0)); n3 = A.R3(A.LAUNCH_OVERRIDES, core, A.FClock())
poly64 = list(n3.fp_poly); poly32 = [(float(np.float32(x)), float(np.float32(y))) for x, y in poly64]


def humble(poly, x, y):
    """Polygon::getPointsInside of nav2_collision_monitor 1.1.20 as disassembled (0xcdf42-0xcdf97): j iterates vertices, i = previous (starts at last);
    edge counted if (p.y <= y_i) == (p.y > y_j); crossing toggles if x_inter > p.x"""
    res = False; i = len(poly) - 1
    for j in range(len(poly)):
        (xi, yi), (xj, yj) = poly[i], poly[j]
        if (y <= yi) == (y > yj):
            if xi + (y - yi) * (xj - xi) / (yj - yi) > x: res = not res
        i = j
    return res


def crossing(poly, x, y):
    inside = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % len(poly)]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1: inside = not inside
    return inside


f32 = lambda v: float(np.float32(v)); out_ = lambda v: float(np.nextafter(np.float32(v), np.float32(np.sign(v) * np.inf))); in_ = lambda v: float(np.nextafter(np.float32(v), np.float32(0.0)))
cases = {'front x=+0.19': (f32(0.19), 0.0), 'rear x=-0.19': (f32(-0.19), 0.0), 'top y=+0.14': (0.0, f32(0.14)), 'bottom y=-0.14': (0.0, f32(-0.14)),
         'front just out': (out_(0.19), 0.0), 'rear just out': (out_(-0.19), 0.0), 'top just out': (0.0, out_(0.14)), 'bottom just out': (0.0, out_(-0.14)),
         'front just in': (in_(0.19), 0.0), 'rear just in': (in_(-0.19), 0.0), 'top just in': (0.0, in_(0.14)), 'bottom just in': (0.0, in_(-0.14))}
rows = {}
for k, (x, y) in cases.items():
    a1_in = bool(n3.fp_test_vec(np.array([[x, y]]))[0][0]); mon32 = crossing(poly32, x, y); mon64 = crossing(poly64, x, y)
    h32 = humble(poly32, x, y)
    rows[k] = dict(x=repr(x), y=repr(y), a1_inside=a1_in, crossing_float32_vertices=mon32, crossing_float64_vertices=mon64, a1_agrees_with_float32_polygon=a1_in == mon32,
                   humble_rule_float32_vertices=h32, a1_agrees_with_humble=a1_in == h32)
for k, v in rows.items(): print(f"{k:18s} A1={v['a1_inside']!s:5} nodeRule_f32={v['crossing_float32_vertices']!s:5} HUMBLE_f32={v['humble_rule_float32_vertices']!s:5} A1==Humble={v['a1_agrees_with_humble']}")
json.dump(dict(poly64=poly64, poly32=poly32, cases=rows, note='monitor side = crossing-rule reimplementation; see live E_* scenarios for the binary'), open(sys.argv[1], 'w'), indent=1)
