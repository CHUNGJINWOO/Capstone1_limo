#!/usr/bin/env python3
"""Compact D4 summary of one depth_observe .jsonl run (read-only, no ROS). Reference = LiDAR (no tape measure).

Usage: python3 d4_compact.py <run.jsonl> [--half-width 0.30] [--x-max 2.5]
Prints, for the corridor |y| <= half-width ahead of the robot: clusters seen (aggregated over samples), nearest forward
distance as seen by Depth / LiDAR / local costmap, and Depth-minus-LiDAR differences. Class labels are heuristics.
"""
import argparse
import collections
import json
import statistics as st


def med(v):
    v = [x for x in v if isinstance(x, (int, float))]
    return round(st.median(v), 3) if v else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('jsonl')
    ap.add_argument('--half-width', type=float, default=0.30)
    ap.add_argument('--x-max', type=float, default=2.5)
    a = ap.parse_args()
    rows = [json.loads(l) for l in open(a.jsonl)]
    n = len(rows)
    ready = sum(1 for r in rows if (r.get('depth_status') or {}).get('code') == 'DEPTH_READY')
    print(f'samples={n} depth_ready={ready}/{n} marked_points_median={med([r.get("marked_points") for r in rows])}')
    cells = collections.defaultdict(list)
    for r in rows:
        for c in r.get('clusters', []):
            if abs(c['y']) <= a.half_width and 0.2 <= c['x'] <= a.x_max:
                cells[(round(c['x'] / 0.15), round(c['y'] / 0.15))].append(c)
    print(f'corridor |y|<={a.half_width} m, x<={a.x_max} m: {len(cells)} cluster group(s)')
    for key, cs in sorted(cells.items(), key=lambda kv: min(c['range_min'] for c in kv[1])):
        cls = collections.Counter(c['cls'] for c in cs).most_common(1)[0][0]
        print(f"  seen {len(cs)}/{n} samples  x~{med([c['x'] for c in cs])} y~{med([c['y'] for c in cs])} "
              f"n~{med([c['n'] for c in cs])} z=[{med([c['z_min'] for c in cs])},{med([c['z_max'] for c in cs])}] "
              f"extent={med([max(c['extent_x'], c['extent_y']) for c in cs])} class(hint)={cls}")
    dm = [r.get('marked_forward_min_x') for r in rows]
    dp = [r.get('marked_forward_p10_x') for r in rows]
    dd = [r.get('marked_forward_median_x') for r in rows]
    lm = [r.get('lidar_forward_min_x') for r in rows]
    cl = [(r.get('costmap_local') or {}).get('lethal') for r in rows]
    ci = [(r.get('costmap_local') or {}).get('inflated_or_lethal') for r in rows]
    cg = [(r.get('costmap_global') or {}).get('lethal') for r in rows]
    print('forward nearest (|y|<=0.25 m, from base_footprint), median over samples [seen in N samples]:')
    for name, v in (('depth marked (min)', dm), ('depth marked (p10)', dp), ('depth marked (median)', dd), ('lidar', lm), ('local costmap lethal', cl), ('local costmap inflated', ci), ('global costmap lethal', cg)):
        print(f'  {name:24s} {med(v)}   [{sum(1 for x in v if isinstance(x, (int, float)))}/{n}]')
    d, l = med(dp), med(lm)
    if d is not None and l is not None:
        print(f'  depth(p10) - lidar = {round(d - l, 3)} m (LiDAR is the reference; no tape)')
    elif l is not None and d is None:
        print('  LiDAR sees something ahead but Depth did not mark it  -> possible MISS')
    elif d is not None and l is None:
        print('  Depth marks something ahead that LiDAR does not see at its scan height (expected for legs/overhangs)')


if __name__ == '__main__':
    main()
