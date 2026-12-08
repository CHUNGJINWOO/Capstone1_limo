"""Pure (ROS-free) scan-to-map consistency score used by localization_check_node.py and the laptop functional test.

Given the SAVED map (canonical grid: free 255 / occupied 0 / unknown 128, row 0 = top), a candidate sensor pose in the map frame and one
LiDAR scan, project the scan end points into the map and measure the fraction that lie within `tol_m` of an occupied cell.
A robot localized correctly on the right map scores high; a wrong pose (or the wrong map) scores low. This is a CHECK, not a localizer.
Thresholds are unvalidated on the real robot (open item): see GOOD_SCORE / WARN_SCORE."""
import math

import numpy as np

GOOD_SCORE = 0.60
WARN_SCORE = 0.35


def occupied_distance_m(canon, res):
    """distance (m) from every cell to the nearest occupied cell (brute-force-free: uses cv2.distanceTransform if present, else scipy, else numpy fallback)."""
    occ = (canon == 0)
    try:
        import cv2
        src = np.where(occ, 0, 255).astype(np.uint8)
        return cv2.distanceTransform(src, cv2.DIST_L2, 5).astype(np.float32) * res
    except Exception:
        pass
    try:
        from scipy import ndimage
        return ndimage.distance_transform_edt(~occ).astype(np.float32) * res
    except Exception:
        pass
    # last resort (small maps only): chamfer two-pass
    h, w = occ.shape
    d = np.where(occ, 0.0, 1e9).astype(np.float32)
    for r in range(h):
        for c in range(w):
            for dr, dc, cost in ((-1, 0, 1), (0, -1, 1), (-1, -1, 1.414), (-1, 1, 1.414)):
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and d[rr, cc] + cost < d[r, c]:
                    d[r, c] = d[rr, cc] + cost
    for r in range(h - 1, -1, -1):
        for c in range(w - 1, -1, -1):
            for dr, dc, cost in ((1, 0, 1), (0, 1, 1), (1, 1, 1.414), (1, -1, 1.414)):
                rr, cc = r + dr, c + dc
                if 0 <= rr < h and 0 <= cc < w and d[rr, cc] + cost < d[r, c]:
                    d[r, c] = d[rr, cc] + cost
    return d * res


def score_scan(dist_m, res, origin, pose_xyyaw, ranges, angle_min, angle_inc, range_min=0.12, range_max=8.0, tol_m=0.12):
    """Returns dict(score, n_used, n_inside, n_total). pose = sensor pose in the map frame (x, y, yaw)."""
    x, y, yaw = pose_xyyaw
    r = np.asarray(ranges, dtype=np.float64)
    ang = angle_min + angle_inc * np.arange(len(r)) + yaw
    ok = np.isfinite(r) & (r >= range_min) & (r < range_max * 0.98)
    px, py = x + r[ok] * np.cos(ang[ok]), y + r[ok] * np.sin(ang[ok])
    col = np.floor((px - origin[0]) / res).astype(int)
    row = dist_m.shape[0] - 1 - np.floor((py - origin[1]) / res).astype(int)
    inside = (row >= 0) & (row < dist_m.shape[0]) & (col >= 0) & (col < dist_m.shape[1])
    n_in = int(inside.sum())
    if n_in == 0:
        return {'score': 0.0, 'n_used': int(ok.sum()), 'n_inside': 0, 'n_total': len(r)}
    near = dist_m[row[inside], col[inside]] <= tol_m
    return {'score': float(near.mean()), 'n_used': int(ok.sum()), 'n_inside': n_in, 'n_total': len(r)}


def verdict(score, cov_xy=None, cov_yaw=None, n_used=0):
    """GOOD / WARN / BAD / NO_DATA from the scan score and the AMCL covariance (m^2, rad^2)."""
    if n_used < 20:
        return 'NO_DATA'
    if score < WARN_SCORE:
        return 'BAD'
    if cov_xy is not None and cov_xy > 0.25 or cov_yaw is not None and cov_yaw > 0.30:
        return 'WARN'
    return 'GOOD' if score >= GOOD_SCORE else 'WARN'


def raycast(canon, res, origin, pose, n=244, angle_min=-math.pi, angle_inc=None, range_max=8.0, step=None, noise_std=0.0, rng=None):
    """Synthetic LiDAR on the saved map (test fixture): returns ranges (np.inf when nothing hit within range_max).
    Occupied AND unknown cells block the ray (a real scanner returns a hit on the first wall; unknown is behind walls)."""
    if angle_inc is None:
        angle_inc = 2 * math.pi / n
    step = step or res * 0.5
    x, y, yaw = pose
    h, w = canon.shape
    out = np.full(n, np.inf)
    ts = np.arange(0.05, range_max, step)
    for i in range(n):
        a = yaw + angle_min + i * angle_inc
        px, py = x + ts * math.cos(a), y + ts * math.sin(a)
        col = np.floor((px - origin[0]) / res).astype(int)
        row = h - 1 - np.floor((py - origin[1]) / res).astype(int)
        ok = (row >= 0) & (row < h) & (col >= 0) & (col < w)
        vals = np.where(ok, canon[np.clip(row, 0, h - 1), np.clip(col, 0, w - 1)], 0)
        hit = np.nonzero(vals != 255)[0]
        if hit.size:
            out[i] = ts[hit[0]] + (rng.normal(0, noise_std) if rng is not None and noise_std else 0.0)
    return out
