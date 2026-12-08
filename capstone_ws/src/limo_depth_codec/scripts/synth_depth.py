"""Synthetic depth frames for codec tests/benchmarks.

These are NOT real Astra/DaBai frames. No raw real-robot depth image exists in the laptop
archives (recorded bags hold only PointCloud2 or synthetic images), so compression ratios
measured on these frames must not be quoted as real-camera ratios.

Scene: pinhole camera (640x400, fx=fy~=455) looking at floor + side walls + far wall + boxes
and thin legs; structured-light-like noise grows with z^2 and values are quantised to 1 mm;
invalid pixels (0) at shadows/edges, far range and random dropouts.
"""
from __future__ import annotations

import numpy as np


def make_frame(seed: int, width: int = 640, height: int = 400, noise: float = 1.0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    fx = fy = 455.0 * width / 640.0
    cx, cy = width / 2.0, height / 2.0
    u, v = np.meshgrid(np.arange(width), np.arange(height))
    dx, dy = (u - cx) / fx, (v - cy) / fy
    cam_h = 0.18 + 0.01 * rng.standard_normal()
    yaw = 0.3 * rng.standard_normal()
    z = np.full((height, width), np.inf)
    # floor (y down positive)
    with np.errstate(divide="ignore", invalid="ignore"):
        zf = np.where(dy > 1e-3, cam_h / dy, np.inf)
    z = np.minimum(z, zf)
    # far wall and side walls (rotated by yaw)
    far = rng.uniform(3.0, 6.0)
    c, s = np.cos(yaw), np.sin(yaw)
    with np.errstate(divide="ignore", invalid="ignore"):
        denom = c + s * dx
        zw = np.where(denom > 1e-3, far / denom, np.inf)
        z = np.minimum(z, zw)
        for side in (-1, 1):
            off = rng.uniform(1.0, 2.0)
            zs = np.where(side * dx > 1e-3, off / (side * dx), np.inf)
            z = np.minimum(z, zs)
    # boxes / chair legs / bars
    for _ in range(rng.integers(3, 8)):
        zb = rng.uniform(0.4, 3.0)
        uc, wpx = rng.uniform(0, width), rng.uniform(4, 120)
        top = rng.uniform(0, height * 0.8)
        mask = (np.abs(u - uc) < wpx / 2) & (v > top)
        z = np.where(mask & (zb < z), zb + 0.02 * (u - uc) / fx, z)
    # sensor model: range limits, noise ~ z^2, mm quantisation, dropouts, edge shadows
    sigma = noise * 0.0012 * z ** 2
    zn = z + sigma * rng.standard_normal(z.shape)
    valid = (zn > 0.3) & (zn < 8.0) & np.isfinite(zn)
    grad = np.abs(np.diff(np.nan_to_num(z, posinf=10.0), axis=1, prepend=0))
    valid &= grad < 0.25
    valid &= rng.random(z.shape) > 0.01
    mm = np.where(valid, np.round(zn * 1000.0), 0).astype(np.uint16)
    return mm


def make_frames(n: int, **kw) -> list[np.ndarray]:
    return [make_frame(1000 + i, **kw) for i in range(n)]
