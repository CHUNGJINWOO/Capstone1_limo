"""[Claude-05] 계산부의 최소 시험(ROS 없음). python3 -s -B -m pytest -p no:cacheprovider tests/test_core.py  (perception에서)"""
import numpy as np
import pytest

from light_depth.core import Projector, Settings, depth_to_metres


class T:  # 카메라 optical → base: 높이 0.2 m, 수평
    class translation:
        x, y, z = 0.08, 0.0, 0.2

    class rotation:
        x, y, z, w = -0.5, 0.5, -0.5, 0.5


K = [454.8, 0, 320.0, 0, 454.8, 200.0, 0, 0, 1]


def scene():
    """바닥(높이 0)과 1 m 앞의 높이 0~8 cm 상자 면."""
    v = np.arange(400)[:, None] * np.ones((1, 640))
    u = np.ones((400, 1)) * np.arange(640)[None, :]
    down = (v - 200) / 454.8
    depth = np.where(down > 0, 0.2 / np.maximum(down, 1e-9), 0.0)
    box = (np.abs((u - 320) / 454.8) < 0.1) & (down >= 0.12) & (down <= 0.2)
    return np.where(box, 1.0, depth).astype(np.float32)


def test_box_found_floor_ignored():
    obstacles, clearing, _ = Projector(K, 640, 400, T, Settings()).process(scene())
    assert len(obstacles) and np.all(np.abs(obstacles[:, 0] - 1.08) < 0.03) and obstacles[:, 2].max() <= 0.081
    assert len(clearing) and np.all(np.abs(clearing[:, 2]) < 0.025)
    flat = Projector(K, 640, 400, T, Settings()).process(np.where(scene() == 1.0, 0, scene()).astype(np.float32))
    assert len(flat[0]) == 0


def test_invalid_pixels_and_settings():
    bad = np.full((400, 640), np.nan, np.float32)
    bad[::2] = np.inf
    assert Projector(K, 640, 400, T, Settings()).process(bad)[2]['valid_points'] == 0
    for kw in ({'min_height': float('nan')}, {'min_height': 0.4}, {'voxel': 0}, {'max_range': 0.1}, {'min_points': 0}):
        with pytest.raises(ValueError):
            Settings(**kw)
    with pytest.raises(ValueError):
        Projector([0] * 9, 640, 400, T, Settings())


def test_image_bytes():
    raw = np.full((2, 3), 1500, np.uint16).tobytes()
    assert depth_to_metres(raw, 3, 2, 6, '16UC1')[0, 0] == pytest.approx(1.5)
    for args in ((raw[:-1], 3, 2, 6, '16UC1'), (raw, 3, 2, 4, '16UC1'), (raw, 3, 2, 6, 'rgb8')):
        with pytest.raises(ValueError):
            depth_to_metres(*args)
