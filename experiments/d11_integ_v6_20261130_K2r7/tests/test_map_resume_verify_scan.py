#!/usr/bin/env python3
"""map_resume_verify_scan.py 합성 시험(ROS 없음). 비대칭 방에서 만든 스캔으로 맞는 자세·틀린 자세·잘린 스캔·지도 불일치를 확인한다."""
import math
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'candidate' / 'central'))
import map_resume_verify_scan as v                                    # noqa: E402

RES, ORIGIN = 0.05, (-3.0, -2.0)


def room():
    """6 m × 4 m 방 + 비대칭 기둥 두 개. 분류: 0 자유, 1 점유, -1 미지(방 바깥)."""
    c = np.full((int(4.4 / RES), int(6.4 / RES)), -1, dtype=np.int8)
    def box(x0, y0, x1, y1, val):
        i0, i1 = int((x0 - ORIGIN[0]) / RES), int((x1 - ORIGIN[0]) / RES)
        j0, j1 = int((y0 - ORIGIN[1]) / RES), int((y1 - ORIGIN[1]) / RES)
        c[j0:j1, i0:i1] = val
    box(-2.9, -1.9, 2.9, 1.9, 1)
    box(-2.8, -1.8, 2.8, 1.8, 0)
    box(0.9, 0.5, 1.3, 1.1, 1)
    box(-1.9, -1.8, -1.5, -0.9, 1)
    return c


def write_map(directory: Path, classes):
    img = np.full(classes.shape, 205, dtype=np.uint8)
    img[classes == 0] = 254
    img[classes == 1] = 0
    (directory / 'map.pgm').write_bytes(b'P5\n%d %d\n255\n' % (classes.shape[1], classes.shape[0]) + np.flipud(img).tobytes())
    (directory / 'map.yaml').write_text('image: map.pgm\nresolution: %r\norigin: [%r, %r, 0]\nnegate: 0\noccupied_thresh: 0.65\n'
                                        'free_thresh: 0.196\n' % (RES, ORIGIN[0], ORIGIN[1]))


def scan_yaml(path: Path, classes, pose, n=244, truncate=False):
    """base 자세 pose(x, y, yaw[rad])의 LiDAR(앞 0.103 m)에서 광선 추적해 echo 형식으로 쓴다."""
    amin, amax = -1.9198621771937625, 1.9198621771937625
    inc = (amax - amin) / (n - 1)
    x, y, yaw = pose
    lx, ly = x + 0.103 * math.cos(yaw), y + 0.103 * math.sin(yaw)
    ranges = []
    for k in range(n):
        a = yaw + amin + k * inc
        r, hit = 0.12, float('inf')
        while r < 8.0:
            i = int(math.floor((lx + r * math.cos(a) - ORIGIN[0]) / RES))
            j = int(math.floor((ly + r * math.sin(a) - ORIGIN[1]) / RES))
            if not (0 <= i < classes.shape[1] and 0 <= j < classes.shape[0]):
                break
            if classes[j, i] == 1:
                hit = r + 0.01
                break
            r += 0.01
        ranges.append('.inf' if math.isinf(hit) else '%.4f' % hit)
    if truncate:
        ranges = ranges[:10] + ["'...'"]
    path.write_text('header:\n  frame_id: laser_link\nangle_min: %r\nangle_increment: %r\nranges:\n%s\n---\n'
                    % (amin, inc, ''.join('- %s\n' % r for r in ranges)))


class VerifyScanTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = Path(tempfile.mkdtemp(prefix='resume_verify_', dir=None))
        cls.map = cls.d / 'saved'
        cls.map.mkdir()
        cls.classes = room()
        write_map(cls.map, cls.classes)
        cls.pose = (0.2, -0.3, math.radians(25))
        cls.scan = cls.d / 'scan.yaml'
        scan_yaml(cls.scan, cls.classes, cls.pose)

    def run_at(self, dx=0.0, dyaw_deg=0.0, restored=None, scan=None):
        pose = (self.pose[0] + dx, self.pose[1], math.degrees(self.pose[2]) + dyaw_deg)
        return v.verify(self.map, scan or self.scan, pose, restored)

    def test_true_pose_passes(self):
        out = self.run_at()
        self.assertTrue(out['pass'], out)
        self.assertEqual(out['alignment'], 'ALIGNMENT_CONSISTENT')

    def test_wrong_tf_pose_fails(self):
        for dx, dyaw in ((0.25, 0.0), (0.0, 12.0), (1.0, 0.0), (0.0, 180.0)):
            out = self.run_at(dx, dyaw)
            self.assertFalse(out['pass'], (dx, dyaw, out))

    def test_truncated_scan_is_error(self):
        bad = self.d / 'cut.yaml'
        scan_yaml(bad, self.classes, self.pose, truncate=True)
        self.assertEqual(v.main(['--map-dir', str(self.map), '--scan', str(bad), '--pose', '0.2', '-0.3', '25']), 2)

    def test_baseline_mode(self):
        base = self.run_at()
        self.assertEqual(v.compare_baseline(self.run_at(), base)[0], True)
        for dx, dyaw in ((0.2, 0.0), (0.0, 8.0)):                      # TF 자세가 저장 전과 다름
            self.assertFalse(v.compare_baseline(self.run_at(dx, dyaw), base)[0], (dx, dyaw))
        moved = self.d / 'moved.yaml'                                   # 로봇은 옮겨졌는데 TF는 저장 전 그대로
        scan_yaml(moved, self.classes, (self.pose[0] + 0.6, self.pose[1] + 0.3, self.pose[2] + math.radians(30)))
        ok, d = v.compare_baseline(self.run_at(scan=moved), base)
        self.assertFalse(ok, d)
        out = self.d / 'before.json'
        args = ['--map-dir', str(self.map), '--scan', str(self.scan), '--pose', '0.2', '-0.3', '25']
        self.assertEqual(v.main(args + ['--baseline-out', str(out)]), 0)
        self.assertEqual(v.main(args + ['--baseline-out', str(out)]), 2)       # 덮어쓰기 거부
        self.assertEqual(v.main(args + ['--baseline', str(out)]), 0)
        self.assertEqual(v.main(['--map-dir', str(self.map), '--scan', str(moved), '--pose', '0.2', '-0.3', '25',
                                 '--baseline', str(out)]), 1)

    def test_weak_baseline_is_refused(self):
        base = self.run_at()
        base['scores']['hit_fraction'] = 0.4
        ok, d = v.compare_baseline(self.run_at(), base)
        self.assertFalse(ok)
        self.assertEqual(d['reason'], 'BASELINE_WEAK')
        other = self.run_at(0.6, 40.0)                                  # 저장 전부터 어긋난 측정은 기록하되 종료값 1
        self.assertLess(other['scores']['hit_fraction'], v.MIN_BASE_HIT)
        self.assertEqual(v.main(['--map-dir', str(self.map), '--scan', str(self.scan), '--pose', '0.8', '-0.3', '65',
                                 '--baseline-out', str(self.d / 'weak.json')]), 1)

    def test_restored_map_compare(self):
        same = self.d / 'same'
        same.mkdir()
        write_map(same, self.classes)
        self.assertTrue(self.run_at(restored=same)['pass'])
        other = self.d / 'other'
        other.mkdir()
        write_map(other, np.where(self.classes == 1, 0, self.classes))
        out = self.run_at(restored=other)
        self.assertFalse(out['pass'])
        self.assertFalse(out['restored_map']['ok'])


if __name__ == '__main__':
    unittest.main()
