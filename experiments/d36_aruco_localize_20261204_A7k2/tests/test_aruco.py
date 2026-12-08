#!/usr/bin/env python3
"""격리 시험(합성 영상): 카메라·로봇 없이 아루코 위치 계산, 지도 등록, 카메라 보정을 검증한다. 실제 영상 검증이 아니다."""
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'aruco'))
import calibrate as C                # noqa: E402
import markers as M                  # noqa: E402

CAM = M.Camera([[960, 0, 640], [0, 960, 360], [0, 0, 1]], [0, 0, 0, 0, 0], 1280, 720)
SIZE = 0.16
MARGIN = 1.35                        # 표지 바깥 흰 여백까지 그린다


def world_to_camera(robot):
    """map 점 p → 광학 좌표: R p + t."""
    x, y, yaw = robot
    R_mb = M.rpy(0, 0, yaw)
    R_bo, t_bo = M.base_from_optical()
    R_mo = R_mb @ R_bo
    t_mo = R_mb @ t_bo + np.array([x, y, 0.0])
    return R_mo.T, -R_mo.T @ t_mo


def marker_corners_map(marker, half):
    n = np.array([math.cos(marker['normal_yaw']), math.sin(marker['normal_yaw']), 0])
    up = np.array([0.0, 0.0, 1.0])
    right = np.cross(up, n)
    c = np.array([marker['x'], marker['y'], marker['z']])
    return np.array([c - right * half + up * half, c + right * half + up * half, c + right * half - up * half, c - right * half - up * half])


def render(robot, placed, rng, noise=3.0, blur=0.8, family=M.DEFAULT_FAMILY):
    """placed: {번호: 지도 위 표지}. 렌즈 왜곡 없는 핀홀 합성."""
    img = np.full((720, 1280), 150, np.uint8)
    R, t = world_to_camera(robot)
    for i, marker in placed.items():
        side = 600
        art = np.full((int(side * MARGIN), int(side * MARGIN)), 255, np.uint8)
        o = (art.shape[0] - side) // 2
        art[o:o + side, o:o + side] = cv2.aruco.drawMarker(cv2.aruco.Dictionary_get(M.FAMILIES[family]['dict']), i, side)
        k = art.shape[0]
        pts = marker_corners_map(marker, SIZE / 2 * k / side) @ R.T + t
        if np.any(pts[:, 2] <= 0.05):
            continue
        if np.dot(R @ np.array([math.cos(marker['normal_yaw']), math.sin(marker['normal_yaw']), 0]), pts.mean(0)) >= 0:
            continue                                              # 뒷면
        uv = pts @ CAM.K.T
        uv = (uv[:, :2] / uv[:, 2:]).astype(np.float32)
        H = cv2.getPerspectiveTransform(np.float32([[-.5, -.5], [k - .5, -.5], [k - .5, k - .5], [-.5, k - .5]]), uv)
        up = 2
        H2 = np.diag([up, up, 1.0]) @ H
        big = cv2.warpPerspective(art, H2, (1280 * up, 720 * up), flags=cv2.INTER_LINEAR, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(art, 255), H2, (1280 * up, 720 * up))
        small = cv2.resize(big, (1280, 720), interpolation=cv2.INTER_AREA)
        weight = cv2.resize(mask, (1280, 720), interpolation=cv2.INTER_AREA) / 255.0
        img = (img * (1 - weight) + small * weight).astype(np.uint8)
    img = cv2.GaussianBlur(img, (0, 0), blur).astype(float) + rng.normal(0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def looking_at(marker, distance, view_deg, offset_deg=0.0):
    """표지 법선에서 view_deg 비껴 선 위치에서 표지를 바라보는 로봇(offset_deg: 화면 가운데에서 비킨 각)."""
    a = marker['normal_yaw'] + math.radians(view_deg)
    x, y = marker['x'] + distance * math.cos(a), marker['y'] + distance * math.sin(a)
    return (x, y, M.wrap(a + math.pi + math.radians(offset_deg)))


def registry(markers, building='MC', floor='3F'):
    return {'building': building, 'floor': floor, 'floor_id': 'mc_f3', 'map_version_id': 'MC_3F#test', 'marker_size_m': SIZE,
            'markers': {str(i): m for i, m in markers.items()}}


def run(robot, placed, reg, frames=8, seed=1, family=M.DEFAULT_FAMILY, refine=None, **kw):
    rng = np.random.default_rng(seed)
    return M.estimate([M.detect(render(robot, placed, rng, family=family, **kw), family, refine) for _ in range(frames)],
                      [dict(reg, family=family)], CAM, family=family)


def errors(pose, robot):
    return math.hypot(pose['x'] - robot[0], pose['y'] - robot[1]), math.degrees(abs(M.wrap(pose['yaw'] - robot[2])))


M30 = {'x': 2.0, 'y': -10.0, 'z': 0.30, 'normal_yaw': math.pi}


class Pose(unittest.TestCase):
    def test_roundtrip_math(self):
        sol = {'p': np.array([1.2, -0.3, 0.3]), 'phi': 2.9}
        robot = (3.0, 4.0, -1.1)
        m = M.marker_from_robot(sol, robot)
        for a, b in zip(M.robot_from_marker(sol, m), robot):
            self.assertAlmostEqual(a, b, places=9)

    def test_grid_never_confidently_wrong(self):
        """거리·시선각 격자: OK 라고 한 것은 모두 맞아야 하고, 비스듬한 근거리에서는 OK 가 나와야 한다."""
        rows, wrong, ok_oblique = [], [], 0
        for d in (0.7, 1.0, 1.5, 2.0, 2.5):
            for view in (0, 10, -20, 30, -40, 50):
                for off in (0, 12):
                    robot = looking_at(M30, d, view, off)
                    r = run(robot, {30: M30}, registry({30: M30}), seed=int(d * 100) + view + off)
                    row = (d, view, off, r['status'])
                    if r['status'] == 'OK':
                        e = errors(r['pose'], robot)
                        row += (round(e[0], 3), round(e[1], 1))
                        if e[0] > 0.20 or e[1] > 8:
                            wrong.append(row)
                        ok_oblique += d <= 1.5 and abs(view) >= 20
                    elif r['status'] == 'AMBIGUOUS':
                        best = min((errors(c, robot) for c in r['candidates']), key=lambda e: e[1])
                        row += (round(best[0], 3), round(best[1], 1))
                    rows.append(row)
        for row in rows:
            print('  grid', row)
        self.assertEqual(wrong, [], 'OK 인데 틀린 자세')
        self.assertGreaterEqual(ok_oblique, 12)                     # 18칸 중

    def test_two_markers_frontal_resolves(self):
        other = dict(M30, y=-10.9)
        placed = {30: M30, 31: other}
        robot = (0.4, -10.45, 0.0)
        r = run(robot, placed, registry(placed))
        self.assertEqual((r['status'], r['method']), ('OK', 'multi'), r)
        e = errors(r['pose'], robot)
        self.assertLess(e[0], 0.10)
        self.assertLess(e[1], 4)

    def test_moved_marker_is_not_ok(self):
        placed = {30: M30, 31: dict(M30, y=-10.9)}
        wrong = {30: M30, 31: dict(M30, y=-11.6)}                    # 등록 위치와 실제가 0.7 m 어긋남
        r = run((0.4, -10.45, 0.0), placed, registry(wrong))
        self.assertNotEqual(r['status'], 'OK', r)

    def test_floor_recognition_and_mix(self):
        f3, f2 = registry({30: M30}), registry({20: dict(M30, y=0)}, floor='2F')
        r = run(looking_at(M30, 1.0, 30), {30: M30}, f3)
        self.assertEqual((r['building'], r['floor'], r['ids']), ('MC', '3F', [30]))
        self.assertEqual(M.choose_registry([f2, f3], [30])['floor'], '3F')
        with self.assertRaises(ValueError):
            M.choose_registry([f2, f3], [20, 30])

    def test_nothing_and_unknown(self):
        self.assertEqual(run((0, 0, 0), {}, registry({30: M30}))['status'], 'NONE')
        self.assertEqual(run(looking_at(M30, 1.0, 30), {30: M30}, registry({31: M30}))['status'], 'UNREGISTERED')
        few = run(looking_at(M30, 1.0, 30), {30: M30}, registry({30: M30}), frames=3)
        self.assertEqual(few['status'], 'TOO_FEW')

    def test_far_marker_rejected(self):
        r = run(looking_at(M30, 3.6, 25), {30: M30}, registry({30: M30}))
        self.assertIn(r['status'], ('TOO_FEW', 'NONE'), r)


class Wall(unittest.TestCase):
    def grid(self, angle_deg):
        res, origin = 0.05, [-5.0, -5.0, 0.0]
        yy, xx = np.mgrid[0:200, 0:200]
        x, y = origin[0] + (xx + .5) * res, origin[1] + (yy + .5) * res
        a = math.radians(angle_deg)
        signed = x * math.cos(a) + y * math.sin(a) - 1.0              # 벽: signed=0, 법선 방향(+)은 벽 속
        occ = (signed >= 0) & (signed < 0.08)
        return occ, signed < 0, res, origin

    def test_snap_tilted_walls(self):
        for angle in (0, 17, 90, -135):
            a = math.radians(angle)
            q = (1.0 * math.cos(a) - 0.1 * math.cos(a), 1.0 * math.sin(a) - 0.1 * math.sin(a))
            w = M.snap_to_wall(self.grid(angle), *q)
            self.assertLess(abs(math.degrees(M.wrap(w['normal_yaw'] - (a + math.pi)))), 4, (angle, w))
            self.assertLess(abs(w['x'] * math.cos(a) + w['y'] * math.sin(a) - 1.0), 0.06, (angle, w))

    def test_snap_rejects(self):
        with self.assertRaises(ValueError):
            M.snap_to_wall(self.grid(0), -2.0, 0.0)                   # 벽에서 멀다
        occ, free, res, origin = self.grid(0)
        occ = occ.copy(); occ[100:103, 60:121] = True                  # 벽에 직각으로 튀어나온 면 → 모서리
        with self.assertRaises(ValueError):
            M.snap_to_wall((occ, free & ~occ, res, origin), 0.98, 0.1)


class Calibration(unittest.TestCase):
    def views(self, n, spread):
        board, _ = C.make_board(35.0)
        art = board.draw((1000, 1400))
        art = cv2.copyMakeBorder(art, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)
        sq = 0.035 / 200
        w, h = art.shape[1] * sq, art.shape[0] * sq
        obj = np.array([[0, 0, 0], [w, 0, 0], [w, h, 0], [0, h, 0]]) - [w / 2, h / 2, 0]
        rng = np.random.default_rng(3)
        out = []
        for _ in range(n):
            R, _j = cv2.Rodrigues(rng.uniform(-0.6, 0.6, 3) * [1, 1, 0.4])
            z = rng.uniform(0.35, 0.6)
            t = np.array([rng.uniform(-1, 1) * spread * z, rng.uniform(-1, 1) * spread * 0.5 * z, z])
            p = obj @ R.T + t
            uv = p @ CAM.K.T
            uv = (uv[:, :2] / uv[:, 2:]).astype(np.float32)
            H = cv2.getPerspectiveTransform(np.float32([[0, 0], [art.shape[1], 0], [art.shape[1], art.shape[0]], [0, art.shape[0]]]), uv)
            img = cv2.warpPerspective(art, H, (1280, 720), flags=cv2.INTER_AREA, borderValue=140)
            out.append(np.clip(cv2.GaussianBlur(img, (0, 0), 0.7) + rng.normal(0, 2, img.shape), 0, 255).astype(np.uint8))
        return out

    def test_recovers_intrinsics(self):
        camera, info = C.calibrate(self.views(90, 0.5))
        print('  calib', info, camera.K[0, 0], camera.K[1, 1], camera.K[0, 2], camera.K[1, 2])
        self.assertLess(abs(camera.K[0, 0] - 960) / 960, 0.02)
        self.assertLess(abs(camera.K[1, 1] - 960) / 960, 0.02)
        self.assertLess(abs(camera.K[0, 2] - 640), 20)
        self.assertLess(abs(camera.K[1, 2] - 360), 20)
        with tempfile.TemporaryDirectory() as tmp:
            camera.save(tmp + '/c.json', **info)
            self.assertEqual(M.Camera.load(tmp + '/c.json').width, 1280)

    def test_rejects_poor_views(self):
        with self.assertRaises(ValueError):
            C.calibrate(self.views(4, 0.5))
        with self.assertRaises(ValueError):
            C.calibrate(self.views(60, 0.02))                          # 화면 가운데만


class AprilTag(unittest.TestCase):
    F = 'apriltag_36h11'

    def test_pose_grid(self):
        """AprilTag 후보도 같은 기준: OK 라고 한 것은 0.2 m/8° 넘게 틀리지 않고, 비스듬한 근거리에서 OK 가 나온다."""
        wrong, ok = [], 0
        for refine in ('subpix', 'apriltag'):
            for d in (0.7, 1.0, 1.5, 2.0):
                for view in (0, 30, -40):
                    robot = looking_at(M30, d, view)
                    r = run(robot, {130: M30}, registry({130: M30}), seed=int(d * 100) + view, family=self.F, refine=refine)
                    if r['status'] == 'OK':
                        ep, ey = errors(r['pose'], robot)
                        ok += 1
                        if ep > 0.2 or ey > 8:
                            wrong.append((refine, d, view, ep, ey))
        print('  apriltag ok', ok, 'wrong', wrong)
        self.assertEqual(wrong, [])
        self.assertGreaterEqual(ok, 10)

    def test_families_are_not_confused(self):
        """같은 번호 30 이라도 종류가 다르면 다른 표지다: ArUco 영상은 AprilTag 등록부에 닿지 않고 반대도 같다."""
        robot, rng = looking_at(M30, 1.0, 30), np.random.default_rng(5)
        for shown, asked in (('aruco_4x4_50', self.F), (self.F, 'aruco_4x4_50')):
            img = render(robot, {30: M30}, rng, family=shown)
            self.assertIn(30, M.detect(img, shown))                       # 양성 대조
            self.assertEqual(M.detect(img, asked), {})
        a, b = registry({30: M30}), dict(registry({30: M30}), family=self.F)
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / 'a.json').write_text(json.dumps(a))
            (Path(tmp) / 'b.json').write_text(json.dumps(b))
            self.assertEqual(len(M.load_registries(tmp)), 2)              # 종류가 다르면 같은 번호 허용
            (Path(tmp) / 'c.json').write_text(json.dumps(b))
            with self.assertRaises(ValueError):
                M.load_registries(tmp)
        r = run(robot, {30: M30}, a, family='aruco_4x4_50')
        self.assertEqual((r['status'], r['family']), ('OK', 'aruco_4x4_50'))
        only_april = M.estimate([M.detect(render(robot, {30: M30}, rng), 'aruco_4x4_50')] * 8, [b], CAM)
        self.assertEqual(only_april['status'], 'UNREGISTERED')


if __name__ == '__main__':
    unittest.main(verbosity=2)
