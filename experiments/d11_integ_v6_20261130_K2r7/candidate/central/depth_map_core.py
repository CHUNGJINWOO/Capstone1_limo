"""통합 지도(S1)의 판정부(Claude-05, 2026-11-30). ROS 없이 numpy만 쓴다.

무엇을 하는가
  LiDAR SLAM 저장 지도(pgm·yaml)는 LiDAR 높이(바닥에서 약 0.17 m)보다 낮은 장애물을 담지 못한다. 맵핑하는 동안
  Depth 필터가 낸 장애물 점을 map 좌표의 0.05 m 칸으로 모았다가, 저장 뒤에 **원본의 사본**에 점유 칸만 더한다.

바꾸는 규칙(원본 대비)
  자유(254) → 점유(0), 미지(205) → 점유(0)만 허용. 점유를 지우거나 자유 영역을 새로 만들지 않는다.
  inflation(안전 여유)은 넣지 않는다: 관측한 점이 있는 칸만 칠한다.

일시 장애물을 구조물로 저장하지 않기 위한 조건(칸 하나를 지도에 넣으려면 모두 만족)
  1. 서로 다른 영상 MIN_HITS장 이상에서 관측
  2. 첫 관측과 마지막 관측의 간격 MIN_SPAN_S 이상(지나가는 사람·물체는 한 칸에 오래 머물지 않는다)
  3. 마지막 관측 뒤에 카메라가 그 점 **너머를 본** 영상이 MISS_LIMIT장 미만(치운 물체는 다시 보면 빠진다)
  4. 마지막 관측 뒤에 로봇이 그 칸 위를 지나가지 않음(지나갔다면 장애물이 아니다)
한계
  - 오래 서 있던 사람·물체를 그 뒤에 다시 보지 않으면 지도에 남는다. 사람이 확인해야 한다(미리보기 그림).
  - 점은 관측 순간의 map 좌표다. 그 뒤 SLAM이 지도를 크게 보정(loop closure)하면 어긋난다. 보정 크기를 함께 기록한다.
  - 카메라 시야(앞쪽, 가까운 바닥 사각)에 들어오지 않은 낮은 장애물은 알 수 없다.
"""
import math

import numpy as np

CELL = 0.05                       # 관측 격자 [m](SLAM 지도와 같은 크기)
MIN_POINTS_PER_FRAME = 2          # 한 영상에서 한 칸의 점이 이보다 적으면 잡음으로 보고 세지 않는다
MARK_MAX_RANGE = 2.0              # 이보다 먼 점은 지도에 넣지 않는다 [m](깊이 오차가 거리와 함께 커진다)
MIN_HITS = 3
MIN_SPAN_S = 1.0
MISS_LIMIT = 3
SEE_THROUGH_MARGIN = 0.15         # 저장한 점보다 이만큼 더 멀리 보여야 '너머를 봤다' [m]
VIEW_BIN = 0.02                   # 카메라 방향 격자 크기(x/z, y/z)
ROBOT_PASS_RADIUS = 0.10          # 로봇 중심이 칸에서 이 거리 안을 지나면 '지나감' [m](로봇 반폭 약 0.11)
NEAR_OCCUPIED_M = 0.08            # 이미 점유인 칸 바로 옆은 더하지 않는다(벽이 한 칸씩 두꺼워지는 것을 막는다)
OCC, UNKNOWN, FREE = 0, 205, 254


class Cell:
    __slots__ = ('hits', 'first', 'last', 'point', 'misses', 'passed')

    def __init__(self, t, point):
        self.hits, self.first, self.last, self.point, self.misses, self.passed = 0, t, t, point, 0, False

    def as_list(self, key):
        return [key[0], key[1], self.hits, round(self.first, 3), round(self.last, 3),
                [round(float(v), 4) for v in self.point], self.misses, int(self.passed)]


class Observations:
    """칸별 관측 상태. 좌표는 모두 map [m], 시간 [s]."""

    def __init__(self):
        self.cells = {}
        self.frames = 0

    def add_frame(self, t, marked_map, marked_range):
        """marked_map: 장애물 점 Nx3(map), marked_range: 같은 순서의 카메라까지 거리 N."""
        self.frames += 1
        pts = np.asarray(marked_map, float).reshape(-1, 3)
        rng = np.asarray(marked_range, float).reshape(-1)
        keep = np.isfinite(pts).all(axis=1) & (rng <= MARK_MAX_RANGE)
        pts = pts[keep]
        if not len(pts):
            return set()
        keys = np.floor(pts[:, :2] / CELL).astype(np.int64)
        uniq, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
        inverse = inverse.reshape(-1)
        sums = np.zeros((len(uniq), 3))
        np.add.at(sums, inverse, pts)
        seen = set()
        for i in np.nonzero(counts >= MIN_POINTS_PER_FRAME)[0]:
            key = (int(uniq[i, 0]), int(uniq[i, 1]))
            point = sums[i] / counts[i]
            c = self.cells.get(key)
            if c is None:
                c = self.cells[key] = Cell(t, point)
            c.hits, c.last, c.point, c.misses, c.passed = c.hits + 1, t, point, 0, False
            seen.add(key)
        return seen

    def see_through(self, camera_from_map, clearing_camera, seen_now):
        """이번 영상에서 저장한 점의 방향이 그 점보다 멀리까지 보였으면 miss를 센다.

        camera_from_map: (R 3x3, t 3) — p_cam = R @ p_map + t. clearing_camera: 이번 영상의 유효 점 Mx3(광학 좌표).
        한 방향 칸에서는 **가장 가까운** 값을 쓴다(그 방향에 아직 무엇이 있으면 지웠다고 보지 않는다).
        값이 없는 방향(빈 화소)은 아무것도 말해 주지 않는다.
        """
        keys = [k for k, c in self.cells.items() if k not in seen_now]
        cam = np.asarray(clearing_camera, float).reshape(-1, 3)
        cam = cam[np.isfinite(cam).all(axis=1) & (cam[:, 2] > 0.05)]
        if not keys or not len(cam):
            return 0
        R, t = camera_from_map
        p = np.array([self.cells[k].point for k in keys]) @ np.asarray(R).T + np.asarray(t)
        front = (p[:, 2] > 0.25) & (p[:, 2] <= MARK_MAX_RANGE + 0.5)
        if not front.any():
            return 0

        def code(uv):
            b = np.floor(uv / VIEW_BIN).astype(np.int64)
            return (b[:, 0] + 100000) * 1000000 + (b[:, 1] + 100000)

        c_code = code(cam[:, :2] / cam[:, 2:3])
        order = np.lexsort((cam[:, 2], c_code))             # 방향별로 가장 가까운 값이 앞에 온다
        uniq, first = np.unique(c_code[order], return_index=True)
        near = cam[order][first, 2]
        idx = np.nonzero(front)[0]
        p_code = code(p[idx, :2] / p[idx, 2:3])
        pos = np.clip(np.searchsorted(uniq, p_code), 0, len(uniq) - 1)
        beyond = (uniq[pos] == p_code) & (near[pos] > p[idx, 2] + SEE_THROUGH_MARGIN)
        for j in idx[beyond]:
            self.cells[keys[j]].misses += 1
        return int(beyond.sum())

    def robot_at(self, x, y):
        reach = int(math.ceil(ROBOT_PASS_RADIUS / CELL)) + 1
        ci, cj = int(math.floor(x / CELL)), int(math.floor(y / CELL))
        for i in range(ci - reach, ci + reach + 1):
            for j in range(cj - reach, cj + reach + 1):
                c = self.cells.get((i, j))
                if c is not None and math.hypot(c.point[0] - x, c.point[1] - y) <= ROBOT_PASS_RADIUS:
                    c.passed = True

    def to_json(self):
        return {'cell_m': CELL, 'frames': self.frames, 'cells': [c.as_list(k) for k, c in self.cells.items()]}

    @classmethod
    def from_json(cls, data):
        if data.get('cell_m') != CELL:
            raise ValueError('OBS_CELL_SIZE_MISMATCH: %r' % data.get('cell_m'))
        o = cls()
        o.frames = int(data['frames'])
        for i, j, hits, first, last, point, misses, passed in data['cells']:
            c = Cell(float(first), np.array(point, float))
            c.hits, c.last, c.misses, c.passed = int(hits), float(last), int(misses), bool(passed)
            o.cells[(int(i), int(j))] = c
        return o

    def verdicts(self):
        """칸마다 'accept' 또는 거부 이유."""
        out = {}
        for k, c in self.cells.items():
            if c.hits < MIN_HITS:
                out[k] = 'few_hits'
            elif c.last - c.first < MIN_SPAN_S:
                out[k] = 'short_span'
            elif c.misses >= MISS_LIMIT:
                out[k] = 'seen_through_later'
            elif c.passed:
                out[k] = 'robot_passed'
            else:
                out[k] = 'accept'
        return out


def read_pgm(data):
    """P5, 8비트 PGM → HxW uint8. 주석 줄을 허용한다."""
    fields, i = [], 0
    while len(fields) < 4:
        while i < len(data) and data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            i = data.index(b'\n', i) + 1
            continue
        j = i
        while j < len(data) and not data[j:j + 1].isspace():
            j += 1
        if j == i:
            raise ValueError('PGM_HEADER_TRUNCATED')
        fields.append(data[i:j])
        i = j
    if fields[0] != b'P5' or fields[3] != b'255':
        raise ValueError('PGM_FORMAT: %r' % fields)
    w, h = int(fields[1]), int(fields[2])
    body = data[i + 1:]
    if len(body) != w * h:
        raise ValueError('PGM_SIZE: %d != %d' % (len(body), w * h))
    return np.frombuffer(body, np.uint8).reshape(h, w).copy()


def write_pgm(img):
    h, w = img.shape
    return b'P5\n%d %d\n255\n' % (w, h) + img.astype(np.uint8).tobytes()


def merge(original, origin_xy, resolution, obs):
    """원본 격자(HxW, 위 행이 y 최대)에 받아들인 칸을 더한다. 반환: (새 격자, 개수 요약, 더한 (row, col) 목록)."""
    if not np.isin(original, (OCC, UNKNOWN, FREE)).all():
        raise ValueError('ORIGINAL_NOT_TRINARY: 원본 화소가 0/205/254가 아닙니다')
    h, w = original.shape
    out = original.copy()
    occ_rows, occ_cols = np.nonzero(original == OCC)
    reach = int(math.ceil(NEAR_OCCUPIED_M / resolution))
    near = np.zeros_like(original, dtype=bool)
    for dr in range(-reach, reach + 1):
        for dc in range(-reach, reach + 1):
            if math.hypot(dr, dc) * resolution > NEAR_OCCUPIED_M + 1e-9:
                continue
            r, c = occ_rows + dr, occ_cols + dc
            ok = (r >= 0) & (r < h) & (c >= 0) & (c < w)
            near[r[ok], c[ok]] = True
    counts = {k: 0 for k in ('accept', 'few_hits', 'short_span', 'seen_through_later', 'robot_passed',
                             'outside_map', 'already_occupied', 'next_to_occupied', 'added_from_free', 'added_from_unknown')}
    added = []
    for key, verdict in obs.verdicts().items():
        counts[verdict] += 1
        if verdict != 'accept':
            continue
        x, y = obs.cells[key].point[:2]
        col = int(math.floor((x - origin_xy[0]) / resolution))
        row = h - 1 - int(math.floor((y - origin_xy[1]) / resolution))
        if not (0 <= row < h and 0 <= col < w):
            counts['outside_map'] += 1
        elif original[row, col] == OCC:
            counts['already_occupied'] += 1
        elif near[row, col]:
            counts['next_to_occupied'] += 1
        elif out[row, col] != OCC:
            counts['added_from_free' if out[row, col] == FREE else 'added_from_unknown'] += 1
            out[row, col] = OCC
            added.append((row, col))
    changed = out != original
    assert (out[changed] == OCC).all() and int(changed.sum()) == len(added)      # 규칙 위반이면 저장하지 않는다
    return out, counts, added
