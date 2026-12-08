"""저장 지도(Registry의 PGM)와 Central의 OccupancyGrid가 같은 지도인지 판정하는 순수 함수.

왜 필요한가: 지도 이름·버전 문자열이 같아도 칸 내용·해상도·원점·좌표계가 다르면 같은 좌표가 다른 장소를 가리킨다.
기준 표현(canonical): 칸마다 free=255, occupied=0, unknown=128, 첫 행이 지도 위쪽(+y). Map Registry의
`canonicalize_pgm_pixels`, Agent의 `grid_png`와 같은 규칙이라 PGM과 격자를 같은 해시로 비교할 수 있다.
아직 어떤 서버 경로에도 연결하지 않는다(Central에 저장 지도를 올리는 절차가 먼저 필요하다).
"""
import hashlib
import math

from .map_registry import canonicalize_pgm_pixels

RESOLUTION_TOL = 1e-6       # OccupancyGrid의 resolution은 float32라 0.05가 0.0500000007…로 온다
ORIGIN_TOL = 1e-6
FREE_BELOW, OCCUPIED_FROM = 25, 65          # Agent `grid_png`와 같은 경계(그 사이 값은 unknown)


def _describe(canonical, width, height, resolution, origin, frame_id):
    if not (type(width) is int and type(height) is int and width > 0 and height > 0 and len(canonical) == width * height):
        raise ValueError('map size does not match cell count')
    if not (isinstance(resolution, (int, float)) and math.isfinite(resolution) and resolution > 0):
        raise ValueError('resolution must be a positive finite number')
    if len(origin) != 3 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in origin):
        raise ValueError('origin must be finite (x, y, yaw)')
    return {'width': width, 'height': height, 'resolution': float(resolution), 'origin': tuple(float(v) for v in origin),
            'frame_id': str(frame_id), 'content_sha256': hashlib.sha256(canonical).hexdigest()}


def from_pgm(pixels, width, height, resolution, origin, frame_id='map'):
    """Registry에 저장된 trinary PGM의 화소(첫 행 = 위)."""
    return _describe(canonicalize_pgm_pixels(bytes(pixels)), width, height, resolution, origin, frame_id)


def from_grid(cells, width, height, resolution, origin, frame_id):
    """OccupancyGrid.data(첫 행 = 아래, -1/0..100)."""
    if not (type(width) is int and type(height) is int and width > 0 and height > 0 and len(cells) == width * height):
        raise ValueError('map size does not match cell count')
    value = lambda c: 255 if 0 <= c < FREE_BELOW else (0 if c >= OCCUPIED_FROM else 128)
    canonical = bytes(value(cells[row * width + col]) for row in range(height - 1, -1, -1) for col in range(width))
    return _describe(canonical, width, height, resolution, origin, frame_id)


def differences(expected, actual):
    """다른 항목 이름의 목록. 빈 목록일 때만 같은 지도다."""
    out = []
    if expected['frame_id'] != actual['frame_id']:
        out.append('FRAME')
    if (expected['width'], expected['height']) != (actual['width'], actual['height']):
        out.append('SIZE')
    if abs(expected['resolution'] - actual['resolution']) > RESOLUTION_TOL:
        out.append('RESOLUTION')
    if max(abs(expected['origin'][i] - actual['origin'][i]) for i in (0, 1)) > ORIGIN_TOL:
        out.append('ORIGIN')
    if abs(math.remainder(expected['origin'][2] - actual['origin'][2], 2 * math.pi)) > ORIGIN_TOL:
        out.append('YAW')
    if expected['content_sha256'] != actual['content_sha256']:
        out.append('CONTENT')
    return out


def cell_center(meta, column, row):
    """격자 칸(열, 아래부터 센 행)의 중심 → map 좌표. 원점 yaw를 반영한다."""
    ox, oy, yaw = meta['origin']
    u, v = (column + 0.5) * meta['resolution'], (row + 0.5) * meta['resolution']
    return ox + math.cos(yaw) * u - math.sin(yaw) * v, oy + math.sin(yaw) * u + math.cos(yaw) * v


def world_to_cell(meta, x, y):
    """map 좌표 → (열, 행). 지도 밖이면 None."""
    ox, oy, yaw = meta['origin']
    dx, dy = x - ox, y - oy
    column = math.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / meta['resolution'])
    row = math.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / meta['resolution'])
    return (column, row) if 0 <= column < meta['width'] and 0 <= row < meta['height'] else None
