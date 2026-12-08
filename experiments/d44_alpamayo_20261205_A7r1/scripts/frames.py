"""[d44] 원본 MJPEG + frames.csv(읽기 전용)에서 프레임을 꺼내는 공용 함수.

MJPEG 파일은 JPEG를 이어 붙인 것이고 csv의 offset/bytes가 각 JPEG의 위치다. 재인코딩하지 않으므로
모델에는 카메라가 만든 JPEG를 그대로 디코딩한 RGB가 들어간다.
시각 wall_epoch는 LIMO의 시계(초)이며 같은 LIMO에서 녹화한 rosbag receipt 시각과 직접 비교할 수 있다.
"""
import csv
import io
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[3]
VIDEO = ROOT / 'local_data/field_video/mapvideo_1204s/limo/mapvideo_1204s_162416'


def index():
    """녹화 순서의 프레임 목록 [(wall_epoch, segment, frame_no, offset, bytes)]."""
    rows = []
    for seg in ('seg001', 'seg002'):
        with open(VIDEO / f'{seg}.frames.csv') as f:
            for r in csv.DictReader(f):
                rows.append((float(r['wall_epoch']), seg, int(r['frame']), int(r['offset']), int(r['bytes'])))
    rows.sort()
    return rows


def raw_jpeg(row):
    _, seg, _, off, n = row
    with open(VIDEO / f'{seg}.mjpeg', 'rb') as f:
        f.seek(off)
        return f.read(n)


def rgb(row):
    """RGB 이미지. 깨진 JPEG는 예외를 그대로 올린다(조용히 대체하지 않는다)."""
    im = Image.open(io.BytesIO(raw_jpeg(row)))
    im.load()
    return im.convert('RGB')


def nearest_before(rows, t):
    """시각 t 이전(포함)의 마지막 프레임 번호. 미래 영상을 입력에 섞지 않기 위해 '이전'만 고른다."""
    lo, hi = 0, len(rows)
    while lo < hi:
        mid = (lo + hi) // 2
        if rows[mid][0] <= t:
            lo = mid + 1
        else:
            hi = mid
    return lo - 1
