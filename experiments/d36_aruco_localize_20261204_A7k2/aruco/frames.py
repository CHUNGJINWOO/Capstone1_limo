"""사진·영상(mp4)·카메라 원본(MJPEG)에서 회색 장면을 차례로 읽는다."""
from pathlib import Path

import cv2
import numpy as np

IMAGES = ('.png', '.jpg', '.jpeg', '.pgm')


def read_frames(paths, step=1, limit=None):
    """paths: 파일 또는 폴더. step: 영상에서 몇 장마다 하나를 쓸지(사진은 모두)."""
    files = []
    for p in map(Path, paths):
        files += sorted(f for f in p.rglob('*') if f.suffix.lower() in IMAGES + ('.mp4', '.mjpeg')) if p.is_dir() else [p]
    count = 0
    for f in files:
        if f.suffix.lower() in IMAGES:
            img = cv2.imread(str(f), cv2.IMREAD_GRAYSCALE)
            source = [] if img is None else [img]
        elif f.suffix.lower() == '.mjpeg':
            source = _mjpeg(f, step)
        else:
            source = _video(f, step)
        for gray in source:
            yield gray
            count += 1
            if limit and count >= limit:
                return


def _video(path, step):
    cap = cv2.VideoCapture(str(path))
    n = 0
    while True:
        if not cap.grab():
            break
        if n % step == 0:
            ok, frame = cap.retrieve()
            if ok:
                yield cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        n += 1
    cap.release()


def _mjpeg(path, step):
    data = path.read_bytes()
    start, n = data.find(b'\xff\xd8'), 0
    while start >= 0:
        end = data.find(b'\xff\xd9', start)
        if end < 0:
            break
        if n % step == 0:
            img = cv2.imdecode(np.frombuffer(data, np.uint8, end + 2 - start, start), cv2.IMREAD_GRAYSCALE)
            if img is not None:
                yield img
        n += 1
        start = data.find(b'\xff\xd8', end + 2)
