#!/usr/bin/env python3
"""[노트북] LIMO 에서 가져온 seg*.mjpeg + frames.csv 를 실제 시간축에 맞춘 MP4 로 바꾼다.

사용: mjpeg_to_mp4.py <카메라 녹화 폴더> <새 출력 폴더> [--fps 15] [--offset <LIMO시각 - 노트북시각, 초>]

학습 메모: 카메라 프레임 간격은 일정하지 않다. 고정 fps 영상의 각 칸에 '그 시각에 가장 최근이던 프레임'을 넣으면
영상의 재생 시간이 실제 시간과 같아져 다른 영상과 겹쳐 맞출 수 있다. 원본 mjpeg·csv 는 바꾸지 않는다.
"""
import argparse
import csv
import json
import subprocess
import sys
import time
from pathlib import Path


def timeline(rows, fps):
    """프레임 시각 목록 → 고정 fps 의 칸마다 쓸 프레임 번호."""
    t0, slot, i = rows[0][0], 0, 0
    while True:
        t = t0 + slot / fps
        if t > rows[-1][0] + 0.5 / fps:
            return
        while i + 1 < len(rows) and rows[i + 1][0] <= t + 0.5 / fps:
            i += 1
        yield i
        slot += 1


def convert(index, out, fps, offset):
    with open(index) as handle:
        rows = [(float(r['wall_epoch']), int(r['offset']), int(r['bytes'])) for r in csv.DictReader(handle) if r.get('bytes')]
    data = index.with_name(index.name.replace('.frames.csv', '.mjpeg'))
    size = data.stat().st_size
    rows = [r for r in rows if r[1] + r[2] <= size]               # 갑자기 끊긴 마지막 줄은 버린다
    if not rows:
        raise SystemExit('프레임 없음: %s' % index)
    target = out / data.with_suffix('.mp4').name
    enc = subprocess.Popen(['gst-launch-1.0', '-q', '-e', 'fdsrc', 'fd=0', '!', 'image/jpeg,framerate=%d/1' % fps, '!', 'jpegparse', '!', 'jpegdec', '!',
                            'videoconvert', '!', 'x264enc', 'speed-preset=veryfast', 'bitrate=4000', '!', 'h264parse', '!', 'mp4mux', '!',
                            'filesink', 'location=%s' % target], stdin=subprocess.PIPE)
    slots = 0
    with open(data, 'rb') as handle:
        for i in timeline(rows, fps):
            handle.seek(rows[i][1])
            enc.stdin.write(handle.read(rows[i][2]))
            slots += 1
    enc.stdin.close()
    if enc.wait(timeout=600) != 0:
        raise SystemExit('인코딩 실패: %s' % target)
    start = rows[0][0] - offset
    return {'file': target.name, 'frames_in': len(rows), 'frames_out': slots, 'duration_s': round(slots / fps, 2),
            'start_epoch_laptop': round(start, 3), 'start_local': time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(start)) + '.%03d' % (start % 1 * 1000),
            'max_gap_s': round(max([b[0] - a[0] for a, b in zip(rows, rows[1:])] or [0]), 3)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('src', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--fps', type=int, default=15)
    ap.add_argument('--offset', type=float, help='LIMO - 노트북 (clock.py 의 offset_s). 없으면 보정하지 않았다고 기록')
    a = ap.parse_args(argv)
    indexes = sorted(a.src.glob('seg*.frames.csv'))
    if not indexes:
        sys.exit('seg*.frames.csv 가 없다: %s' % a.src)
    a.out.mkdir(parents=True, exist_ok=False)
    videos = [convert(i, a.out, a.fps, a.offset or 0.0) for i in indexes]
    report = {'offset_s': a.offset, 'clock_corrected': a.offset is not None, 'videos': videos}
    (a.out / 'videos.json').write_text(json.dumps(report, ensure_ascii=False, indent=1))
    print(json.dumps(report, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main()
