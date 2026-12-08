#!/usr/bin/env python3
"""[노트북] 촬영 세션의 영상·rosbag·웹 기록·사건 시각을 '노트북 시각' 한 축에 모은 목록(CSV)을 만든다. 원본은 읽기만 한다.

사용: index_session.py <세션 폴더> <새 출력.csv>
      [--external 파일=동기시각:파일안위치초 ...]   # 휴대폰·외부 영상. 동기시각은 slate.html 의 epoch, 위치는 그 순간이 영상의 몇 초인지

학습 메모
  * 기록마다 시계가 다르다. LIMO 에서 찍힌 시각(rosbag, 카메라 프레임)은 `clock` 으로 잰 차이를 빼야 노트북 시각이 된다
    (offset = LIMO - 노트북). 차이를 재지 않았으면 보정하지 않고 `clock` 열에 limo_uncorrected 라고 남긴다.
  * from_t0_s 는 가장 이른 항목부터 지난 초다. 보고서에서 "t=…s 장면"을 서로 다른 영상에서 찾을 때 쓴다.
  * 웹 화면 녹화(mkv)는 파일 안에 시각이 보이므로(REC 글자) 파일 이름의 시각만 대략값으로 적는다.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import yaml

FIELDS = ['from_t0_s', 'kind', 'file', 'start_laptop_epoch', 'end_laptop_epoch', 'duration_s', 'clock', 'note']


def lines(path):
    if not path.is_file():
        return []
    out = []
    for line in path.read_text(errors='replace').splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            pass                      # 기록 중 잘린 마지막 줄
    return out


def row(kind, file, start, end, clock, note=''):
    return {'kind': kind, 'file': file, 'start_laptop_epoch': round(start, 3),
            'end_laptop_epoch': None if end is None else round(end, 3),
            'duration_s': None if end is None else round(end - start, 3), 'clock': clock, 'note': note}


def collect(session):
    rows = []
    clocks = lines(session / 'clock.jsonl')
    offset = clocks[-1]['offset_s'] if clocks else None
    limo_clock = 'limo_corrected' if offset is not None else 'limo_uncorrected'
    off = offset or 0.0
    for e in lines(session / 'events.jsonl'):
        rows.append(row('event', 'events.jsonl', e['laptop_epoch'], None, 'laptop', ('%s %s' % (e['event'], e.get('note', ''))).strip()))
    web = lines(session / 'web' / 'timeline.jsonl')
    if web:
        rows.append(row('web_state', 'web/timeline.jsonl', web[0]['t'], web[-1]['t'], 'laptop', '%d 행' % len(web)))
    for v in sorted(session.glob('video_*/videos.json')):
        data = json.loads(v.read_text())
        for item in data['videos']:
            start = item['start_epoch_laptop']
            rows.append(row('limo_camera', str(v.parent.relative_to(session) / item['file']), start, start + item['duration_s'],
                            'limo_corrected' if data.get('clock_corrected') else 'limo_uncorrected', 'max_gap %.3f s' % item['max_gap_s']))
    seen = set()                      # 같은 bag 을 두 번 가져온 폴더(limo, limo_bag)는 한 번만 적는다
    for meta in sorted(session.glob('limo*/**/metadata.yaml')):
        info = yaml.safe_load(meta.read_text())['rosbag2_bagfile_information']
        key = (info['starting_time']['nanoseconds_since_epoch'], info['message_count'])
        if key in seen:
            continue
        seen.add(key)
        start = info['starting_time']['nanoseconds_since_epoch'] * 1e-9 - off
        rows.append(row('rosbag', str(meta.parent.relative_to(session)), start, start + info['duration']['nanoseconds'] * 1e-9,
                        limo_clock, '%d 메시지' % info['message_count']))
    for mkv in sorted(session.glob('screen/seg_*.mkv')):
        rows.append({'kind': 'web_screen', 'file': str(mkv.relative_to(session)), 'start_laptop_epoch': None, 'end_laptop_epoch': None,
                     'duration_s': None, 'clock': 'in_picture', 'note': '파일 이름의 시각 %s, 정확한 시각은 화면의 REC 글자' % mkv.stem.split('_')[-1]})
    return rows


def external(spec):
    try:
        name, rest = spec.split('=', 1)
        epoch, at = rest.split(':', 1)
        return row('external', name, float(epoch) - float(at), None, 'slate', '동기 표시가 영상 %s s' % at)
    except ValueError:
        raise SystemExit('--external 형식: 파일=동기시각epoch:영상안초  (받은 값: %s)' % spec)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('session', type=Path)
    ap.add_argument('out', type=Path)
    ap.add_argument('--external', action='append', default=[])
    a = ap.parse_args(argv)
    if not a.session.is_dir():
        raise SystemExit('세션 폴더 없음: %s' % a.session)
    if a.out.exists():
        raise SystemExit('이미 있음(덮어쓰지 않음): %s' % a.out)
    rows = collect(a.session) + [external(s) for s in a.external]
    media = [r for r in rows if r['kind'] != 'event']
    if not media:                                   # 사건만 있는 목록을 성공으로 보지 않는다
        raise SystemExit('FAIL 영상·rosbag·웹 기록이 하나도 없다')
    t0 = min(r['start_laptop_epoch'] for r in rows if r['start_laptop_epoch'] is not None)
    for r in rows:
        r['from_t0_s'] = None if r['start_laptop_epoch'] is None else round(r['start_laptop_epoch'] - t0, 3)
    rows.sort(key=lambda r: (r['from_t0_s'] is None, r['from_t0_s'] or 0))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    with open(a.out, 'x', newline='') as f:
        w = csv.DictWriter(f, FIELDS)
        w.writeheader()
        w.writerows(rows)
    count = {}
    for r in rows:
        count[r['kind']] = count.get(r['kind'], 0) + 1
    print('OK %s %s' % (a.out, json.dumps(count)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
