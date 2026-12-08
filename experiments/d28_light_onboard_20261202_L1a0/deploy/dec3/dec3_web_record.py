#!/usr/bin/env python3
"""[노트북] 웹 관제 기록기: 서버 API를 읽기 전용(viewer 토큰)으로 주기 조회해 상태·위치·계획·목표·위치추정·임무를 JSONL로 저장하고,
지도·비용지도 그림이 바뀌면 PNG를 함께 저장한다. 화면을 찍는 것이 아니라 '웹 관제가 보는 데이터'를 남기는 것이다(나중에 영상으로 다시 그릴 수 있다).

학습 메모
  * 읽기만 한다: 명령·Lease·지도 변경을 하지 않는다. LIMO에는 아무 것도 새로 붙이지 않는다(ROS 참여자 추가 없음).
  * 토큰 값은 파일에서 읽어 요청 헤더에만 쓰고 기록하지 않는다.
  * 서버를 맵핑↔NAV로 바꾸는 동안의 접속 실패는 오류 줄로 남기고 계속한다.
사용: dec3_web_record.py <출력 폴더> [최대 시간(분)]   (환경변수 D3DATA, PORT)
"""
import hashlib
import json
import os
import signal
import sys
import time
import urllib.request
from pathlib import Path

DATA = Path(os.environ.get('D3DATA', os.path.expanduser('~/.local/share/limo_fleet_dec3')))
BASE = 'http://127.0.0.1:%s/api/v1' % os.environ.get('PORT', '18530')
OUT = Path(sys.argv[1])
LIMIT = float(sys.argv[2]) * 60 if len(sys.argv) > 2 else 8 * 3600
STOP = False


def stop(*_):
    global STOP
    STOP = True


def get(path):
    token = (DATA / 'secrets' / 'viewer.token').read_text().strip()
    req = urllib.request.Request(BASE + path, headers={'Authorization': 'Bearer ' + token})
    with urllib.request.urlopen(req, timeout=3) as r:
        return r.read()


def main():
    OUT.mkdir(parents=True, exist_ok=False)
    (OUT / 'images').mkdir()
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    last_img = {}
    n = 0
    t0 = time.time()
    with open(OUT / 'timeline.jsonl', 'a', encoding='utf-8') as log:
        while not STOP and time.time() - t0 < LIMIT:
            start = time.time()
            row = {'t': round(start, 3), 'clock': time.strftime('%H:%M:%S', time.localtime(start))}
            try:
                robots = json.loads(get('/robots')).get('robots', [])
                row['robot'] = robots[0] if robots else None
                if robots:
                    rid = robots[0]['robot_id']
                    for key, path in (('navigation', '/robots/%s/navigation' % rid), ('mapping', '/robots/%s/mapping' % rid)):
                        try:
                            row[key] = json.loads(get(path))
                        except Exception as exc:            # NAV/맵핑 서버에서 한쪽이 없는 것은 정상
                            row[key] = {'error': type(exc).__name__}
                    row['missions'] = json.loads(get('/missions?robot_id=%s&limit=3' % rid)).get('missions')
                    if n % 4 == 0:                           # 그림은 2 s마다, 바뀐 것만
                        for kind in ('map.png', 'costmap.png', 'lidar.png'):
                            try:
                                data = get('/robots/%s/%s' % (rid, kind))
                            except Exception:
                                continue
                            h = hashlib.sha256(data).hexdigest()[:16]
                            if last_img.get(kind) != h:
                                last_img[kind] = h
                                name = '%s_%d_%s' % (time.strftime('%H%M%S'), n, kind)
                                (OUT / 'images' / name).write_bytes(data)
                                row.setdefault('images', []).append(name)
            except Exception as exc:
                row['error'] = '%s: %s' % (type(exc).__name__, str(exc)[:120])
            log.write(json.dumps(row, ensure_ascii=False) + '\n')
            log.flush()
            n += 1
            time.sleep(max(0.05, 0.5 - (time.time() - start)))
    print('기록 종료: %d행, %s' % (n, OUT))


if __name__ == '__main__':
    main()
