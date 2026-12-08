#!/usr/bin/env python3
"""[온보드 맵핑] SAVE를 지도 목록에 등록할 층을 만든다(operator 토큰 파일 사용, 토큰은 출력하지 않는다).
사용: register_floor.py <서버 주소> <operator 토큰 파일> <facility> <building> <floor> <level>"""
import json, sys, urllib.error, urllib.request
from pathlib import Path

url, token_file, facility, building, floor, level = sys.argv[1:7]
token = Path(token_file).expanduser().read_text().strip()
bad = 0
for path, body in (('facilities', {'facility_id': facility, 'name': facility}),
                   ('buildings', {'building_id': building, 'facility_id': facility, 'name': building}),
                   ('floors', {'floor_id': floor, 'building_id': building, 'level_name': level})):
    req = urllib.request.Request(url.rstrip('/') + '/api/v1/map-registry/' + path, method='POST', data=json.dumps(body).encode(),
                                 headers={'Authorization': 'Bearer ' + token, 'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            print(path, r.status)
    except urllib.error.HTTPError as e:
        bad += 1
        print(path, e.code, (json.loads(e.read() or b'{}').get('error') or {}).get('code'))
sys.exit(1 if bad else 0)
