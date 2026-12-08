#!/usr/bin/env python3
"""조회 토큰으로 웹 서버의 표시 내용과 명령 거부를 확인한다. 토큰 값은 출력하지 않는다. 사용: web_ro_check.py <viewer 토큰 파일>"""
import json
import sys
import time
import urllib.request

BASE = 'http://127.0.0.1:18520/api/v1'
tok = open(sys.argv[1]).read().strip()


def call(method, path, body=None):
    req = urllib.request.Request(BASE + path, method=method, data=None if body is None else json.dumps(body).encode(),
                                 headers={'Authorization': 'Bearer ' + tok, 'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=6) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


st, body = call('GET', '/me')
print('me', st, body[:120].decode())
st, body = call('GET', '/robots')
robots = json.loads(body).get('robots', []) if st == 200 else []
print('robots', st, len(robots))
for r in robots:
    s = r.get('state') or {}
    print(' id', r.get('robot_id'), 'online', r.get('online'), 'mode', (r.get('agent') or {}).get('mode'), 'missions_enabled', (r.get('agent') or {}).get('missions_enabled'),
          'age_s', r.get('age_s') or r.get('last_seen_age_s'))
    print(' state keys', sorted(s))
    for k in ('lidar', 'scan', 'depth', 'camera', 'safety_gate', 'gate', 'nav2', 'map', 'pose', 'battery', 'motor_path', 'sensors', 'watchdog'):
        if k in s:
            print(' ', k, json.dumps(s[k], ensure_ascii=False)[:200])
for label, method, path, body in (
        ('mission', 'POST', '/missions', {'robot_id': 'limo', 'type': 'navigate_to_pose', 'payload': {'goal': {'x': 0, 'y': 0, 'yaw': 0}}}),
        ('lease', 'POST', '/robots/limo/lease', {'ttl_s': 30}),
        ('mapping', 'POST', '/robots/limo/mapping', {'op': 'start'}),
        ('mode', 'POST', '/robots/limo/mode', {'mode': 'manual'})):
    st, resp = call(method, path, body)
    print('viewer', label, st, resp[:100].decode())
for p in ('/robots/limo/map.png', '/robots/limo/map', '/maps/limo.png'):
    st, resp = call('GET', p)
    if st == 200:
        print('map', p, st, len(resp), resp[:4])
        break
else:
    print('map endpoints last status', st)
