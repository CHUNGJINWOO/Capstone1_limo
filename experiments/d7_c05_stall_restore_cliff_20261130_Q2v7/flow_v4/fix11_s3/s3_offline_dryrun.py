#!/usr/bin/env python3
"""S3 시나리오(scen_webmap) 오프라인 모의 실행(2026-11-30 Claude-05). ROS·Gazebo·서버 없음.

driver_gz.py에서 S3 상수·함수만 뽑아 실제 tests/vnet/fleet_scenario.Fleet의 메서드(op·mission·status·terminal·wait)에
가짜 HTTP 응답(서버 코드에서 확인한 형식)을 붙여 끝까지 실행한다. 확인하는 것은 파이썬 호출·응답 해석의 오류뿐이며,
서버·어댑터·게이트·정지 동작의 시험이 아니다. 사용: s3_offline_dryrun.py <driver_gz.py> <fleet_scenario.py> <빈 폴더>
"""
import ast
import importlib.util
import json
import math
import os
import re
import sys
import time
import types

driver, fleet_path, out = sys.argv[1], sys.argv[2], sys.argv[3]
spec = importlib.util.spec_from_file_location('fleet_scenario_real', fleet_path)
real = importlib.util.module_from_spec(spec)
spec.loader.exec_module(real)


class World:
    def __init__(self, fail=None):
        self.armed, self.mapping, self.moving, self.cmds, self.missions, self.fail = False, 'IDLE', False, {}, {}, fail
        self.nonzero = []


class FakeFleet(real.Fleet):
    def __init__(self, d, out):
        self.d, self.out, self.w = d, out, d.w

    def close(self):
        pass

    def api(self, method, path, who, body=None, raw=False, port=None):
        w = self.w
        if path == '/robots/limo':
            return 200, {'distributed': {'central': 'ONLINE', 'edge': 'ONLINE', 'motion_allowed': w.armed, 'block_reasons': [],
                                         'map_id': 'slam-x', 'map_version': 'live', 'goal_gate': {'mapping': w.mapping}}}
        if path.startswith('/map-registry/maps/'):
            from urllib.parse import unquote, urlsplit
            sent = urlsplit('http://x' + path).path           # 실제 HTTP 요청처럼 '#' 뒤는 잘린다
            mvid = unquote(sent.rsplit('/', 1)[1])
            if mvid != 's3-map#abc123':
                return 404, {'error': {'code': 'not_found'}}
            return 200, {'map': {'map_version_id': mvid, 'verification_status': 'UNVERIFIED'}}
        if path.startswith('/map-registry/'):
            return 201, {}
        if path == '/robots/limo/lock':
            if w.fail == 'lease' or (w.fail == 'renew' and body['action'] == 'renew'):
                return 409, {'error': {'code': 'lock_held'}}
            assert 5 <= body['ttl_s'] <= 300
            return 200, {'epoch': 1, 'lease_id': 'lease_1'}
        if path == '/robots/limo/distributed-op':
            op = body['op']
            status = 'FAILED' if w.fail == 'arm' and op == 'arm' else 'SUCCEEDED'
            if status == 'SUCCEEDED':
                if op == 'arm':
                    w.armed = True
                if op == 'disarm':
                    w.armed, w.moving = False, False
                state = {'mapping_start': 'RUNNING', 'mapping_resume': 'RUNNING', 'mapping_pause': 'PAUSED', 'mapping_stop': 'STOPPED'}.get(op)
                if state:
                    w.mapping, w.moving = state, state == 'RUNNING'
            detail = 'saved /x · registered s3-map#abc123 (UNVERIFIED · 지도 이미지만, 복구 불가)' if op == 'save' else op
            cid = 'c_%012x' % len(w.cmds)
            w.cmds[cid] = {'command_id': cid, 'type': 'distributed_op', 'status': status, 'detail': detail}
            return 202, {'command_id': cid}
        if path.startswith('/robots/limo/distributed-op/'):
            return 200, w.cmds[path.rsplit('/', 1)[1]]
        if path == '/missions':
            assert body['lease_id'] == 'lease_1' and body['map_version'] == 'live'
            mid = 'm_%012x' % len(w.missions)
            w.missions[mid], w.moving = 'EXECUTING', True
            return 201, {'mission_id': mid}
        m = re.fullmatch(r'/missions/(m_[a-f0-9]+)(/cancel)?', path)
        if m:
            if m.group(2):
                w.missions[m.group(1)], w.moving = 'CANCELED', False
                return 200, {'status': 'CANCELING'}
            return 200, {'mission_id': m.group(1), 'status': w.missions[m.group(1)], 'detail': ''}
        raise AssertionError('unexpected path ' + path)


class D:
    def __init__(self, fail=None):
        self.w, self.checks, self.clock = World(fail), [], [time.time()]

    @property
    def gate(self):
        return {'armed': self.w.armed, 'localization': {'pose': [0.0, 0.0, 0.0]}}

    def check(self, name, ok, detail=''):
        self.checks.append((name, bool(ok)))
        return bool(ok)

    def spin(self, s):
        time.sleep(0.001)

    def until(self, cond, timeout):
        for _ in range(50):
            done = os.path.join(out, 'ctl')
            for name in ('link.stop', 'link.cont'):           # 실행기 대역: 요청 파일 → 실제 시각 기록
                if os.path.exists(os.path.join(done, name)) and not os.path.exists(os.path.join(done, name + '.done')):
                    with open(os.path.join(done, name + '.done'), 'w') as f:
                        f.write('%f' % time.time())
                    if name == 'link.stop':
                        self.w.moving = False
            if cond():
                return True
            time.sleep(0.001)
        return False

    def nonzero(self, since=0.0, until=1e12):
        return [(since, 0.1, 0.0)] * 20 if self.w.moving else []

    def travelled(self, since):
        return 0.6 if self.w.moving else 0.0


def run(fail):
    global out
    base = out
    out = os.path.join(base, fail or 'ok')
    os.makedirs(os.path.join(out, 'ctl'))
    tree = ast.parse(open(driver).read())
    keep = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and (n.name.startswith('s3_') or n.name == 'scen_webmap'))
            or (isinstance(n, ast.Assign) and any(getattr(t, 'id', '').startswith('S3_') for t in n.targets))]
    ns = {'json': json, 'math': math, 'os': os, 're': re, 'time': time, 'OUT': out}
    exec(compile(ast.Module(body=keep, type_ignores=[]), driver, 'exec'), ns)
    sys.modules['fleet_scenario'] = types.SimpleNamespace(Fleet=FakeFleet)
    d = D(fail)
    real.time.sleep = lambda s: None
    ns['scen_webmap'](d)
    result = (d.checks, d.w)
    out = base
    return result


ok = True
checks, w = run(None)
failed = [n for n, v in checks if not v]
print('ok-path checks', len(checks), 'failed', failed, 'final_armed', w.armed)
ok &= not failed and len(checks) == 23 and not w.armed          # 실제 실행의 webmap 점검 수와 같음
for fail, expect in (('lease', 'lease_acquired'), ('arm', 'arm_via_web_api'), ('renew', 'lease_renew_pause')):
    checks, w = run(fail)
    names = [n for n, v in checks if not v]
    print(fail, 'failed', names, 'last', checks[-1][0], 'armed', w.armed)
    ok &= expect in names and not w.armed and not w.moving
print('DRYRUN', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
